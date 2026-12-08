"""Own serial access and coordinate feedback, validation, and execution."""

from concurrent.futures import Future
from copy import deepcopy
from dataclasses import asdict
import queue
import threading
import time
import uuid

from trajectory_execution import execute_trajectory
from trajectory_validation import seven_numbers, validate_trajectory


class BusyError(RuntimeError):
    pass


class FeedbackUnavailable(RuntimeError):
    pass


class RobotWorker:
    def __init__(self, robot, lower_deg, upper_deg, settings=None):
        self.robot = robot
        self.lower_deg = list(lower_deg)
        self.upper_deg = list(upper_deg)
        self.settings = settings
        self._lock = threading.Lock()
        self._jobs = queue.Queue(maxsize=1)
        self._closing = threading.Event()
        self._cancel = threading.Event()
        self._busy = False
        self._latest = None
        self._feedback_error = "No feedback received yet"
        self._heartbeat = 0.0
        self._status = {"state": "idle", "execution_id": None}
        self._thread = threading.Thread(target=self._run, name="robot_serial_owner")

    def start(self):
        self._thread.start()

    def close(self):
        self._closing.set()
        self._cancel.set()
        self._thread.join(timeout=4.0)
        if self._thread.is_alive():
            raise RuntimeError("Serial worker did not stop; stop completion is unknown")

    def feedback(self):
        with self._lock:
            latest = deepcopy(self._latest)
            error = self._feedback_error
        if latest is None:
            raise FeedbackUnavailable(error)
        age = time.monotonic() - latest.pop("sample_started")
        if age > 0.5:
            raise FeedbackUnavailable("Joint feedback is more than 0.5 seconds old")
        latest["sample_age_sec"] = age
        return latest

    def status(self):
        with self._lock:
            status = deepcopy(self._status)
        status["motion_enabled"] = self.settings is not None
        status["execution_settings"] = (
            asdict(self.settings) if self.settings is not None else None
        )
        if "feedback" in status:
            started = status["feedback"].pop("sample_started")
            status["feedback"]["sample_age_sec"] = time.monotonic() - started
        return status

    def validate(self, trajectory):
        return self._submit(trajectory, execute=False)[1]

    def execute(self, trajectory):
        if self.settings is None:
            raise PermissionError("Motion is disabled in this service instance")
        return self._submit(trajectory, execute=True)[0]

    def heartbeat(self, execution_id):
        with self._lock:
            if not self._active_id(execution_id):
                return False
            self._heartbeat = time.monotonic()
            return True

    def cancel(self, execution_id):
        with self._lock:
            if not self._active_id(execution_id):
                return False
            self._cancel.set()
            return True

    def _active_id(self, execution_id):
        return (
            isinstance(execution_id, str)
            and self._busy
            and self._status["execution_id"] == execution_id
            and self._status["state"] in ("queued", "running")
        )

    def _submit(self, trajectory, execute):
        trajectory = deepcopy(trajectory)
        future = Future()
        execution_id = uuid.uuid4().hex if execute else None
        with self._lock:
            if self._closing.is_set() or not self._thread.is_alive():
                raise RuntimeError("Serial worker is unavailable")
            if self._busy:
                raise BusyError("Robot is already processing a request")
            self._busy = True
            if execute:
                self._cancel.clear()
                self._heartbeat = time.monotonic()
                self._status = {"state": "queued", "execution_id": execution_id}
            self._jobs.put_nowait((trajectory, execute, execution_id, future))
        return execution_id, future

    def _assert_owner(self):
        if threading.current_thread() is not self._thread:
            raise RuntimeError("SDK access must occur on the serial worker")

    def get_angles(self):
        self._assert_owner()
        started = time.monotonic()
        try:
            angles = seven_numbers(self.robot.get_angles(), "Joint feedback")
        except Exception as exc:
            with self._lock:
                self._latest = None
                self._feedback_error = str(exc)
            raise FeedbackUnavailable(str(exc)) from exc
        with self._lock:
            self._latest = {
                "angles_deg": angles,
                "query_duration_ms": (time.monotonic() - started) * 1000,
                "sample_started": started,
            }
            self._feedback_error = ""
        return angles

    def is_all_servo_enable(self):
        self._assert_owner()
        return self.robot.is_all_servo_enable()

    def get_fresh_mode(self):
        self._assert_owner()
        return self.robot.get_fresh_mode()

    def send_angles(self, angles, speed):
        self._assert_owner()
        return self.robot.send_angles(angles, speed)

    def stop(self):
        self._assert_owner()
        return self.robot.stop()

    def _heartbeat_age(self):
        with self._lock:
            return time.monotonic() - self._heartbeat

    def _report(self, elapsed, measured, desired):
        with self._lock:
            self._status["feedback"] = {
                "sample_started": self._latest["sample_started"],
                "elapsed_sec": elapsed,
                "measured_angles_deg": list(measured),
                "desired_angles_deg": list(desired),
            }

    def _run(self):
        try:
            while not self._closing.is_set():
                try:
                    job = self._jobs.get(timeout=0.1)
                except queue.Empty:
                    try:
                        self.get_angles()
                    except FeedbackUnavailable:
                        pass
                    continue
                trajectory, execute, execution_id, future = job
                try:
                    if not future.set_running_or_notify_cancel():
                        continue
                    if execute:
                        with self._lock:
                            self._status["state"] = "running"
                        result = execute_trajectory(
                            self, trajectory, self.lower_deg, self.upper_deg,
                            self.settings, self._cancel.is_set,
                            self._heartbeat_age, self._report,
                        )
                        with self._lock:
                            self._status.update(state=result["status"], result=result)
                    else:
                        measured = self.get_angles()
                        result = validate_trajectory(
                            trajectory, measured, self.lower_deg, self.upper_deg
                        )
                        result.update(
                            accepted=True, motion_requested=False,
                            measured_angles_deg=measured,
                            reference_limits_source="Installed SDK robot_limit.json",
                        )
                    future.set_result(result)
                except Exception as exc:
                    if execute:
                        with self._lock:
                            self._status.update(state="failed", result={"error": str(exc)})
                    future.set_exception(exc)
                finally:
                    with self._lock:
                        self._busy = False
        finally:
            while True:
                try:
                    _, _, _, future = self._jobs.get_nowait()
                except queue.Empty:
                    break
                if not future.done():
                    future.set_exception(RuntimeError("Serial worker stopped"))
            self.robot._serial_port.close()
