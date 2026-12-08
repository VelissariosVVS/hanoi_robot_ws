#!/usr/bin/env python3
"""Serve myArm feedback and validation; motion requires explicit startup settings."""

import argparse
import inspect
import json
from concurrent.futures import TimeoutError as FutureTimeout
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from pymycobot.myarm import MyArm

from trajectory_validation import seven_numbers
from trajectory_execution import ExecutionSettings
from robot_worker import BusyError, FeedbackUnavailable, RobotWorker


def load_reference_limits():
    path = Path(inspect.getfile(MyArm)).with_name("robot_limit.json")
    limits = json.loads(path.read_text(encoding="utf-8"))["MyArm"]

    lower = seven_numbers(limits["angles_min"], "SDK lower limits")
    upper = seven_numbers(limits["angles_max"], "SDK upper limits")

    if any(lo >= hi for lo, hi in zip(lower, upper)):
        raise ValueError("Invalid SDK reference limits")

    return lower, upper


class FeedbackServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, address, worker):
        super().__init__(address, FeedbackHandler)
        self.worker = worker


class FeedbackHandler(BaseHTTPRequestHandler):
    def send_json(self, status, payload):
        body = json.dumps(payload, allow_nan=False).encode("utf-8")
        try:
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            self.close_connection = True

    def setup(self):
        self.request.settimeout(2.0)
        super().setup()

    def do_GET(self):
        if self.path == "/execution_status":
            self.send_json(200, self.server.worker.status())
            return
        if self.path != "/joint_angles":
            self.send_json(404, {"error": "Unknown endpoint"})
            return
        try:
            payload = self.server.worker.feedback()
        except FeedbackUnavailable as exc:
            self.send_json(503, {"error": str(exc)})
            return
        self.send_json(200, payload)

    def do_POST(self):
        if self.path not in (
            "/validate_trajectory", "/execute_trajectory", "/heartbeat", "/cancel"
        ):
            self.send_json(404, {"error": "Unknown endpoint"})
            return

        if self.headers.get("Transfer-Encoding") is not None:
            self.send_json(400, {"error": "Transfer-Encoding is unsupported"})
            return

        content_type = self.headers.get("Content-Type", "")
        if content_type.split(";")[0].strip().lower() != "application/json":
            self.send_json(415, {"error": "Expected application/json"})
            return

        try:
            length = int(self.headers.get("Content-Length", ""))
        except ValueError:
            self.send_json(400, {"error": "Invalid Content-Length"})
            return

        if not 0 < length <= 1024 * 1024:
            self.send_json(413, {"error": "Expected a body between 1 byte and 1 MiB"})
            return

        # Bound the body-read wait so an interrupted upload cannot wait forever.
        self.connection.settimeout(2.0)
        try:
            body = self.rfile.read(length)
        except OSError:
            self.send_json(408, {"error": "Trajectory upload timed out"})
            return

        if len(body) != length:
            self.send_json(400, {"error": "Incomplete request body"})
            return

        try:
            trajectory = json.loads(body)
        except (ValueError, UnicodeError):
            self.send_json(400, {"error": "Invalid JSON"})
            return

        worker = self.server.worker
        if self.path in ("/heartbeat", "/cancel"):
            if not isinstance(trajectory, dict):
                self.send_json(400, {"error": "Expected an execution_id object"})
                return
            operation = worker.heartbeat if self.path == "/heartbeat" else worker.cancel
            accepted = operation(trajectory.get("execution_id"))
            self.send_json(200 if accepted else 409, {"accepted": accepted})
            return

        future = None
        try:
            if self.path == "/execute_trajectory":
                execution_id = worker.execute(trajectory)
                self.send_json(202, {
                    "execution_id": execution_id,
                    "execution_requested": True,
                })
                return
            future = worker.validate(trajectory)
            result = future.result(timeout=2.0)
        except PermissionError as exc:
            self.send_json(403, {"accepted": False, "error": str(exc)})
            return
        except BusyError as exc:
            self.send_json(409, {"accepted": False, "error": str(exc)})
            return
        except FeedbackUnavailable as exc:
            self.send_json(503, {
                "accepted": False, "motion_requested": False, "error": str(exc)
            })
            return
        except ValueError as exc:
            self.send_json(422, {
                "accepted": False, "motion_requested": False, "error": str(exc)
            })
            return
        except FutureTimeout:
            if future is not None:
                future.cancel()
            self.send_json(504, {"accepted": False, "error": "Validation timed out"})
            return
        except RuntimeError as exc:
            self.send_json(503, {"accepted": False, "error": str(exc)})
            return
        self.send_json(200, result)

    def log_message(self, format, *args):
        # Avoid printing every successful polling request.
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial-port", default="/dev/ttyAMA0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--http-port", type=int, default=8765)
    parser.add_argument("--enable-motion", action="store_true")
    setting_names = (
        "sdk_speed", "path_tolerance_deg", "goal_tolerance_deg",
        "max_lateness_s", "feedback_timeout_s", "heartbeat_timeout_s",
        "goal_timeout_s",
    )
    for name in setting_names:
        parser.add_argument(
            "--" + name.replace("_", "-"),
            type=int if name == "sdk_speed" else float,
        )
    args = parser.parse_args()
    settings = None
    if args.enable_motion:
        if any(getattr(args, name) is None for name in setting_names):
            parser.error("Motion requires explicit values for all execution settings")
        settings = ExecutionSettings(**{
            name: getattr(args, name) for name in setting_names
        })

    lower_deg, upper_deg = load_reference_limits()
    robot = MyArm(args.serial_port, args.baud, timeout=0.2)
    worker = RobotWorker(robot, lower_deg, upper_deg, settings=settings)
    worker.start()
    try:
        with FeedbackServer(("127.0.0.1", args.http_port), worker) as server:
            print(
                "Feedback service: http://127.0.0.1:{}; motion enabled: {}".format(
                    args.http_port, args.enable_motion
                ),
                flush=True,
            )
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        worker.close()


if __name__ == "__main__":
    main()
