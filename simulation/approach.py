"""Offline replay of the trajectory field of an arm FollowJointTrajectory goal."""

import json
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.interpolate import BPoly


def trajectory(message, arm, model, hand=False):
    urdf = ET.parse(arm / "urdf/myarm_300_pi.urdf")
    names = [
        urdf.find(f".//child[@link='{model.actuator(i).name}']/..").get("name")
        for i in range(7)
    ]
    if hand:
        names = [model.joint(model.actuator("grip").trnid[0]).name]
    supplied = message["joint_names"]
    if sorted(supplied) != sorted(names):
        raise ValueError(f"Expected {names}, got {supplied}")
    order = [supplied.index(name) for name in names]
    times, samples = [], []
    for point in message["points"]:
        stamp = point["time_from_start"]
        times.append(stamp["sec"] + stamp["nanosec"] * 1e-9)
        derivatives = []
        for field in ("positions", "velocities", "accelerations"):
            values = np.asarray(point.get(field, []), dtype=float)
            if field != "positions" and values.size == 0:
                continue
            if values.shape != (len(names),) or not np.isfinite(values).all():
                raise ValueError(f"Invalid {field}")
            derivatives.append(values[order])
        if point.get("effort") or (
            point.get("accelerations") and not point.get("velocities")
        ):
            raise ValueError(
                "Expected position trajectory with optional velocity and acceleration"
            )
        if samples and len(derivatives) != len(samples[0]):
            raise ValueError("Inconsistent derivatives across waypoints")
        samples.append(derivatives)
    if len(times) < 2 or times[0] != 0 or not np.all(np.diff(times) > 0):
        raise ValueError("Expected increasing time_from_start beginning at zero")
    # Linear, cubic or quintic interpolation according to available derivatives.
    return BPoly.from_derivatives(times, samples, extrapolate=False)


def replay(model, path, arm, opening, frame=None):
    curve = trajectory(json.loads(path.read_text()), arm, model)
    dt = model.opt.timestep
    duration = curve.x[-1]
    times = np.minimum(np.arange(int(np.ceil(duration / dt)) + 1) * dt, duration)
    commands = curve(times)
    lower, upper = model.jnt_range[:7].T
    if (
        not np.isfinite(commands).all()
        or np.any(commands < lower)
        or np.any(commands > upper)
    ):
        raise ValueError("Invalid arm command or joint limit exceeded")
    data = mj.MjData(model)
    data.qpos[:7] = commands[0]
    data.qpos[7:13] = np.where(model.jnt_range[7:13, 0] < 0, opening, -opening)
    data.ctrl[:] = np.r_[commands[0], opening]
    mj.mj_forward(model, data)
    target = mj.MjData(model)
    target.qpos[:] = data.qpos
    target.qpos[:7] = commands[-1]
    mj.mj_forward(model, target)
    peak = np.zeros(7)
    print(f"Arm approach: {len(curve.x)} points, {duration:.6f} s, physics step {dt} s")
    if frame:
        frame(data)
    contacts = set()
    for command in commands[1:]:
        data.ctrl[:7] = command
        mj.mj_step(model, data)
        # The model assigns collision bit 2 to the arm and Thor.
        pairs = data.contact.geom
        for pair in pairs[np.any(model.geom_contype[pairs] == 2, axis=1)]:
            contacts.add(
                tuple(
                    model.geom(i).name or model.body(model.geom_bodyid[i]).name
                    for i in pair
                )
            )
        peak = np.maximum(peak, np.abs(command - data.qpos[:7]))
        if frame:
            frame(data)
    print("Peak absolute joint errors (deg):", np.degrees(peak).round(4))
    print(
        "End absolute joint errors (deg):",
        np.degrees(abs(commands[-1] - data.qpos[:7])).round(4),
    )
    mj.mj_forward(model, data)
    expected = target.site("tcp").xpos * 1000
    actual = data.site("tcp").xpos * 1000
    print("Commanded TCP in world (mm):", expected.round(3))
    print("Achieved TCP in world (mm):", actual.round(3))
    print(f"Final TCP tracking error: {np.linalg.norm(actual - expected):.6f} mm")
    if contacts:
        raise RuntimeError(
            f"Unexpected robot contacts during approach: {sorted(contacts)}"
        )
    print("No robot contacts detected during approach")
    return peak
