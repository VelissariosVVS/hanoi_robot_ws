"""Replay one ordered MTC pick and place with free rings and continuous physics."""

import json

import mujoco as mj
import numpy as np
from approach import trajectory


def stages(messages, arm, model, opening):
    labels = [
        "approach",
        "descend",
        "close",
        "lift",
        "carry",
        "lower",
        "open",
        "retreat",
    ]
    if len(messages) == 10:
        labels.insert(4, "clear")
        labels.insert(6, "lower to approach")
    if len(messages) != len(labels):
        raise ValueError(f"Unexpected motion stage count {len(messages)}")
    previous = np.full(8, np.nan)
    previous[7] = opening
    result = []
    for label, message in zip(labels, messages):
        hand = label in ("close", "open")
        select = slice(7, 8) if hand else slice(0, 7)
        curve = trajectory(message, arm, model, hand)
        duration = curve.x[-1]
        dt = model.opt.timestep
        times = np.arange(int(np.ceil(duration / dt)) + 1) * dt
        commands = curve(np.minimum(times, duration))
        # Allow up to 0.1 mrad between independent planning stages, without editing waypoints.
        if result and not np.allclose(commands[0], previous[select], atol=1e-4, rtol=0):
            raise ValueError(
                f"Discontinuous start at {label}: {commands[0] - previous[select]}"
            )
        lo, hi = model.jnt_range[select].T
        if (
            not np.isfinite(commands).all()
            or np.any(commands < lo)
            or np.any(commands > hi)
        ):
            raise ValueError(f"Invalid command or joint limit exceeded at {label}")
        previous[select] = commands[-1]
        result.append((label, select, commands))
    return result


def replay_transfer(model, path, arm, opening, centers, frame=None):
    motions = stages(json.loads(path.read_text()), arm, model, opening)
    data = mj.MjData(model)
    data.qpos[:7] = motions[0][2][0]
    data.qpos[7:13] = np.where(model.jnt_range[7:13, 0] < 0, opening, -opening)
    data.ctrl[:] = data.qpos[:8]
    mj.mj_forward(model, data)
    small = model.body("small").id
    fingers = {model.geom("gripper_finger_" + side).id for side in ("left", "right")}
    table = model.geom("hanoi_table").id
    failures = []
    if frame:
        frame(data)
    for label, select, commands in motions:
        held = 0
        supported = 0
        if label == "carry" and data.body("small").xpos[2] <= 0.190:
            failures.append("Ring did not clear the source peg")
        peak = 0.0
        unexpected = set()
        for command in commands[1:]:
            data.ctrl[select] = command
            mj.mj_step(model, data)
            peak = max(peak, np.max(abs(data.qpos[:7] - data.ctrl[:7])))
            pairs = data.contact.geom
            touching = set()
            for a, b in pairs[np.any(model.geom_contype[pairs] == 2, axis=1)]:
                if b in fingers:
                    a, b = b, a
                if a in fingers and model.geom_bodyid[b] == small:
                    touching.add(a)
                else:
                    unexpected.add(
                        tuple(
                            model.geom(i).name or model.body(model.geom_bodyid[i]).name
                            for i in (a, b)
                        )
                    )
            held += touching == fingers
            # At touchdown the table takes the load before the fingers open.
            if label == "lower" and touching != fingers:
                on_table = np.any(pairs == table, axis=1) & np.any(
                    model.geom_bodyid[pairs] == small, axis=1
                )
                rows = data.contact.efc_address[on_table]
                supported += int(np.any(data.efc_force[rows[rows >= 0]] > 0))
            if frame:
                frame(data)
        mj.mj_forward(model, data)
        xyz = data.body("small").xpos * 1000
        steps = len(commands) - 1
        print(
            f"{label:18} t={data.time:7.3f}s  ring mm={xyz.round(2)}  grip={held}/{steps}  peak arm error={np.degrees(peak):.3f} deg",
            flush=True,
        )
        if supported:
            print(
                f"Table supported the ring on {supported} steps without two-sided contact"
            )
        if unexpected:
            failures.append(f"{label} contacts {sorted(unexpected)}")
        if label == "close" and touching != fingers:
            failures.append("No two-sided grip after closing")
        if (
            label in ("lift", "clear", "carry", "lower to approach", "lower")
            and held + supported != steps
        ):
            failures.append(f"Missing two-sided grip during {label}")
        if label == "carry" and xyz[2] <= 190:
            failures.append("Ring did not clear the peg")
        if label == "retreat" and touching:
            failures.append("Ring still touching fingers")
    for ring, peg, height in (
        ("small", 2, 0.11),
        ("medium", 0, 0.13),
        ("large", 0, 0.11),
    ):
        error = np.linalg.norm(data.body(ring).xpos - np.r_[centers[peg], height])
        print(f"{ring} final center error {error * 1000:.2f} mm")
        if error > 0.005:
            failures.append(f"{ring} outside 5 mm tolerance")
    if failures:
        raise RuntimeError("; ".join(failures))
    print("PASS: MTC first transfer, small ring on the right peg")
