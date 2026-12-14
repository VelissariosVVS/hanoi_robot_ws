"""Offline myArm Hanoi experiment. All ring motion comes from MuJoCo contact."""

import argparse
import time
import xml.etree.ElementTree as ET
from contextlib import ExitStack
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1] / "src"
ARM = ROOT / "hanoi_robot_description"
BOARD = ROOT / "hanoi_moveit_config/config/hanoi_world.sdf"
RADII = (0.035, 0.0425, 0.050)
COLORS = ("0.94 0.23 0.12", "0.97 0.64 0.08", "0.08 0.38 0.86")
NAMES = ("small", "medium", "large")
PEGS = ("left", "middle", "right")
MOVES = [(0, 0, 2), (1, 0, 1), (0, 2, 1), (2, 0, 2), (0, 1, 0), (1, 1, 2), (0, 0, 2)]
PLATFORM = 0.072
YAW = 0.814370628981
OPEN = -1.383997582760
CLOSED = -1.47
HEIGHT = 0.211
TILT = np.deg2rad(10)


def vec(values):
    return " ".join(map(str, values))


def dae(assets, path):
    """Import the triangulated Blender exports. Node scale 1000 cancels URDF scale .001."""
    tree = ET.parse(path)
    vertices, faces = [], []
    for geom in tree.findall(".//{*}geometry"):
        mesh = geom.find("{*}mesh")
        points = np.fromstring(mesh.find(".//{*}float_array").text, sep=" ").reshape(-1, 3)
        tris = mesh.find("{*}triangles")
        indices = np.fromstring(tris.findtext("{*}p"), dtype=int, sep=" ")
        faces.extend(indices[:: len(tris.findall("{*}input"))] + len(vertices))
        vertices.extend(points)
    ET.SubElement(assets, "mesh", name=path.stem, vertex=vec(np.ravel(vertices)), face=vec(faces))


def add_thor(wrist, assets, controls, xml):
    """Use Galactic's visual meshes, joint origins, hinge axes and mimic multipliers."""
    add = ET.SubElement
    thor = ET.parse(ARM / "urdf/myarm_300_pi.thor.urdf.xacro")
    for path in (ARM / "meshes/thor_gripper").glob("*.dae"):
        dae(assets, path)
    bodies = {"end_effector_link": add(wrist, "body", pos="0 0 .02")}
    equality = add(xml, "equality")

    # Match the Xacro constants in the supplied Thor file.
    def angles(origin):
        return (
            origin.get("rpy")
            .replace("${PI / 2}", str(np.pi / 2))
            .replace("${PI}", str(np.pi))
            .replace("$(arg thor_mount_yaw)", str(YAW))
        )

    for j in thor.findall("joint"):
        name = j.get("name")
        child = j.find("child").get("link")
        parent = bodies[j.find("parent").get("link")]
        origin = j.find("origin")
        if child == "gripper_tcp":
            add(parent, "site", name="tcp", pos=origin.get("xyz"), size=".001", rgba="0 0 0 0")
            continue
        body = add(parent, "body", name=child, pos=origin.get("xyz"), euler=angles(origin), gravcomp="1")
        bodies[child] = body
        if j.get("type") == "revolute":
            limits = j.find("limit")
            add(
                body,
                "joint",
                name=name,
                axis=j.find("axis").get("xyz"),
                damping=".01",
                armature=".0002",
                range=angles_range(limits),
            )
            mimic = j.find("mimic")
            if mimic is not None:
                add(
                    equality,
                    "joint",
                    joint1=name,
                    joint2=mimic.get("joint"),
                    polycoef="0 " + mimic.get("multiplier") + " 0 0 0",
                    solref=".004 1",
                    solimp=".99 .999 .001",
                )
            else:
                add(controls, "position", name="grip", joint=name, kp="7", kv=".15", forcerange="-.5 .5")
        link = thor.find(f"link[@name='{child}']")
        visual = link.find("visual")
        mesh = Path(visual.find("geometry/mesh").get("filename")).stem
        finger = mesh == "GripperFinger"
        add(
            body,
            "geom",
            type="mesh",
            mesh=mesh,
            pos=visual.find("origin").get("xyz"),
            euler=angles(visual.find("origin")),
            rgba=".14 .17 .2 1" if finger else ".37 .45 .53 1",
            mass=".015" if finger else ".025",
            contype="2" if finger else "0",
            conaffinity="1" if finger else "0",
            name=child,
            condim="6",
            priority="1",
            friction="2 .008 .004",
        )
        if not finger:
            for box in link.findall("collision"):
                size = np.fromstring(box.find("geometry/box").get("size"), sep=" ") / 2
                add(
                    body,
                    "geom",
                    type="box",
                    size=vec(size),
                    pos=box.find("origin").get("xyz"),
                    euler=angles(box.find("origin")),
                    mass="0",
                    rgba="0 0 0 0",
                    contype="2",
                    conaffinity="1",
                )


def angles_range(limits):
    return " ".join(limits.get(k).replace("${PI / 2}", str(np.pi / 2)) for k in ("lower", "upper"))


def build():
    # Menagerie-style collision filtering and implicit integration.
    xml = ET.fromstring("""<mujoco model="Hanoi">
      <compiler angle="radian" eulerseq="XYZ" autolimits="true"/>
      <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="50"/>
      <visual><global offwidth="960" offheight="720"/>
      <headlight diffuse=".6 .6 .6" ambient=".45 .45 .45" specular=".2 .2 .2"/></visual>
      <default><geom solref=".004 1" solimp=".95 .99 .001" friction=".8 .005 .0001"/></default>
      <asset>
        <texture type="skybox" builtin="gradient" rgb1=".36 .52 .70" rgb2=".1 .15 .22" width="256" height="1536"/>
      </asset>
      <worldbody><light pos="0 -.4 1.4" dir="0 .3 -1"/></worldbody>
      <actuator/>
    </mujoco>""")
    world, assets, controls = xml.find("worldbody"), xml.find("asset"), xml.find("actuator")
    add = ET.SubElement
    board = ET.parse(BOARD)
    centers = []
    for obj in board.findall("world/model"):
        name = obj.get("name")
        if name.startswith("ring"):
            continue
        pos = np.fromstring(obj.findtext("pose"), sep=" ")[:3]
        geom = obj.find("link/collision/geometry")
        if geom.find("box") is not None:
            half = np.fromstring(geom.findtext("box/size"), sep=" ") / 2
            color = {
                "robot_platform": ".19 .24 .31",
                "supporting_surface": ".65 .7 .76",
                "hanoi_table": ".55 .33 .18",
            }[name]
            if name == "robot_platform":
                pos[2] = half[2] = PLATFORM / 2
            add(world, "geom", name=name, type="box", pos=vec(pos), size=vec(half), rgba=color + " 1")
        else:
            centers.append(pos[:2])
            add(
                world,
                "geom",
                name=name,
                type="cylinder",
                pos=vec(pos),
                size=vec(
                    [
                        float(geom.findtext("cylinder/radius")),
                        float(geom.findtext("cylinder/length")) / 2,
                    ]
                ),
                rgba=".94 .79 .53 1",
            )

    arm = ET.parse(ARM / "urdf/myarm_300_pi.urdf")
    parent = world
    for i, link in enumerate(["base"] + ["joint" + str(j) for j in range(1, 8)]):
        joint = arm.find(f".//child[@link='{link}']/..")
        origin = joint.find("origin")
        parent = add(
            parent,
            "body",
            name=link,
            gravcomp="1",
            pos=origin.get("xyz") if i else vec([0, 0, PLATFORM]),
            euler=origin.get("rpy"),
        )
        if i:
            limit = joint.find("limit")
            add(
                parent,
                "joint",
                name=link,
                axis="0 0 1",
                armature=".02",
                damping="1",
                range=limit.get("lower") + " " + limit.get("upper"),
            )
            add(controls, "position", name=link, joint=link, kp="1400", kv="10")
        col = arm.find(f"link[@name='{link}']/collision")
        path = ROOT / col.find("geometry/mesh").get("filename").removeprefix("package://")
        add(assets, "mesh", name=link, file=str(path))
        add(
            parent,
            "geom",
            type="mesh",
            mesh=link,
            pos=col.find("origin").get("xyz"),
            quat=vec(
                Rotation.from_euler(
                    "xyz", np.fromstring(col.find("origin").get("rpy"), sep=" ")
                ).as_quat(scalar_first=True)
            ),
            mass=".14",
            rgba=".12 .22 .34 1" if i % 2 else ".87 .89 .92 1",
            contype="2",
            conaffinity="1",
        )
    # Visualize the fixed 20 mm wrist mount. No mass or collision geometry.
    add(
        parent,
        "geom",
        type="cylinder",
        pos="0 0 .014",
        size=".014 .006",
        mass="0",
        contype="0",
        conaffinity="0",
        rgba=".38 .41 .45 1",
    )
    add_thor(parent, assets, controls, xml)

    # A single convex hull would fill the hole. Tangential boxes leave it open.
    count = 32
    for i, radius in enumerate(RADII):
        ring = add(world, "body", name=NAMES[i], pos=vec([*centers[0], 0.15 - 0.02 * i]))
        add(ring, "freejoint")
        asset = "ring_" + NAMES[i]
        add(assets, "mesh", name=asset, file=str(BOARD.parent / "meshes" / (asset + ".stl")))
        add(
            ring,
            "geom",
            type="mesh",
            mesh=asset,
            contype="0",
            conaffinity="0",
            mass="0",
            rgba=COLORS[i] + " 1",
        )
        r = radius - 0.005
        for a in np.arange(count) * 2 * np.pi / count:
            add(
                ring,
                "geom",
                type="box",
                size=vec([0.005, r * np.tan(np.pi / count), 0.01]),
                pos=vec([r * np.cos(a), r * np.sin(a), 0]),
                euler=vec([0, 0, a]),
                mass=str(0.025 / count),
                rgba="0 0 0 0",
            )
    return mj.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode")), np.array(centers)


def ik(xyz, yaw):
    """Solve the shoulder/elbow triangle and remaining Z-Y-Z wrist angles."""
    rotation = Rotation.from_euler("ZYX", [yaw, -TILT, np.pi])
    x, y, z = np.moveaxis(np.asarray(xyz) - 0.188 * rotation.as_matrix()[:, 2], -1, 0)
    radial = np.hypot(x, y)
    dz = z - PLATFORM - 0.165
    cosine = (radial**2 + dz**2 - 0.11**2 - 0.126**2) / (2 * 0.11 * 0.126)
    if np.any(np.abs(cosine) > 1):
        raise ValueError("unreachable")
    elbow = np.arccos(cosine)
    shoulder = np.arctan2(radial, dz) - np.arctan2(0.126 * np.sin(elbow), 0.11 + 0.126 * np.cos(elbow))
    base = np.arctan2(y, x)
    zero = np.zeros_like(base)
    forearm = Rotation.from_euler("ZYZ", np.stack([base, shoulder + elbow, zero + np.pi], axis=-1))
    mount = Rotation.from_euler("Z", -YAW)
    wrist = (forearm.inv() * rotation * mount).as_euler("ZYZ")
    # Use the negative bend wrist branch, wrapping the two outer joints.
    wrist[..., ::2] = wrist[..., ::2] % (2 * np.pi) - np.pi
    wrist[..., 1] *= -1
    return np.concatenate([np.stack([base, shoulder, zero, -elbow], axis=-1), wrist], axis=-1)


def choose(model, start, end, radius, previous):
    candidates = []
    for angle in np.arange(-12, 12) * np.pi / 12:
        offset = (radius - 0.004) * np.array([-np.cos(angle), -np.sin(angle), 0])
        pick, place = start + offset, end + offset
        pick[2] += 0.016
        place[2] += 0.016
        above, over = pick.copy(), place.copy()
        above[2] = over[2] = HEIGHT
        try:
            q = ik([above, pick, place, over], angle)
        except ValueError:
            continue
        if np.any(q < model.jnt_range[:7, 0]) or np.any(q > model.jnt_range[:7, 1]):
            continue
        score = np.linalg.norm(q[0] - previous) + np.linalg.norm(q[-1] - q[0])
        candidates.append((score, angle, [above, pick, over, place]))
    if not candidates:
        raise RuntimeError("No feasible grasp")
    return min(candidates, key=lambda x: x[0])[1:]


def run(model, centers, frame=None):
    data = mj.MjData(model)
    stacks = [[2, 1, 0], [], []]
    step = model.opt.timestep
    q = ik([0.16, 0, HEIGHT], 0)
    data.qpos[:7] = q
    for j in range(7, 13):
        data.qpos[j] = OPEN if model.jnt_range[j, 0] < 0 else -OPEN
    data.ctrl[:] = np.r_[q, OPEN]
    mj.mj_forward(model, data)
    np.testing.assert_allclose(data.site("tcp").xpos, [0.16, 0, HEIGHT], atol=1e-5)
    jaw = OPEN
    previous = q

    def motion(target, seconds, gap, cart=None, monitor=None):
        nonlocal previous, jaw
        t = np.linspace(0, 1, round(seconds / step))[:, None]
        u = t * t * (3 - 2 * t)
        if cart is not None:
            a, b, angle = cart
            path = ik(a + u * (b - a), angle)
        else:
            path = previous + u * (target - previous)
        # Respect the arm URDF's 1 rad/s limit across interpolated waypoints.
        speed = np.max(np.abs(np.diff(path, axis=0))) / step
        if speed > 1:
            return motion(target, seconds * speed * 1.02, gap, cart, monitor)
        if np.any(path < model.jnt_range[:7, 0]) or np.any(path > model.jnt_range[:7, 1]):
            raise RuntimeError("Arm joint limit")
        for command, jaw_angle in zip(path, (jaw + u * (gap - jaw)).flat):
            data.ctrl[:7] = command
            data.ctrl[7] = jaw_angle
            mj.mj_step(model, data)
            if monitor:
                monitor()
            if frame:
                frame(data)
        previous, jaw = path[-1], gap

    for n, (i, src, dst) in enumerate(MOVES, 1):
        assert stacks[src][-1] == i and (not stacks[dst] or stacks[dst][-1] > i)
        start = np.r_[data.body(NAMES[i]).xpos[:2], 0.09 + 0.02 * len(stacks[src])]
        end = np.r_[centers[dst], 0.11 + 0.02 * len(stacks[dst])]
        angle, (above, pick, over, place) = choose(model, start, end, RADII[i], previous)
        print(f"{n}: {NAMES[i]} {PEGS[src]} -> {PEGS[dst]}, yaw {np.degrees(angle):g}", flush=True)
        motion(ik(above, angle), 1.6, OPEN)
        motion(None, 1.3, OPEN, (above, pick, angle))
        motion(previous, 0.35, CLOSED)

        def check_contact(i=i, n=n):
            contacts = set()
            for pair in data.contact.geom:
                a, b = pair
                if model.geom_bodyid[b] == model.body(NAMES[i]).id:
                    contacts.add(model.geom(a).name)
                if model.geom_bodyid[a] == model.body(NAMES[i]).id:
                    contacts.add(model.geom(b).name)
            if not {"gripper_finger_left", "gripper_finger_right"} <= contacts:
                raise RuntimeError(f"No two-sided grip at transfer {n}: {contacts}")

        check_contact()
        motion(None, 1.4, CLOSED, (pick, above, angle))
        check_contact()
        if data.body(NAMES[i]).xpos[2] - 0.01 <= 0.18:
            raise RuntimeError("Ring failed to clear the peg")
        motion(None, 2.4, CLOSED, (above, over, angle), check_contact)
        check_contact()
        motion(None, 1.4, CLOSED, (over, place, angle))
        motion(previous, 0.35, OPEN)
        motion(None, 1.3, OPEN, (place, over, angle))
        print(f"  grasp and carry verified, released at {data.body(NAMES[i]).xpos.round(5)}", flush=True)
        stacks[dst].append(stacks[src].pop())
        for peg, stack in enumerate(stacks):
            for level, ring in enumerate(stack):
                actual = data.body(NAMES[ring]).xpos
                expected = np.r_[centers[peg], 0.11 + 0.02 * level]
                if np.linalg.norm(actual - expected) > 0.005:
                    raise RuntimeError(f"{NAMES[ring]} at {actual}, expected {expected}")
    if stacks != [[], [], [2, 1, 0]]:
        raise RuntimeError(f"Unexpected final stack: {stacks}")
    print("PASS: seven transfers, right peg bottom to top: large, medium, small")


def set_camera(camera):
    camera.lookat[:] = [0.115, 0, 0.19]
    camera.azimuth = 145
    camera.elevation = -31
    camera.distance = 0.84


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    plan = parser.add_mutually_exclusive_group()
    plan.add_argument("--approach", type=Path, help="replay an exported MTC arm approach JSON")
    plan.add_argument("--transfer", type=Path, help="replay an exported MTC pick and place")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--view", action="store_true", help="show the physics run in the interactive viewer"
    )
    mode.add_argument("--video", type=Path, help="record a 3x speed MP4")
    args = parser.parse_args()
    model, centers = build()
    with ExitStack() as stack:
        frame = None
        if args.video:
            import imageio_ffmpeg

            renderer = stack.enter_context(mj.Renderer(model, height=720, width=960))
            camera = mj.MjvCamera()
            set_camera(camera)
            writer = imageio_ffmpeg.write_frames(str(args.video), (960, 720), fps=24, quality=8)
            writer.send(None)
            stack.callback(writer.close)
            next_time = 0.0

            def frame(data):
                nonlocal next_time
                if data.time >= next_time:
                    renderer.update_scene(data, camera)
                    writer.send(renderer.render())
                    next_time += 3 / 24
        elif args.view:
            from mujoco import viewer

            window = None
            next_time = 0.0
            started = None

            def frame(data):
                nonlocal window, next_time, started
                if window is None:
                    window = stack.enter_context(
                        viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False)
                    )
                    set_camera(window.cam)
                    started = time.monotonic()
                if data.time >= next_time:
                    if not window.is_running():
                        raise SystemExit
                    window.sync()
                    time.sleep(max(0, started + data.time - time.monotonic()))
                    next_time += 1 / 30

        if args.transfer:
            from transfer import replay_transfer

            replay_transfer(model, args.transfer, ARM, OPEN, centers, frame)
        elif args.approach:
            from approach import replay

            replay(model, args.approach, ARM, OPEN, frame)
        else:
            run(model, centers, frame)
        if args.view:
            while window.is_running():
                window.sync()
                time.sleep(0.05)


if __name__ == "__main__":
    main()
