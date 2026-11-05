import math
import struct
from pathlib import Path


OUTPUT_DIR = (
    Path.home()
    / "hanoi_robot_ws"
    / "src"
    / "hanoi_robot_description"
    / "meshes"
    / "hanoi"
)


def normal(a, b, c):
    ux = b[0] - a[0]
    uy = b[1] - a[1]
    uz = b[2] - a[2]

    vx = c[0] - a[0]
    vy = c[1] - a[1]
    vz = c[2] - a[2]

    nx = uy * vz - uz * vy
    ny = uz * vx - ux * vz
    nz = ux * vy - uy * vx

    length = math.sqrt(nx * nx + ny * ny + nz * nz)

    if length == 0:
        return (0.0, 0.0, 0.0)

    return (
        nx / length,
        ny / length,
        nz / length,
    )


def write_stl(filename, triangles):

    with open(filename, "wb") as f:

        header = b"Hanoi ring mesh"
        header = header.ljust(80, b" ")

        f.write(header)
        f.write(struct.pack("<I", len(triangles)))

        for a, b, c in triangles:

            n = normal(a, b, c)

            f.write(
                struct.pack(
                    "<3f",
                    n[0],
                    n[1],
                    n[2],
                )
            )

            for vertex in (a, b, c):

                f.write(
                    struct.pack(
                        "<3f",
                        vertex[0],
                        vertex[1],
                        vertex[2],
                    )
                )

            f.write(struct.pack("<H", 0))


def create_ring(
    outer_radius,
    inner_radius,
    height,
    segments=128,
):

    triangles = []

    z_bottom = -height / 2.0
    z_top = height / 2.0

    for i in range(segments):

        a0 = 2.0 * math.pi * i / segments
        a1 = 2.0 * math.pi * (i + 1) / segments

        c0 = math.cos(a0)
        s0 = math.sin(a0)

        c1 = math.cos(a1)
        s1 = math.sin(a1)

        ot0 = (
            outer_radius * c0,
            outer_radius * s0,
            z_top,
        )

        ot1 = (
            outer_radius * c1,
            outer_radius * s1,
            z_top,
        )

        ob0 = (
            outer_radius * c0,
            outer_radius * s0,
            z_bottom,
        )

        ob1 = (
            outer_radius * c1,
            outer_radius * s1,
            z_bottom,
        )

        it0 = (
            inner_radius * c0,
            inner_radius * s0,
            z_top,
        )

        it1 = (
            inner_radius * c1,
            inner_radius * s1,
            z_top,
        )

        ib0 = (
            inner_radius * c0,
            inner_radius * s0,
            z_bottom,
        )

        ib1 = (
            inner_radius * c1,
            inner_radius * s1,
            z_bottom,
        )

        # Top
        triangles.append((ot0, ot1, it1))
        triangles.append((ot0, it1, it0))

        # Bottom
        triangles.append((ob0, ib1, ob1))
        triangles.append((ob0, ib0, ib1))

        # Outer wall
        triangles.append((ob0, ob1, ot1))
        triangles.append((ob0, ot1, ot0))

        # Inner wall
        triangles.append((ib0, it1, ib1))
        triangles.append((ib0, it0, it1))

    return triangles


def main():

    OUTPUT_DIR.mkdir(
        parents=True,
        exist_ok=True,
    )

    rings = {
        "ring_large.stl": 0.040,
        "ring_medium.stl": 0.032,
        "ring_small.stl": 0.024,
    }

    inner_radius = 0.011
    height = 0.010

    for filename, outer_radius in rings.items():

        triangles = create_ring(
            outer_radius=outer_radius,
            inner_radius=inner_radius,
            height=height,
        )

        output_path = OUTPUT_DIR / filename

        write_stl(
            output_path,
            triangles,
        )

        print(
            f"Created: {output_path}"
        )


if __name__ == "__main__":
    main()
