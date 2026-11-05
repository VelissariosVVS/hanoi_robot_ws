#!/usr/bin/env python3

import math
import os
import struct


SEGMENTS = 96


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

    if length == 0.0:
        return (0.0, 0.0, 0.0)

    return (
        nx / length,
        ny / length,
        nz / length
    )


def add_triangle(triangles, a, b, c):
    triangles.append(
        (
            normal(a, b, c),
            a,
            b,
            c
        )
    )


def create_ring(
    filename,
    inner_radius,
    outer_radius,
    height
):
    triangles = []

    bottom_z = -height / 2.0
    top_z = height / 2.0

    for i in range(SEGMENTS):
        a0 = 2.0 * math.pi * i / SEGMENTS
        a1 = 2.0 * math.pi * (i + 1) / SEGMENTS

        ob0 = (
            outer_radius * math.cos(a0),
            outer_radius * math.sin(a0),
            bottom_z
        )

        ob1 = (
            outer_radius * math.cos(a1),
            outer_radius * math.sin(a1),
            bottom_z
        )

        ot0 = (
            outer_radius * math.cos(a0),
            outer_radius * math.sin(a0),
            top_z
        )

        ot1 = (
            outer_radius * math.cos(a1),
            outer_radius * math.sin(a1),
            top_z
        )

        ib0 = (
            inner_radius * math.cos(a0),
            inner_radius * math.sin(a0),
            bottom_z
        )

        ib1 = (
            inner_radius * math.cos(a1),
            inner_radius * math.sin(a1),
            bottom_z
        )

        it0 = (
            inner_radius * math.cos(a0),
            inner_radius * math.sin(a0),
            top_z
        )

        it1 = (
            inner_radius * math.cos(a1),
            inner_radius * math.sin(a1),
            top_z
        )

        # Top surface
        add_triangle(triangles, ot0, ot1, it1)
        add_triangle(triangles, ot0, it1, it0)

        # Bottom surface
        add_triangle(triangles, ob0, ib1, ob1)
        add_triangle(triangles, ob0, ib0, ib1)

        # Outer wall
        add_triangle(triangles, ob0, ob1, ot1)
        add_triangle(triangles, ob0, ot1, ot0)

        # Inner wall
        add_triangle(triangles, ib0, it1, ib1)
        add_triangle(triangles, ib0, it0, it1)

    with open(filename, "wb") as f:
        header = b"Hanoi ring mesh".ljust(80, b"\0")

        f.write(header)
        f.write(struct.pack("<I", len(triangles)))

        for n, a, b, c in triangles:
            f.write(
                struct.pack(
                    "<12fH",
                    n[0], n[1], n[2],
                    a[0], a[1], a[2],
                    b[0], b[1], b[2],
                    c[0], c[1], c[2],
                    0
                )
            )

    print(f"Created: {filename}")


def main():
    script_dir = os.path.dirname(
        os.path.abspath(__file__)
    )

    output_dir = os.path.join(
        script_dir,
        "..",
        "meshes",
        "hanoi"
    )

    output_dir = os.path.abspath(output_dir)

    os.makedirs(
        output_dir,
        exist_ok=True
    )

    create_ring(
        os.path.join(output_dir, "ring_small.stl"),
        inner_radius=0.025,
        outer_radius=0.035,
        height=0.020
    )

    create_ring(
        os.path.join(output_dir, "ring_medium.stl"),
        inner_radius=0.0325,
        outer_radius=0.0425,
        height=0.020
    )

    create_ring(
        os.path.join(output_dir, "ring_large.stl"),
        inner_radius=0.040,
        outer_radius=0.050,
        height=0.020
    )


if __name__ == "__main__":
    main()

