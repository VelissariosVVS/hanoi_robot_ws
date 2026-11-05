import math


# Dimensions in meters
OUTER_RADIUS = 0.060
INNER_RADIUS = 0.020
HEIGHT = 0.020

SEGMENTS = 64

OUTPUT_FILE = "meshes/disk_1.stl"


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
        nz / length
    )


def write_triangle(file, a, b, c):
    n = normal(a, b, c)

    file.write(
        f"  facet normal {n[0]} {n[1]} {n[2]}\n"
    )
    file.write("    outer loop\n")

    for vertex in (a, b, c):
        file.write(
            f"      vertex {vertex[0]} {vertex[1]} {vertex[2]}\n"
        )

    file.write("    endloop\n")
    file.write("  endfacet\n")


def main():

    z_bottom = -HEIGHT / 2.0
    z_top = HEIGHT / 2.0

    with open(OUTPUT_FILE, "w") as file:

        file.write("solid hanoi_disk\n")

        for i in range(SEGMENTS):

            angle1 = 2.0 * math.pi * i / SEGMENTS
            angle2 = 2.0 * math.pi * (i + 1) / SEGMENTS

            # Outer circle
            o1_bottom = (
                OUTER_RADIUS * math.cos(angle1),
                OUTER_RADIUS * math.sin(angle1),
                z_bottom
            )

            o2_bottom = (
                OUTER_RADIUS * math.cos(angle2),
                OUTER_RADIUS * math.sin(angle2),
                z_bottom
            )

            o1_top = (
                OUTER_RADIUS * math.cos(angle1),
                OUTER_RADIUS * math.sin(angle1),
                z_top
            )

            o2_top = (
                OUTER_RADIUS * math.cos(angle2),
                OUTER_RADIUS * math.sin(angle2),
                z_top
            )

            # Inner circle
            i1_bottom = (
                INNER_RADIUS * math.cos(angle1),
                INNER_RADIUS * math.sin(angle1),
                z_bottom
            )

            i2_bottom = (
                INNER_RADIUS * math.cos(angle2),
                INNER_RADIUS * math.sin(angle2),
                z_bottom
            )

            i1_top = (
                INNER_RADIUS * math.cos(angle1),
                INNER_RADIUS * math.sin(angle1),
                z_top
            )

            i2_top = (
                INNER_RADIUS * math.cos(angle2),
                INNER_RADIUS * math.sin(angle2),
                z_top
            )

            # Top surface
            write_triangle(file, o1_top, o2_top, i1_top)
            write_triangle(file, o2_top, i2_top, i1_top)

            # Bottom surface
            write_triangle(file, o1_bottom, i1_bottom, o2_bottom)
            write_triangle(file, o2_bottom, i1_bottom, i2_bottom)

            # Outer wall
            write_triangle(file, o1_bottom, o2_bottom, o1_top)
            write_triangle(file, o2_bottom, o2_top, o1_top)

            # Inner wall
            write_triangle(file, i1_bottom, i1_top, i2_bottom)
            write_triangle(file, i2_bottom, i1_top, i2_top)

        file.write("endsolid hanoi_disk\n")


if __name__ == "__main__":
    main()
