# ---------------------------------------------------------
# Towers of Hanoi task planner
#
# Convention:
#   disk_1 = largest disk
#   disk_3 = smallest disk
#
# Peg stacks are stored bottom -> top.
# ---------------------------------------------------------


NUM_DISKS = 3

TABLE_TOP_Z = -0.025
DISK_HEIGHT = 0.020


PEG_POSITIONS = {
    "peg_1": {
        "x": 0.25,
        "y": -0.15,
    },
    "peg_2": {
        "x": 0.25,
        "y": 0.00,
    },
    "peg_3": {
        "x": 0.25,
        "y": 0.15,
    },
}


def disk_center_z(level):
    """
    Return the Z coordinate of the center of a disk.

    level = 0 -> disk resting directly on the table
    level = 1 -> second disk in the stack
    level = 2 -> third disk in the stack
    """

    return (
        TABLE_TOP_Z
        + DISK_HEIGHT / 2.0
        + level * DISK_HEIGHT
    )


def solve_hanoi(
    number_of_disks,
    source,
    destination,
    auxiliary,
    disk_number=1
):
    """
    Generate Towers of Hanoi moves recursively.

    disk_1 is the largest disk.
    Higher disk numbers correspond to smaller disks.

    Each move has the form:

        (disk, source_peg, destination_peg)
    """

    if number_of_disks == 1:
        return [
            (
                f"disk_{disk_number}",
                source,
                destination
            )
        ]

    moves = []

    # Move the smaller disks out of the way
    moves.extend(
        solve_hanoi(
            number_of_disks - 1,
            source,
            auxiliary,
            destination,
            disk_number + 1
        )
    )

    # Move the largest disk of this recursive problem
    moves.append(
        (
            f"disk_{disk_number}",
            source,
            destination
        )
    )

    # Move the smaller disks onto that disk
    moves.extend(
        solve_hanoi(
            number_of_disks - 1,
            auxiliary,
            destination,
            source,
            disk_number + 1
        )
    )

    return moves


def main():

    # -----------------------------------------------------
    # Initial Hanoi state
    # Bottom -> top
    # -----------------------------------------------------

    pegs = {
        "peg_1": [
            "disk_1",
            "disk_2",
            "disk_3"
        ],

        "peg_2": [],

        "peg_3": []
    }

    moves = solve_hanoi(
        NUM_DISKS,
        source="peg_1",
        destination="peg_3",
        auxiliary="peg_2"
    )

    print("\nGenerated Hanoi solution:\n")

    for number, move in enumerate(moves, start=1):

        disk, source, destination = move

        # -------------------------------------------------
        # Safety check
        # The requested disk MUST be the top disk.
        # -------------------------------------------------

        if not pegs[source]:
            raise RuntimeError(
                f"{source} is empty."
            )

        if pegs[source][-1] != disk:
            raise RuntimeError(
                f"Illegal move: trying to move {disk}, "
                f"but top disk of {source} is "
                f"{pegs[source][-1]}"
            )

        # -------------------------------------------------
        # Current source pose
        #
        # len(source)-1 gives the level of the top disk.
        # -------------------------------------------------

        source_level = len(pegs[source]) - 1

        source_z = disk_center_z(
            source_level
        )

        source_x = PEG_POSITIONS[source]["x"]
        source_y = PEG_POSITIONS[source]["y"]

        # -------------------------------------------------
        # Destination pose
        #
        # Number of disks already there = level at which
        # the new disk will be placed.
        # -------------------------------------------------

        destination_level = len(
            pegs[destination]
        )

        destination_z = disk_center_z(
            destination_level
        )

        destination_x = PEG_POSITIONS[destination]["x"]
        destination_y = PEG_POSITIONS[destination]["y"]

        # -------------------------------------------------
        # Print movement information
        # -------------------------------------------------

        print(
            f"Move {number}: "
            f"{disk}: {source} -> {destination}"
        )

        print(
            "  Pick pose:  "
            f"x={source_x:.3f}, "
            f"y={source_y:.3f}, "
            f"z={source_z:.3f}"
        )

        print(
            "  Place pose: "
            f"x={destination_x:.3f}, "
            f"y={destination_y:.3f}, "
            f"z={destination_z:.3f}"
        )

        # -------------------------------------------------
        # Update logical state
        # -------------------------------------------------

        moved_disk = pegs[source].pop()

        pegs[destination].append(
            moved_disk
        )

        print(
            f"  State: {pegs}\n"
        )

    print("Final state:")
    print(pegs)


if __name__ == '__main__':
    main()
