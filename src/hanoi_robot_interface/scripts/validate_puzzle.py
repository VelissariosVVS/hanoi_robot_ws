#!/usr/bin/env python3
"""Validate the puzzle package and the measured start without motion."""

from pathlib import Path

from puzzle_pi import check_start, connected_arm, validated_package


def main():
    try:
        stages, digest, _, _ = validated_package(Path(__file__).resolve().parent)
        with connected_arm() as arm:
            check_start(arm, stages[0])
        print(f"Validated {len(stages)} stages. SHA-256 {digest}. No motion requested.")
        return 0
    except (OSError, RuntimeError, ValueError, KeyError, TypeError, ImportError) as error:
        print(f"Validation failed: {error}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
