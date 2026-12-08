#!/usr/bin/env python3
"""Reproduce the preliminary Logitech C310 intrinsic calibration."""

import argparse
from pathlib import Path

import cv2 as cv
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image_directory", type=Path, help="Directory containing view-*.png")
    parser.add_argument("--square-mm", type=float, default=30.0)
    parser.add_argument("--cell-width-mm", type=float, help="Override horizontal grid spacing")
    parser.add_argument("--cell-height-mm", type=float, help="Override vertical grid spacing")
    args = parser.parse_args()
    spacing = np.array([
        args.square_mm if args.cell_width_mm is None else args.cell_width_mm,
        args.square_mm if args.cell_height_mm is None else args.cell_height_mm,
    ])
    if not np.all(np.isfinite(spacing)) or np.any(spacing <= 0):
        parser.error("Grid spacing must be finite and positive")
    print(f"Grid spacing: {spacing[0]:g} × {spacing[1]:g} mm (width × height)")

    pattern = (8, 6)
    image_size = (1280, 720)
    grid = np.zeros((48, 3), np.float32)
    grid[:, :2] = np.mgrid[0:8, 0:6].T.reshape(-1, 2) * (spacing / 1000)
    files = sorted(args.image_directory.glob("view-*.png"))
    if len(files) < 4:
        parser.error("Provide at least four views for the full and leave-first-out fits")

    points = []
    for path in files:
        gray = cv.imread(str(path), cv.IMREAD_GRAYSCALE)
        if gray is None or gray.shape[::-1] != image_size:
            parser.error(f"{path}: expected a readable 1280 × 720 image")
        found, corners = cv.findChessboardCornersSB(gray, pattern, cv.CALIB_CB_EXHAUSTIVE)
        if not found:
            parser.error(f"{path}: could not detect the 8 × 6 inner corners")
        points.append(corners)

    for label, start in (("All views", 0), ("Omit first view", 1)):
        subset = points[start:]
        rms, matrix, distortion, rotations, translations, deviations, _, errors = (
            cv.calibrateCameraExtended([grid] * len(subset), subset, image_size, None, None)
        )
        print(f"\n{label} | RMS: {rms:.6f} px")
        print("Camera matrix (px)\n", matrix)
        print("Distortion coefficients (k1, k2, p1, p2, k3):", distortion.ravel())
        print("Standard deviations (fx, fy, cx, cy), px:", deviations.ravel()[:4])
        for path, corners, rotation, translation, error in zip(
            files[start:], subset, rotations, translations, errors.ravel()
        ):
            xy = corners.reshape(-1, 2)
            normal = cv.Rodrigues(rotation)[0][:, 2]
            tilt = np.degrees(np.arccos(np.clip(abs(normal[2]), 0, 1)))
            print(
                f"{path.name} | bounds {xy.min(0).astype(int)}–{xy.max(0).astype(int)} px"
                f" | tilt {tilt:.1f}° | optical-axis depth {translation[2, 0]:.3f} m"
                f" | RMS {error:.3f} px"
            )


if __name__ == "__main__":
    main()
