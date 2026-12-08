#!/usr/bin/env python3
"""Capture C310 checkerboard views. Press Space to save and Q to close."""

import argparse
from pathlib import Path

import cv2 as cv


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output_directory", type=Path)
    parser.add_argument("--device", help="V4L2 capture device, defaults to the C310 by-id link")
    args = parser.parse_args()
    device = args.device
    if device is None:
        matches = list(Path("/dev/v4l/by-id").glob("*C310*video-index0"))
        if len(matches) != 1:
            parser.error("Could not identify one C310 capture device. Specify --device.")
        device = str(matches[0])

    folder = args.output_directory
    folder.mkdir(parents=True, exist_ok=True)
    views = list(folder.glob("view-*.png"))
    number = max((int(path.stem[5:]) for path in views if path.stem[5:].isdigit()), default=0)
    count = len(views)
    camera = cv.VideoCapture(device, cv.CAP_V4L2)
    camera.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*"MJPG"))
    camera.set(cv.CAP_PROP_FRAME_WIDTH, 1280)
    camera.set(cv.CAP_PROP_FRAME_HEIGHT, 720)
    window = "C310 calibration"
    status = "Move or tilt screen"
    try:
        if not camera.isOpened():
            raise SystemExit(f"Could not open {device}")
        cv.namedWindow(window, cv.WINDOW_NORMAL | cv.WINDOW_KEEPRATIO)
        cv.resizeWindow(window, 960, 540)
        while True:
            ok, frame = camera.read()
            if not ok or frame.shape[:2] != (720, 1280):
                raise SystemExit("Could not read a 1280 × 720 frame")
            preview = frame.copy()
            cv.rectangle(preview, (0, 0), (1280, 46), (0, 0, 0), -1)
            cv.putText(
                preview, f"{count} saved | {status} | Space: capture   Q: close",
                (12, 31), cv.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2
            )
            cv.imshow(window, preview)
            key = cv.waitKey(1) & 0xFF
            if key in (ord("q"), 27) or cv.getWindowProperty(window, cv.WND_PROP_VISIBLE) < 1:
                break
            if key == ord(" "):
                gray = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
                found, _ = cv.findChessboardCornersSB(gray, (8, 6), cv.CALIB_CB_EXHAUSTIVE)
                if not found:
                    status = "Show all 48 corners and a white margin"
                    continue
                path = folder / f"view-{number + 1:02d}.png"
                if cv.imwrite(str(path), frame):
                    number += 1
                    count += 1
                    status = "Saved. Change screen position or tilt"
                    print(f"Saved {path}", flush=True)
                else:
                    status = "Could not save frame"
    finally:
        camera.release()
        cv.destroyAllWindows()


if __name__ == "__main__":
    main()
