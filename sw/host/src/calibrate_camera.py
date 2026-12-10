#!/usr/bin/env python3
"""Chessboard camera calibration tool for KR260 PYNQ & Stage-2 ORB-SLAM3.

Outputs JSON (`K`, `dist_coeffs`, `width`, `height`, `rms_px`) consumable by
`run_kr260_vslam.py --calib <out.json>` and prints the matching ORB-SLAM3 YAML block.
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import sys
from typing import Iterator, Optional, Tuple

import cv2
import numpy as np


def _iter_calibration_frames(
    width: int,
    height: int,
    camera: Optional[int],
    video: Optional[str],
    images_dir: Optional[str],
    stride: int,
) -> Iterator[np.ndarray]:
    if images_dir is not None:
        paths = []
        for ext in ("*.png", "*.jpg", "*.jpeg", "*.bmp"):
            paths.extend(glob.glob(os.path.join(images_dir, ext)))
        paths.sort()
        for idx in range(0, len(paths), max(1, stride)):
            im = cv2.imread(paths[idx], cv2.IMREAD_COLOR)
            if im is None:
                continue
            if (im.shape[1], im.shape[0]) != (width, height):
                im = cv2.resize(im, (width, height), interpolation=cv2.INTER_AREA)
            yield im
        return

    src: object = video if video is not None else int(camera or 0)
    cap = cv2.VideoCapture(src)
    if not cap.isOpened():
        raise RuntimeError(f"Failed to open calibration source: {src}")
    if camera is not None:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    try:
        idx = 0
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                break
            if idx % max(1, stride) == 0:
                if (frame.shape[1], frame.shape[0]) != (width, height):
                    frame = cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)
                yield frame
            idx += 1
    finally:
        cap.release()


def main() -> int:
    ap = argparse.ArgumentParser(description="Calibrate 640x480 USB camera using a chessboard")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--camera", type=int, default=None, help="USB camera index (e.g. 0)")
    src.add_argument("--video", default=None, help="Recorded chessboard video")
    src.add_argument("--images", default=None, help="Directory of chessboard images")
    ap.add_argument("--cols", type=int, default=9, help="Inner corners horizontally (default 9)")
    ap.add_argument("--rows", type=int, default=6, help="Inner corners vertically (default 6)")
    ap.add_argument("--square-m", type=float, default=0.025, help="Checker square size in meters (default 0.025)")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--stride", type=int, default=5, help="Sample every Nth frame (default 5)")
    ap.add_argument("--max-samples", type=int, default=25, help="Target valid chessboard views (default 25)")
    ap.add_argument("--out", default="sw/host/data/kr260_cam_calib.json")
    args = ap.parse_args()

    pattern = (args.cols, args.rows)
    objp = np.zeros((args.cols * args.rows, 3), dtype=np.float32)
    objp[:, :2] = np.mgrid[0 : args.cols, 0 : args.rows].T.reshape(-1, 2) * float(args.square_m)

    obj_points = []
    img_points = []
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    for frame in _iter_calibration_frames(args.width, args.height, args.camera, args.video, args.images, args.stride):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        found, corners = cv2.findChessboardCorners(gray, pattern, None)
        if found:
            corners_sub = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            obj_points.append(objp)
            img_points.append(corners_sub)
            print(f"[CALIB] Captured chessboard sample {len(img_points)}/{args.max_samples}")
            if len(img_points) >= args.max_samples:
                break

    if len(img_points) < 6:
        print(f"ERROR: Need at least 6 valid chessboard views, only found {len(img_points)}", file=sys.stderr)
        return 1

    rms, K, dist, _, _ = cv2.calibrateCamera(obj_points, img_points, (args.width, args.height), None, None)
    dist_flat = [float(x) for x in dist.ravel()[:5]]

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    payload = {
        "width": int(args.width),
        "height": int(args.height),
        "rms_px": float(rms),
        "n_samples": len(img_points),
        "K": np.asarray(K, dtype=np.float64).tolist(),
        "dist_coeffs": dist_flat,
    }
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump(payload, fh, indent=2)

    print(f"[OK] Saved calibration to {args.out} (RMS={rms:.4f} px, samples={len(img_points)})")
    print("\nORB-SLAM3 YAML snippet:")
    print(f"Camera1.fx: {K[0, 0]:.4f}")
    print(f"Camera1.fy: {K[1, 1]:.4f}")
    print(f"Camera1.cx: {K[0, 2]:.4f}")
    print(f"Camera1.cy: {K[1, 2]:.4f}")
    print(f"Camera1.k1: {dist_flat[0]:.6f}")
    print(f"Camera1.k2: {dist_flat[1]:.6f}")
    print(f"Camera1.p1: {dist_flat[2]:.6f}")
    print(f"Camera1.p2: {dist_flat[3]:.6f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
