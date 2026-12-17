#!/usr/bin/env python3
"""Convert an EuRoC MAV zip (cam0 + Vicon groundtruth) into a TUM-style sequence for ORB_SLAM3 mono_tum.

Output: <out-dir>/rgb/<ts>.png, <out-dir>/rgb.txt, <out-dir>/groundtruth.txt
Images are horizontally center-cropped (752x480 -> 640x480, x0=56); no scaling, so only cx changes.
"""

from __future__ import annotations

import argparse
import os
import sys
import zipfile

import cv2
import numpy as np


def _ts(ts_ns: int) -> str:
    """Integer ns -> 'sec.microsec' string without float64 loss."""
    return f"{ts_ns // 1_000_000_000}.{(ts_ns % 1_000_000_000) // 1000:06d}"


def _csv_rows(zf: zipfile.ZipFile, name: str):
    for line in zf.read(name).decode("utf-8").splitlines():
        line = line.strip()
        if line and not line.startswith("#"):
            yield line.split(",")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--zip", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--stride", type=int, default=1)
    ap.add_argument("--max-frames", type=int, default=0)
    args = ap.parse_args()

    stride = max(1, args.stride)
    rgb_dir = os.path.join(args.out_dir, "rgb")
    os.makedirs(rgb_dir, exist_ok=True)
    base = os.path.basename(args.zip)

    lines = []
    x0 = -1
    with zipfile.ZipFile(args.zip) as zf:
        rows = list(_csv_rows(zf, "mav0/cam0/data.csv"))
        emitted = 0
        for raw_idx, row in enumerate(rows):
            if raw_idx % stride != 0:
                continue
            if args.max_frames > 0 and emitted >= args.max_frames:
                break
            ts_ns = int(row[0])
            fname = row[1].strip()
            buf = np.frombuffer(zf.read(f"mav0/cam0/data/{fname}"), np.uint8)
            img = cv2.imdecode(buf, cv2.IMREAD_GRAYSCALE)
            if img is None:
                raise ValueError(f"cannot decode {fname}")
            h, w = img.shape[:2]
            if h != args.height or w < args.width:
                raise ValueError(f"unexpected frame size {w}x{h}, need h={args.height} and w>={args.width}")
            x0 = (w - args.width) // 2
            img = img[:, x0 : x0 + args.width]
            ts = _ts(ts_ns)
            cv2.imwrite(os.path.join(rgb_dir, f"{ts}.png"), img)
            lines.append(f"{ts} rgb/{ts}.png")
            emitted += 1

        gt_lines = []
        for r in _csv_rows(zf, "mav0/state_groundtruth_estimate0/data.csv"):
            ts = _ts(int(r[0]))
            px, py, pz = r[1], r[2], r[3]
            qw, qx, qy, qz = r[4], r[5], r[6], r[7]
            gt_lines.append(f"{ts} {px} {py} {pz} {qx} {qy} {qz} {qw}")

    with open(os.path.join(args.out_dir, "rgb.txt"), "w", encoding="utf-8") as fh:
        fh.write(f"# color images\n# file: '{base}'\n# timestamp filename\n")
        fh.write("\n".join(lines) + ("\n" if lines else ""))
    with open(os.path.join(args.out_dir, "groundtruth.txt"), "w", encoding="utf-8") as fh:
        fh.write(f"# ground truth trajectory\n# file: '{base}'\n# timestamp tx ty tz qx qy qz qw\n")
        fh.write("\n".join(gt_lines) + ("\n" if gt_lines else ""))

    print(
        f"[EUROC_TO_TUM] frames={len(lines)} gt_poses={len(gt_lines)} crop_x0={x0} "
        f"res={args.width}x{args.height} out={args.out_dir}"
    )
    return 0 if lines else 1


if __name__ == "__main__":
    raise SystemExit(main())
