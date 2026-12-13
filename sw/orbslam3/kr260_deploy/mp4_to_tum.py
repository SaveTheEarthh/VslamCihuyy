#!/usr/bin/env python3
"""Convert an .mp4 into a TUM-style sequence (rgb/*.png + rgb.txt) for ORB_SLAM3 mono_tum."""

from __future__ import annotations

import argparse
import os
import sys

import cv2


def _resize_frame(img, width: int, height: int, mode: str = "crop"):
    """Same center-crop + INTER_AREA logic as sw/host/src/run_kr260_vslam.py."""
    ih, iw = img.shape[:2]
    if (iw, ih) == (width, height):
        return img
    if mode == "crop":
        target_ar = float(width) / float(max(1, height))
        src_ar = float(iw) / float(max(1, ih))
        if abs(src_ar - target_ar) > 0.01 * target_ar:
            if src_ar > target_ar:
                new_w = max(1, int(round(ih * target_ar)))
                x0 = max(0, (iw - new_w) // 2)
                img = img[:, x0 : x0 + new_w]
            else:
                new_h = max(1, int(round(iw / target_ar)))
                y0 = max(0, (ih - new_h) // 2)
                img = img[y0 : y0 + new_h, :]
    return cv2.resize(img, (width, height), interpolation=cv2.INTER_AREA)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--video", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--resize-mode", choices=["crop", "stretch"], default="crop")
    ap.add_argument("--stride", type=int, default=1)
    ap.add_argument("--max-frames", type=int, default=0)
    ap.add_argument("--fps", type=float, default=0.0, help="0 = auto from video (fallback 30)")
    args = ap.parse_args()

    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        print(f"ERROR: cannot open video {args.video}", file=sys.stderr)
        return 1
    src_fps = args.fps if args.fps > 0 else float(cap.get(cv2.CAP_PROP_FPS) or 0.0)
    if src_fps <= 0.0 or src_fps != src_fps:
        src_fps = 30.0
    stride = max(1, args.stride)

    rgb_dir = os.path.join(args.out_dir, "rgb")
    os.makedirs(rgb_dir, exist_ok=True)
    lines = []
    raw_idx = 0
    emitted = 0
    while True:
        ok, bgr = cap.read()
        if not ok:
            break
        if raw_idx % stride == 0:
            if args.max_frames > 0 and emitted >= args.max_frames:
                break
            bgr = _resize_frame(bgr, args.width, args.height, args.resize_mode)
            ts = f"{raw_idx / src_fps:.6f}"
            cv2.imwrite(os.path.join(rgb_dir, f"{ts}.png"), bgr)
            lines.append(f"{ts} rgb/{ts}.png")
            emitted += 1
        raw_idx += 1
    cap.release()

    with open(os.path.join(args.out_dir, "rgb.txt"), "w", encoding="utf-8") as fh:
        fh.write("# color images\n# file: '%s'\n# timestamp filename\n" % os.path.basename(args.video))
        fh.write("\n".join(lines) + ("\n" if lines else ""))

    print(
        f"[MP4_TO_TUM] frames={emitted} res={args.width}x{args.height} src_fps={src_fps:.3f} "
        f"eff_fps={src_fps / stride:.3f} stride={stride} out={args.out_dir}"
    )
    return 0 if emitted > 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
