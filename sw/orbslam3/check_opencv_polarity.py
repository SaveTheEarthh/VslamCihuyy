#!/usr/bin/env python3
"""Verify PL orientation & rBRIEF descriptor parity against OpenCV / ORB-SLAM3 (DBoW2).

Confirms that `orient_moments.sv` + `trig_decoder.sv` + `rbrief_fast.sv` match
OpenCV `ORB::compute()` angle sign and descriptor bit polarity (so DBoW2 `ORBvoc.txt`
loop closing works without 180-deg inverted angles or inverted descriptor bits).

Uses only `cv2` + `numpy` (no `PIL.Image.Resampling`, compatible with Ubuntu 22.04).
"""

from __future__ import annotations

import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "../.."))
for _p in (
    os.path.join(ROOT, "common/model"),
    os.path.join(ROOT, "hw/frontend_top/model"),
    os.path.join(ROOT, "hw/orientation/model"),
    os.path.join(ROOT, "hw/rbrief/model"),
    os.path.join(ROOT, "sw/host/src"),
):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from vslam_cfg import CFG  # noqa: E402
from orb_frontend_golden import fast_score, gaussian7, nms3x3  # noqa: E402
from orientation_only import HALF, OrientationModule  # noqa: E402
from rbrief_python import make_pattern, rbrief as pl_rbrief  # noqa: E402
from trig_decoder import decode_trig  # noqa: E402
from orb_records import angle_deg_from_u16, angle_u16_from_quad_sec  # noqa: E402

_POPCOUNT_LUT = np.array([bin(i).count("1") for i in range(256)], dtype=np.uint8)


def _cv_ic_angle(im: np.ndarray, cx: int, cy: int) -> float:
    u_max = [15, 15, 15, 15, 14, 14, 14, 13, 13, 12, 11, 10, 9, 8, 6, 3]
    m01 = 0
    m10 = 0
    for v in range(-15, 16):
        um = u_max[abs(v)]
        for u in range(-um, um + 1):
            val = int(im[cy + v, cx + u])
            m10 += u * val
            m01 += v * val
    return math.degrees(math.atan2(m01, m10)) % 360.0


def _ang_diff_deg(a: float, b: float) -> float:
    return abs((a - b + 180.0) % 360.0 - 180.0)


def main() -> int:
    img_path = os.path.join(ROOT, "hw/frontend_top/sim/input_custom.jpg")
    raw = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
    if raw is None:
        raise FileNotFoundError(f"Failed to read {img_path}")
    img = cv2.resize(raw, (640, 480), interpolation=cv2.INTER_AREA)

    g = gaussian7(img)
    s = fast_score(img, int(CFG.FAST_THR))
    kps_raw = nms3x3(s)
    kps_g = [
        (x - 3, y - 3)
        for (x, y, _sc) in kps_raw
        if 35 <= x <= 640 - 36 and 35 <= y <= 480 - 36
    ][:150]
    assert len(kps_g) >= 50, f"Too few interior keypoints: {len(kps_g)}"

    ori_mod = OrientationModule(
        n_sectors=int(CFG.N_SECT), rounding="paper", tan_frac_bits=int(CFG.ORIENT_TAN_FRAC)
    )
    ori_res = ori_mod.process_image(g, keypoints=kps_g)
    pattern = make_pattern(seed=int(CFG.PATTERN_SEED))
    g6 = (g >> 2).tolist()

    pl_descs = []
    trig_angles = []
    u16_angles = []
    cv_angles = []
    for r in ori_res:
        c_val, s_val = decode_trig(r.quadrant, r.sector)
        trig_ang = math.degrees(math.atan2(s_val, c_val)) % 360.0
        u16_ang = angle_deg_from_u16(angle_u16_from_quad_sec(r.quadrant, r.sector, n_sect=int(CFG.N_SECT)))
        cv_ang = _cv_ic_angle(g, r.x, r.y)
        trig_angles.append(trig_ang)
        u16_angles.append(u16_ang)
        cv_angles.append(cv_ang)

        win37 = [g6[row][r.x - HALF : r.x + HALF + 1] for row in range(r.y - HALF, r.y + HALF + 1)]
        d_int = pl_rbrief(win37, pattern, c_val, s_val)
        pl_descs.append(np.frombuffer(int(d_int).to_bytes(32, "little"), dtype=np.uint8))

    pl_descs_arr = np.vstack(pl_descs)

    med_trig_u16 = float(np.median([_ang_diff_deg(a, b) for a, b in zip(trig_angles, u16_angles)]))
    med_u16_cv = float(np.median([_ang_diff_deg(a, b) for a, b in zip(u16_angles, cv_angles)]))
    print(f"Tested {len(ori_res)} interior keypoints on 640x480 input_custom.jpg:")
    print(f"  median |trig_angle - u16_angle|  : {med_trig_u16:.2f} deg")
    print(f"  median |u16_angle  - cv_ic_angle|: {med_u16_cv:.2f} deg (37x37 square vs 31x31 circle)")

    orb = cv2.ORB_create(nfeatures=1000, scaleFactor=1.2, nlevels=1, edgeThreshold=31, patchSize=31, fastThreshold=20)
    variants = [
        ("OpenCV(u16_angle)", u16_angles),
        ("OpenCV(trig_angle)", trig_angles),
        ("OpenCV(cv_ic_angle)", cv_angles),
        ("OpenCV(180 - u16_angle)", [(180.0 - a) % 360.0 for a in u16_angles]),
        ("OpenCV(-u16_angle)", [(-a) % 360.0 for a in u16_angles]),
        ("OpenCV(u16_angle + 180)", [(a + 180.0) % 360.0 for a in u16_angles]),
    ]

    medians = {}
    inv_medians = {}
    print("Descriptor Hamming distance vs OpenCV ORB::compute (256-bit; random=128):")
    for label, angs in variants:
        kps = [
            cv2.KeyPoint(float(r.x + 3), float(r.y + 3), 31.0, float(a), 100.0, 0)
            for r, a in zip(ori_res, angs)
        ]
        kout, dout = orb.compute(img, kps)
        assert len(kout) == len(ori_res), f"{label}: OpenCV dropped keypoints ({len(kout)} != {len(ori_res)})"
        d = _POPCOUNT_LUT[pl_descs_arr ^ dout].sum(axis=1)
        d_inv = _POPCOUNT_LUT[pl_descs_arr ^ (dout ^ 0xFF)].sum(axis=1)
        med = float(np.median(d))
        inv_med = float(np.median(d_inv))
        medians[label] = med
        inv_medians[label] = inv_med
        print(
            f"  {label:26s}: median={med:5.1f} mean={float(np.mean(d)):5.1f} "
            f"p10={float(np.percentile(d, 10)):4.1f} p90={float(np.percentile(d, 90)):5.1f} "
            f"(inv_med={inv_med:5.1f})"
        )

    med_u16 = medians["OpenCV(u16_angle)"]
    assert med_trig_u16 < 1.0, f"|trig_angle - u16_angle| too large: {med_trig_u16:.2f} deg"
    assert med_u16 < 40.0, f"PL vs OpenCV(u16_angle) median Hamming {med_u16:.1f} >= 40.0"
    assert med_u16 < inv_medians["OpenCV(u16_angle)"] - 50.0, "Descriptor bits appear inverted!"
    for flip_lbl in ("OpenCV(180 - u16_angle)", "OpenCV(-u16_angle)", "OpenCV(u16_angle + 180)"):
        assert med_u16 < medians[flip_lbl] - 50.0, (
            f"Angle polarity ambiguous vs {flip_lbl}: {med_u16:.1f} vs {medians[flip_lbl]:.1f}"
        )

    print("OPENCV_POLARITY_CHECK: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
