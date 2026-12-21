#!/usr/bin/env python3
"""
End-to-end golden model and visualization dashboard for vslam_pl_top
(ORB Extractor IP + ORB Matcher IP).

Modes:
  gen  : Generate 2-frame stimulus pixels (pl_f0_pixels.hex, pl_f1_pixels.hex),
         pattern_rom.hex, Buffer-A expected records in canonical level order,
         ratio_lim[257], bit-exact ORB-SLAM3-rule expected matches, and
         pl_golden_meta.json.
  plot : Parse RTL dumps (hw_pl_f0_rec.hex, hw_pl_f1_rec.hex, hw_pl_matches.hex),
         verify 100% bit-exact match against golden, and render
         vslam_pl_frontend_visual.png.
"""
import argparse
import json
import math
import os
import sys
from typing import Dict, List, Tuple

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
HW_DIR = os.path.normpath(os.path.join(HERE, "../.."))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "../../../common/model")))
sys.path.insert(0, os.path.join(HW_DIR, "pyramid/model"))
sys.path.insert(0, os.path.join(HW_DIR, "frontend_top/model"))
sys.path.insert(0, os.path.join(HW_DIR, "orientation/model"))
sys.path.insert(0, os.path.join(HW_DIR, "rbrief/model"))

from vslam_cfg import CFG
from orb_pyramid_golden import build_pyramid, write_hex
from orb_frontend_golden import gaussian7, fast_score, nms3x3
from orientation_only import HALF as ORI_HALF, OrientationModule
from rbrief_python import make_pattern, dump_pattern_rom, rbrief as rbrief_desc
from trig_decoder import decode_trig

# Integer Q0.8 multipliers for 1.2^level matching RTL / testbench integer scaling
SCALE_Q8 = (256, 307, 369, 442)
_POPCOUNT_LUT = np.array([bin(i).count("1") for i in range(256)], dtype=np.int32)


def angle_u16_from_quad_sec(quad: int, sector: int) -> int:
    """Convert (quadrant, sector) to 16-bit binary angle (65536 = 360 deg), matching orb_record_writer.sv."""
    q = quad & 0x3
    s = sector & 0xF
    if q == 1:
        bin_idx = (0 << 4) | s
    elif q == 0:
        bin_idx = (1 << 4) | ((~s) & 0xF)
    elif q == 3:
        bin_idx = (2 << 4) | s
    else:
        bin_idx = (3 << 4) | ((~s) & 0xF)
    return (bin_idx << 10) | 512


def angle_deg_from_u16(angle_u16: int) -> float:
    return (float(angle_u16) * 360.0) / 65536.0


def orb_ratio_table(ratio: float) -> List[int]:
    """Generate ratio table matching orb_ratio_table() in orb_match.h."""
    r32 = np.float32(ratio)
    lim: List[int] = []
    for s in range(int(CFG.MATCH_LIM_LEN)):
        n = 0
        thresh = np.float32(np.float32(s) * r32)
        while n <= 256 and (ratio <= 0.0 or np.float32(n) < thresh):
            n += 1
        lim.append(n)
    return lim


def orb_rot_bin(a1: int, a2: int) -> int:
    """30-bin rotation histogram bin matching orb_rot_bin() in orb_match_pkg.sv / orb_match.h."""
    rot16 = (a1 - a2) & 0xFFFF
    return ((rot16 * 12) + 32768) >> 16


def _sext20(v: int) -> int:
    v &= 0xFFFFF
    return (v ^ 0x80000) - 0x80000


def pack_train_meta(x_q: int, y_q: int, ang16: int, lvl: int, valid: int = 1) -> int:
    return (
        (x_q & 0xFFFFF)
        | ((y_q & 0xFFFFF) << 20)
        | ((ang16 & 0xFFFF) << 40)
        | ((lvl & 0x7) << 56)
        | ((1 if valid else 0) << 63)
    )


def pack_query_meta0(x_q: int, y_q: int, r_q: int) -> int:
    return (x_q & 0xFFFFF) | ((y_q & 0xFFFFF) << 20) | ((r_q & 0xFFFFF) << 40)


def pack_query_meta1(
    ang16: int, lo: int, hi: int, min_lvl: int, max_lvl: int, use_win: int = 1, valid: int = 1
) -> int:
    return (
        (ang16 & 0xFFFF)
        | ((lo & 0xFFFF) << 16)
        | ((hi & 0xFFFF) << 32)
        | ((min_lvl & 0x7) << 48)
        | ((max_lvl & 0x7) << 51)
        | ((1 if use_win else 0) << 62)
        | ((1 if valid else 0) << 63)
    )


def extract_frame_records(img_u8: np.ndarray, fast_thr: int, pattern) -> Tuple[List[Dict], List[int]]:
    """Run hardware-faithful ORB frontend on img_u8, returning canonical L0..L3 records."""
    pyr_rounding = "round" if CFG.PYR_ROUND else "floor"
    pyr = build_pyramid(img_u8, levels=CFG.PYR_LEVELS, rounding=pyr_rounding)
    ori_mod = OrientationModule(n_sectors=CFG.N_SECT, rounding="nearest", tan_frac_bits=CFG.ORIENT_TAN_FRAC)

    records: List[Dict] = []
    lvl_counts: List[int] = []
    for lvl, entry in enumerate(pyr):
        im_lvl = entry["img"]
        g = gaussian7(im_lvl)
        s = fast_score(im_lvl, fast_thr)
        kps_raw = nms3x3(s)
        Gh, Gw = g.shape
        score_map = {}
        kps_g = []
        for x, y, sc in kps_raw:
            gx, gy = x - 3, y - 3
            if ORI_HALF <= gx <= Gw - 1 - ORI_HALF and ORI_HALF <= gy <= Gh - 1 - ORI_HALF:
                kps_g.append((gx, gy))
                score_map[(gx, gy)] = sc

        ori_results = ori_mod.process_image(g, keypoints=kps_g)
        g6 = (g >> 2).tolist()
        cnt = 0
        for r in ori_results:
            lx = r.x + 3
            ly = r.y + 3
            sc = score_map[(r.x, r.y)]
            c_val, s_val = decode_trig(r.quadrant, r.sector)
            win37 = [
                g6[row][r.x - ORI_HALF : r.x + ORI_HALF + 1]
                for row in range(r.y - ORI_HALF, r.y + ORI_HALF + 1)
            ]
            desc = rbrief_desc(win37, pattern, c_val, s_val)
            ang16 = angle_u16_from_quad_sec(r.quadrant, r.sector)
            w4 = (
                (lx & 0xFFF)
                | ((ly & 0xFFF) << 12)
                | ((lvl & 0x3) << 24)
                | (0 << 26)
                | (1 << 27)
                | ((sc & 0xFFF) << 28)
                | (0 << 40)
                | ((ang16 & 0xFFFF) << 44)
            )
            words = [
                (desc >> 0) & 0xFFFFFFFFFFFFFFFF,
                (desc >> 64) & 0xFFFFFFFFFFFFFFFF,
                (desc >> 128) & 0xFFFFFFFFFFFFFFFF,
                (desc >> 192) & 0xFFFFFFFFFFFFFFFF,
                w4,
            ]
            records.append({
                "x": int(lx),
                "y": int(ly),
                "level": int(lvl),
                "score": int(sc),
                "quad": int(r.quadrant),
                "sector": int(r.sector),
                "angle16": int(ang16),
                "angle_deg": round(angle_deg_from_u16(ang16), 2),
                "desc_hex": f"{desc:064x}",
                "desc_bytes": np.frombuffer(int(desc).to_bytes(32, "little"), dtype=np.uint8),
                "words": words,
            })
            cnt += 1
        lvl_counts.append(cnt)
    return records, lvl_counts


def orb_match_ref_py(
    t_recs: List[Dict],
    t_meta: List[int],
    q_recs: List[Dict],
    q_m0: List[int],
    q_m1: List[int],
    th_dist: int,
    ratio_lim: List[int],
    unique: int,
    check_orient: int,
) -> Tuple[List[int], List[int], List[int]]:
    """Bit-exact Python mirror of orb_match_ref.c and orb_match_core.sv."""
    n_train = len(t_recs)
    n_query = len(q_recs)
    dist_none = int(CFG.MATCH_DIST_NONE)
    histo_bins = int(CFG.ORIENT_HIST_BINS)

    if n_train > 0 and n_query > 0:
        q_arr = np.vstack([r["desc_bytes"] for r in q_recs])
        t_arr = np.vstack([r["desc_bytes"] for r in t_recs])
        dists_mat = _POPCOUNT_LUT[q_arr[:, None, :] ^ t_arr[None, :, :]].sum(axis=2, dtype=np.int32)
    else:
        dists_mat = np.zeros((n_query, n_train), dtype=np.int32)

    t_unpacked = [
        (
            _sext20(m),
            _sext20(m >> 20),
            (m >> 40) & 0xFFFF,
            (m >> 56) & 0x7,
            (m >> 63) & 0x1,
        )
        for m in t_meta
    ]

    matched_dist = [dist_none] * n_train
    matches21 = [-1] * n_train
    qbin = [0] * n_query
    histo = [0] * histo_bins
    match_out = [-1] * n_query
    dist_out = [dist_none] * n_query
    nmatches = 0

    for i in range(n_query):
        m0 = q_m0[i]
        m1 = q_m1[i]
        qx = _sext20(m0)
        qy = _sext20(m0 >> 20)
        r_val = (m0 >> 40) & 0xFFFFF
        q_ang = m1 & 0xFFFF
        lo = (m1 >> 16) & 0xFFFF
        hi = min(n_train, (m1 >> 32) & 0xFFFF)
        min_lvl = (m1 >> 48) & 0x7
        max_lvl = (m1 >> 51) & 0x7
        use_win = (m1 >> 62) & 0x1
        qvalid = (m1 >> 63) & 0x1

        if not qvalid or lo >= hi:
            continue

        best = dist_none
        best2 = dist_none
        best_idx = -1

        for j in range(lo, hi):
            tx, ty, _, tlvl, tvalid = t_unpacked[j]
            if not tvalid:
                continue
            if tlvl < min_lvl or tlvl > max_lvl:
                continue
            if use_win:
                dx = tx - qx
                dy = ty - qy
                if not (-r_val < dx < r_val and -r_val < dy < r_val):
                    continue

            d = int(dists_mat[i, j])
            if unique and matched_dist[j] <= d:
                continue
            if d < best:
                best2 = best
                best = d
                best_idx = j
            elif d < best2:
                best2 = d

        dist_out[i] = best
        if best > th_dist:
            continue
        if best2 != dist_none and not (best < ratio_lim[best2]):
            continue

        if unique:
            if matches21[best_idx] >= 0:
                match_out[matches21[best_idx]] = -1
                nmatches -= 1
            matches21[best_idx] = i
            matched_dist[best_idx] = best

        match_out[i] = best_idx
        nmatches += 1
        if check_orient:
            b = orb_rot_bin(q_ang, t_unpacked[best_idx][2])
            qbin[i] = b
            histo[b] += 1

    if check_orient:
        max1 = max2 = max3 = 0
        ind1 = ind2 = ind3 = -1
        for b in range(histo_bins):
            s = histo[b]
            if s > max1:
                max3, max2, max1 = max2, max1, s
                ind3, ind2, ind1 = ind2, ind1, b
            elif s > max2:
                max3, max2 = max2, s
                ind3, ind2 = ind2, b
            elif s > max3:
                max3 = s
                ind3 = b
        if 10 * max2 < max1:
            ind2, ind3 = -1, -1
        elif 10 * max3 < max1:
            ind3 = -1
        for i in range(n_query):
            if match_out[i] < 0:
                continue
            if qbin[i] in (ind1, ind2, ind3):
                continue
            match_out[i] = -1
            nmatches -= 1

    return match_out, dist_out, histo


def run_gen(args) -> None:
    os.makedirs(args.outdir, exist_ok=True)
    pat_path = os.path.join(args.outdir, CFG.PATTERN_FILE)
    if os.path.dirname(pat_path):
        os.makedirs(os.path.dirname(pat_path), exist_ok=True)

    im = Image.open(args.input).convert("L")
    w0, h0 = int(args.width), int(args.height)
    im0 = im.resize((w0, h0), Image.Resampling.BILINEAR)
    img0 = np.asarray(im0, dtype=np.uint8)
    img1 = np.asarray(
        im0.rotate(-6.0, resample=Image.Resampling.BILINEAR, translate=(8, -3)),
        dtype=np.uint8,
    )

    write_hex(os.path.join(args.outdir, "pl_f0_pixels.hex"), img0, 2)
    write_hex(os.path.join(args.outdir, "pl_f1_pixels.hex"), img1, 2)

    pattern = make_pattern(seed=CFG.PATTERN_SEED)
    dump_pattern_rom(pattern, pat_path)

    f0_recs, f0_lcnt = extract_frame_records(img0, int(args.fast_thr), pattern)
    f1_recs, f1_lcnt = extract_frame_records(img1, int(args.fast_thr), pattern)

    with open(os.path.join(args.outdir, "pl_f0_exp_rec.hex"), "w") as fp:
        for r in f0_recs:
            for w in r["words"]:
                fp.write(f"{w:016x}\n")

    with open(os.path.join(args.outdir, "pl_f1_exp_rec.hex"), "w") as fp:
        for r in f1_recs:
            for w in r["words"]:
                fp.write(f"{w:016x}\n")

    ratio_lim = orb_ratio_table(float(CFG.MATCH_INIT_RATIO))
    with open(os.path.join(args.outdir, "pl_ratio_lim.hex"), "w") as fp:
        for v in ratio_lim:
            fp.write(f"{v:04x}\n")

    # Pack Frame 1 as train and Frame 0 as query in Q11.8 coordinates
    r_q = int(CFG.MATCH_WIN_R) * 256
    t_meta = [
        pack_train_meta(
            r["x"] * SCALE_Q8[r["level"]],
            r["y"] * SCALE_Q8[r["level"]],
            r["angle16"],
            r["level"],
            1,
        )
        for r in f1_recs
    ]
    n1 = len(f1_recs)
    q_m0 = [
        pack_query_meta0(r["x"] * SCALE_Q8[r["level"]], r["y"] * SCALE_Q8[r["level"]], r_q)
        for r in f0_recs
    ]
    q_m1 = [
        pack_query_meta1(r["angle16"], 0, n1, r["level"], r["level"], 1, 1)
        for r in f0_recs
    ]

    match_out, dist_out, histo = orb_match_ref_py(
        f1_recs,
        t_meta,
        f0_recs,
        q_m0,
        q_m1,
        int(CFG.MATCH_TH_DIST),
        ratio_lim,
        int(CFG.MATCH_ONE_TO_ONE),
        int(CFG.MATCH_CHECK_ORIENT),
    )

    nm_exp = sum(1 for m in match_out if m >= 0)
    with open(os.path.join(args.outdir, "pl_match_exp.hex"), "w") as fp:
        for m, d in zip(match_out, dist_out):
            word = ((d & 0xFFFF) << 16) | (m & 0xFFFF)
            fp.write(f"{word:08x}\n")

    counts = [len(f0_recs)] + f0_lcnt + [len(f1_recs)] + f1_lcnt + [nm_exp]
    with open(os.path.join(args.outdir, "pl_counts.hex"), "w") as fp:
        for c in counts:
            fp.write(f"{c:08x}\n")

    def _strip_meta(recs: List[Dict]) -> List[Dict]:
        return [{k: v for k, v in r.items() if k != "desc_bytes"} for r in recs]

    meta = {
        "input": args.input,
        "width": w0,
        "height": h0,
        "fast_thr": int(args.fast_thr),
        "match_th_dist": int(CFG.MATCH_TH_DIST),
        "match_init_ratio": float(CFG.MATCH_INIT_RATIO),
        "match_win_r": int(CFG.MATCH_WIN_R),
        "f0_counts": f0_lcnt,
        "f1_counts": f1_lcnt,
        "f0_records": _strip_meta(f0_recs),
        "f1_records": _strip_meta(f1_recs),
        "match_out": [int(m) for m in match_out],
        "dist_out": [int(d) for d in dist_out],
        "nm_exp": int(nm_exp),
        "histo": [int(h) for h in histo],
    }
    with open(os.path.join(args.outdir, "pl_golden_meta.json"), "w") as fj:
        json.dump(meta, fj, indent=2)

    print(
        f"vslam_pl_golden ({w0}x{h0}): F0={len(f0_recs)} {f0_lcnt}, "
        f"F1={len(f1_recs)} {f1_lcnt}, matches={nm_exp}"
    )


def _load_font(size: int = 12, mono: bool = False):
    candidates = (
        ["consola.ttf", "cour.ttf", "DejaVuSansMono.ttf"]
        if mono else
        ["segoeui.ttf", "arial.ttf", "DejaVuSans.ttf"]
    )
    for name in candidates:
        for base in ("", "C:/Windows/Fonts"):
            p = os.path.join(base, name) if base else name
            try:
                return ImageFont.truetype(p, size)
            except Exception:
                pass
    return ImageFont.load_default()


def run_plot(args) -> None:
    d = args.dir
    with open(os.path.join(d, "pl_golden_meta.json")) as f:
        meta = json.load(f)

    f0_px = np.array([int(x, 16) for x in open(os.path.join(d, "pl_f0_pixels.hex")) if x.strip()], dtype=np.uint8)
    f1_px = np.array([int(x, 16) for x in open(os.path.join(d, "pl_f1_pixels.hex")) if x.strip()], dtype=np.uint8)
    W, H = int(meta["width"]), int(meta["height"])
    img0 = f0_px.reshape(H, W)
    img1 = f1_px.reshape(H, W)

    hw_f0 = [int(x, 16) for x in open(os.path.join(d, "hw_pl_f0_rec.hex")) if x.strip()]
    hw_f1 = [int(x, 16) for x in open(os.path.join(d, "hw_pl_f1_rec.hex")) if x.strip()]
    hw_m = [int(x, 16) for x in open(os.path.join(d, "hw_pl_matches.hex")) if x.strip()]

    exp_f0 = [w for r in meta["f0_records"] for w in r["words"]]
    exp_f1 = [w for r in meta["f1_records"] for w in r["words"]]
    exp_m = [((di & 0xFFFF) << 16) | (mi & 0xFFFF) for mi, di in zip(meta["match_out"], meta["dist_out"])]

    assert hw_f0 == exp_f0, f"Frame 0 RTL record mismatch ({len(hw_f0)} vs {len(exp_f0)})"
    assert hw_f1 == exp_f1, f"Frame 1 RTL record mismatch ({len(hw_f1)} vs {len(exp_f1)})"
    assert hw_m == exp_m, f"Matcher RTL output mismatch ({len(hw_m)} vs {len(exp_m)})"

    matched_pairs = []
    for qi, word in enumerate(hw_m):
        ti = word & 0xFFFF
        dist = (word >> 16) & 0xFFFF
        if ti != 0xFFFF:
            matched_pairs.append((qi, ti, dist))

    # Render clean dark engineering dashboard
    BG = (15, 20, 28)
    PANEL = (24, 31, 43)
    BORDER = (52, 66, 86)
    TEXT = (232, 238, 246)
    MUTED = (148, 163, 184)
    GREEN = (52, 211, 153)
    CYAN = (56, 189, 248)
    AMBER = (250, 204, 21)

    W_C, H_C = 1280, 820
    canvas = Image.new("RGB", (W_C, H_C), BG)
    draw = ImageDraw.Draw(canvas)
    f_title = _load_font(20)
    f_hdr = _load_font(15)
    f_sub = _load_font(13)
    f_mono = _load_font(12, mono=True)

    draw.rectangle([16, 14, W_C - 16, 72], fill=PANEL, outline=BORDER)
    draw.text((28, 20), "VslamCihuyy · Unified PL Frontend (orb_extractor_ip + orb_match_top RTL Simulation)", fill=TEXT, font=f_title)
    draw.text(
        (28, 48),
        f"{W}x{H}  |  F0 RTL={len(meta['f0_records'])} kps  |  F1 RTL={len(meta['f1_records'])} kps  |  "
        f"RTL Matches={len(matched_pairs)} (th={meta['match_th_dist']}, ratio={meta['match_init_ratio']})  |  100% BIT-EXACT PASS",
        fill=GREEN,
        font=f_sub,
    )

    # Top panel: Frame 0 vs Frame 1 RTL correspondences
    draw.rectangle([16, 86, W_C - 16, 464], fill=PANEL, outline=BORDER)
    draw.text((28, 94), "1. RTL Extractor -> Buffer A -> RTL Matcher (vslam_pl_top Frame 0 vs Rotated Frame 1)", fill=TEXT, font=f_hdr)

    sc = 3.0
    im0_rgb = Image.fromarray(img0, mode="L").convert("RGB").resize((int(W * sc), int(H * sc)), Image.Resampling.NEAREST)
    im1_rgb = Image.fromarray(img1, mode="L").convert("RGB").resize((int(W * sc), int(H * sc)), Image.Resampling.NEAREST)
    x0, y0 = 36, 124
    x1 = x0 + im0_rgb.width + 80
    canvas.paste(im0_rgb, (x0, y0))
    canvas.paste(im1_rgb, (x1, y0))
    draw.rectangle([x0 - 1, y0 - 1, x0 + im0_rgb.width, y0 + im0_rgb.height], outline=GREEN, width=2)
    draw.rectangle([x1 - 1, y0 - 1, x1 + im1_rgb.width, y0 + im1_rgb.height], outline=CYAN, width=2)

    for r in meta["f0_records"]:
        s = SCALE_Q8[r["level"]] / 256.0
        px, py = x0 + r["x"] * s * sc, y0 + r["y"] * s * sc
        draw.ellipse([px - 2, py - 2, px + 2, py + 2], outline=MUTED)
    for r in meta["f1_records"]:
        s = SCALE_Q8[r["level"]] / 256.0
        px, py = x1 + r["x"] * s * sc, y0 + r["y"] * s * sc
        draw.ellipse([px - 2, py - 2, px + 2, py + 2], outline=MUTED)

    for qi, ti, dist in matched_pairs[:75]:
        r0 = meta["f0_records"][qi]
        r1 = meta["f1_records"][ti]
        s0, s1 = SCALE_Q8[r0["level"]] / 256.0, SCALE_Q8[r1["level"]] / 256.0
        p0x, p0y = x0 + r0["x"] * s0 * sc, y0 + r0["y"] * s0 * sc
        p1x, p1y = x1 + r1["x"] * s1 * sc, y0 + r1["y"] * s1 * sc
        col = GREEN if dist <= 20 else AMBER
        draw.line([p0x, p0y, p1x, p1y], fill=col, width=1)
        draw.ellipse([p0x - 3, p0y - 3, p0x + 3, p0y + 3], fill=col)
        draw.ellipse([p1x - 3, p1y - 3, p1x + 3, p1y + 3], fill=col)

    sx = x1 + im1_rgb.width + 22
    draw.text((sx, y0 + 8), "PL RTL Pipeline Stats:", fill=TEXT, font=f_sub)
    draw.text((sx, y0 + 34), f"F0 recs: {meta['f0_counts']}", fill=GREEN, font=f_mono)
    draw.text((sx, y0 + 56), f"F1 recs: {meta['f1_counts']}", fill=CYAN, font=f_mono)
    draw.text((sx, y0 + 78), f"Matched: {len(matched_pairs)}", fill=AMBER, font=f_mono)
    if matched_pairs:
        ang_deltas = [
            ((meta["f0_records"][q]["angle_deg"] - meta["f1_records"][t]["angle_deg"] + 180.0) % 360.0) - 180.0
            for q, t, _ in matched_pairs
        ]
        med_rot = float(np.median(ang_deltas))
        med_dist = float(np.median([d for _, _, d in matched_pairs]))
        draw.text((sx, y0 + 102), f"Med rot delta: {med_rot:.2f} deg", fill=TEXT, font=f_mono)
        draw.text((sx, y0 + 124), f"Med Hamming:   {med_dist:.1f} bits", fill=TEXT, font=f_mono)

    # Bottom-Left: 30-bin rotation histogram (orb_rot_bin)
    draw.rectangle([16, 478, 628, H_C - 16], fill=PANEL, outline=BORDER)
    draw.text((28, 488), "2. Hardware Rotation Histogram (orb_rot_bin, 30 deg/bin)", fill=TEXT, font=f_hdr)
    histo = meta["histo"]
    max_h = max(1, max(histo))
    bx0, by0, bw, bh = 44, 758, 550, 220
    draw.line([bx0, by0, bx0 + bw, by0], fill=MUTED, width=1)
    draw.line([bx0, by0 - bh, bx0, by0], fill=MUTED, width=1)
    top_bin = int(np.argmax(histo))
    bar_w = bw // 14 - 4
    for b in range(14):
        h_px = int((histo[b] / max_h) * (bh - 14))
        rx = bx0 + 6 + b * (bw // 14)
        col = GREEN if b == top_bin else CYAN
        if h_px > 0:
            draw.rectangle([rx, by0 - h_px, rx + bar_w, by0], fill=col)
        draw.text((rx + 4, by0 + 6), f"{b}", fill=MUTED, font=f_mono)
    draw.text((bx0, by0 + 24), f"Bins 0..12 (orb_match_pkg::rot_bin) | peak bin={top_bin} (n={histo[top_bin]})", fill=TEXT, font=f_mono)

    # Bottom-Right: Hamming distance distribution of RTL matches
    draw.rectangle([642, 478, W_C - 16, H_C - 16], fill=PANEL, outline=BORDER)
    draw.text((654, 488), "3. RTL Matched Hamming Distance Distribution (0..50)", fill=TEXT, font=f_hdr)
    dx0, dy0, dw, dh = 670, 758, 560, 220
    draw.line([dx0, dy0, dx0 + dw, dy0], fill=MUTED, width=1)
    draw.line([dx0, dy0 - dh, dx0, dy0], fill=MUTED, width=1)
    th_lim = max(10, int(meta["match_th_dist"]))
    nb = 10
    step = max(1, (th_lim + nb - 1) // nb)
    dbins = [0] * nb
    for _, _, dist in matched_pairs:
        dbins[min(nb - 1, dist // step)] += 1
    max_d = max(1, max(dbins))
    db_w = dw // nb - 6
    for bi in range(nb):
        h_px = int((dbins[bi] / max_d) * (dh - 14))
        rx = dx0 + 6 + bi * (dw // nb)
        if h_px > 0:
            draw.rectangle([rx, dy0 - h_px, rx + db_w, dy0], fill=AMBER)
        draw.text((rx + 2, dy0 + 6), f"{bi*step}", fill=MUTED, font=f_mono)
    draw.text((dx0, dy0 + 24), f"Min={min((d for _,_,d in matched_pairs), default=0)}  Max={max((d for _,_,d in matched_pairs), default=0)}  TH_DIST={th_lim}", fill=TEXT, font=f_mono)

    out_png = os.path.join(d, "vslam_pl_frontend_visual.png")
    canvas.save(out_png)
    print(f"Saved PL frontend visual: {out_png}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)

    ap_gen = sub.add_parser("gen")
    ap_gen.add_argument("--input", required=True)
    ap_gen.add_argument("--outdir", default=".")
    ap_gen.add_argument("--width", type=int, default=CFG.PL_SIM_IMG_W)
    ap_gen.add_argument("--height", type=int, default=CFG.PL_SIM_IMG_H)
    ap_gen.add_argument("--fast-thr", type=int, default=CFG.FAST_THR)

    ap_plot = sub.add_parser("plot")
    ap_plot.add_argument("--dir", default=".")

    args = ap.parse_args()
    if args.cmd == "gen":
        run_gen(args)
    else:
        run_plot(args)


if __name__ == "__main__":
    main()
