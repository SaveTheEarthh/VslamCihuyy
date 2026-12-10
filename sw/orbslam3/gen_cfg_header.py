#!/usr/bin/env python3
"""Generate sw/orbslam3/vslam_cfg_gen.hpp directly from common/rtl/vslam_cfg_pkg.sv.

Keeps the C++ PS driver and ORB-SLAM3 hooks automatically in sync whenever the PL
team updates parameters in `common/rtl/vslam_cfg_pkg.sv` (zero manual duplication).

Usage:
    python3 sw/orbslam3/gen_cfg_header.py
    python3 sw/orbslam3/gen_cfg_header.py --check
"""

from __future__ import annotations

import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "../.."))
sys.path.insert(0, os.path.join(ROOT, "common/model"))

from vslam_cfg import DEFAULT_CFG_PATH, load_cfg  # noqa: E402

OUT_HEADER = os.path.join(HERE, "vslam_cfg_gen.hpp")


def render_header() -> str:
    cfg = load_cfg(DEFAULT_CFG_PATH)
    coord_bits = 1 + int(cfg.BUF_B_COORD_INT_BITS) + int(cfg.BUF_B_COORD_FRAC_BITS)
    if coord_bits > 20:
        raise RuntimeError(
            f"vslam_cfg_pkg.sv Q{cfg.BUF_B_COORD_INT_BITS}.{cfg.BUF_B_COORD_FRAC_BITS} "
            f"requires {coord_bits} bits (> 20-bit orb_match_top field)!"
        )

    lines = [
        "// AUTO-GENERATED from common/rtl/vslam_cfg_pkg.sv by sw/orbslam3/gen_cfg_header.py",
        "// DO NOT EDIT BY HAND — re-run `python3 sw/orbslam3/gen_cfg_header.py` after PL pulls.",
        "#pragma once",
        "",
        "#include <cstdint>",
        "",
        "namespace vslam_cfg {",
        "",
        "// ---- Production Image & Pyramid Frontend --------------------------------",
        f"inline constexpr int      IMG_W                 = {int(cfg.IMG_W)};",
        f"inline constexpr int      IMG_H                 = {int(cfg.IMG_H)};",
        f"inline constexpr int      PYR_LEVELS            = {int(cfg.PYR_LEVELS)};",
        f"inline constexpr int      PYR_ROUND             = {int(cfg.PYR_ROUND)};",
        f"inline constexpr double   PYR_SCALE_FACTOR      = {float(cfg.PYR_SCALE_FACTOR):.6f};",
        f"inline constexpr uint8_t  FAST_THR              = {int(cfg.FAST_THR)};",
        f"inline constexpr int      AXIS_PIX_W            = {int(cfg.AXIS_PIX_W)};",
        f"inline constexpr int      IN_FIFO_DEPTH         = {int(cfg.IN_FIFO_DEPTH)};",
        "",
        "// ---- Orientation & rBRIEF ----------------------------------------------",
        f"inline constexpr int      N_SECT                = {int(cfg.N_SECT)};",
        f"inline constexpr int      BRIEF_BITS            = {int(cfg.BRIEF_BITS)};",
        f"inline constexpr int      PATTERN_USE_OPENCV    = {int(cfg.PATTERN_USE_OPENCV)};",
        f"inline constexpr int      BRIEF_CMP_LT          = {int(cfg.BRIEF_CMP_LT)};",
        "",
        "// ---- PL->PS Buffer-A Wire Protocol (orb_record_writer.sv) ---------------",
        f"inline constexpr int      REC_AW                = {int(cfg.REC_AW)};",
        f"inline constexpr uint32_t MAX_RECORDS           = 1u << REC_AW;",
        f"inline constexpr uint32_t MAGIC_ORBK            = 0x{int(cfg.MAGIC_ORBK):08X}u;",
        f"inline constexpr uint16_t FMT_VER               = 0x{int(cfg.FMT_VER):04X}u;",
        f"inline constexpr uint32_t HEADER_BYTES          = {int(cfg.HEADER_BYTES)}u;",
        f"inline constexpr uint32_t RECORD_BYTES          = {int(cfg.RECORD_BYTES)}u;",
        "inline constexpr uint32_t MAX_BUF_A_BYTES       = HEADER_BYTES + MAX_RECORDS * RECORD_BYTES;",
        "",
        "// ---- PS->PL Buffer-B & Matcher (orb_match_top.sv) -----------------------",
        f"inline constexpr int      BUF_B_GRID_W          = {int(cfg.BUF_B_GRID_W)};",
        f"inline constexpr int      BUF_B_GRID_H          = {int(cfg.BUF_B_GRID_H)};",
        f"inline constexpr int      BUF_B_COORD_INT_BITS  = {int(cfg.BUF_B_COORD_INT_BITS)};",
        f"inline constexpr int      BUF_B_COORD_FRAC_BITS = {int(cfg.BUF_B_COORD_FRAC_BITS)};",
        f"inline constexpr int      BACKEND_MAX_FEATURES  = {int(cfg.BACKEND_MAX_FEATURES)};",
        f"inline constexpr int      MATCH_TH_DIST         = {int(cfg.MATCH_TH_DIST)};",
        f"inline constexpr int      MATCH_WIN_R           = {int(cfg.MATCH_WIN_R)};",
        f"inline constexpr int      MATCH_ONE_TO_ONE      = {int(cfg.MATCH_ONE_TO_ONE)};",
        f"inline constexpr int      MATCH_CHECK_ORIENT    = {int(cfg.MATCH_CHECK_ORIENT)};",
        f"inline constexpr float    MATCH_INIT_RATIO      = {float(cfg.MATCH_INIT_RATIO):.6f}f;",
        f"inline constexpr int      MATCH_LANES           = {int(cfg.MATCH_LANES)};",
        f"inline constexpr int      MATCH_MAX_TRAIN       = {int(cfg.MATCH_MAX_TRAIN)};",
        f"inline constexpr int      MATCH_MAX_QUERY       = {int(cfg.MATCH_MAX_QUERY)};",
        f"inline constexpr int      MATCH_DIST_NONE       = {int(cfg.MATCH_DIST_NONE)};",
        f"inline constexpr int      MATCH_LIM_LEN         = {int(cfg.MATCH_LIM_LEN)};",
        f"inline constexpr int      ORIENT_HIST_BINS      = {int(cfg.ORIENT_HIST_BINS)};",
        "",
        "inline constexpr uint32_t MAX_BUF_B_WORDS       = MATCH_LIM_LEN + 5u * MATCH_MAX_TRAIN + 6u * MATCH_MAX_QUERY;",
        "inline constexpr uint32_t MAX_BUF_B_BYTES       = MAX_BUF_B_WORDS * 8u;",
        "inline constexpr uint32_t MAX_MATCH_OUT_BYTES   = MATCH_MAX_QUERY * 4u;",
        "",
        "}  // namespace vslam_cfg",
        "",
    ]
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description="Generate/check C++ header from vslam_cfg_pkg.sv")
    ap.add_argument("--check", action="store_true", help="Exit non-zero if header is out of date")
    args = ap.parse_args()

    rendered = render_header()
    if args.check:
        if not os.path.isfile(OUT_HEADER):
            print(f"VSLAM_CPP_CFG_SYNC: FAIL (missing {OUT_HEADER})", file=sys.stderr)
            return 1
        with open(OUT_HEADER, encoding="utf-8") as f:
            existing = f.read()
        if existing != rendered:
            print("VSLAM_CPP_CFG_SYNC: FAIL (stale — run python3 sw/orbslam3/gen_cfg_header.py)", file=sys.stderr)
            return 1
        print("VSLAM_CPP_CFG_SYNC: PASS")
        return 0

    with open(OUT_HEADER, "w", encoding="utf-8") as f:
        f.write(rendered)
    print(f"Generated {OUT_HEADER} from {DEFAULT_CFG_PATH}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
