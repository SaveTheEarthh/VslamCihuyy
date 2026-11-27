#!/usr/bin/env python3
"""Runtime parser for common/rtl/vslam_cfg_pkg.sv as the single parameter source."""

import argparse
import os
import re
from types import SimpleNamespace

DEFAULT_CFG_PATH = os.path.normpath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "../rtl/vslam_cfg_pkg.sv")
)

_LOCALPARAM_RE = re.compile(
    r"^\s*localparam\s+(?:(?:int|real|string|logic\s*\[[^\]]+\])\s+)?([A-Za-z_]\w*)\s*=\s*(.+?)\s*;\s*$"
)
_BASED_HEX_RE = re.compile(r"^\d+'h([0-9a-fA-F_]+)$")
_BASED_DEC_RE = re.compile(r"^\d+'d([0-9_]+)$")
_BASED_BIN_RE = re.compile(r"^\d+'b([01_]+)$")
_INT_RE = re.compile(r"^[+-]?[0-9][0-9_]*$")
_FLOAT_RE = re.compile(r"^[+-]?(?:\d[0-9_]*(?:\.[0-9_]*)?|\.[0-9_]+)(?:[eE][+-]?\d+)?$")


def _strip_line_comment(line: str) -> str:
    """Remove trailing // comments while preserving // inside double-quoted strings."""
    in_str = False
    escaped = False
    i = 0
    n = len(line)
    while i < n:
        ch = line[i]
        if escaped:
            escaped = False
        elif ch == "\\" and in_str:
            escaped = True
        elif ch == '"':
            in_str = not in_str
        elif not in_str and ch == "/" and i + 1 < n and line[i + 1] == "/":
            return line[:i]
        i += 1
    return line


def _parse_sv_literal(raw: str):
    """Parse a SystemVerilog string, sized integer, integer, or real literal."""
    s = raw.strip()
    if len(s) >= 2 and s[0] == '"' and s[-1] == '"':
        return s[1:-1]

    m = _BASED_HEX_RE.match(s)
    if m:
        return int(m.group(1).replace("_", ""), 16)

    m = _BASED_DEC_RE.match(s)
    if m:
        return int(m.group(1).replace("_", ""), 10)

    m = _BASED_BIN_RE.match(s)
    if m:
        return int(m.group(1).replace("_", ""), 2)

    if _INT_RE.match(s):
        return int(s.replace("_", ""), 10)

    if _FLOAT_RE.match(s) and ("." in s or "e" in s or "E" in s):
        return float(s.replace("_", ""))

    raise ValueError(f"Unrecognized SystemVerilog localparam literal: {raw!r}")


class VslamConfig(SimpleNamespace):
    """Configuration namespace supporting attribute, dict-key, and dict export access."""

    def __getitem__(self, key: str):
        return getattr(self, key)

    def as_dict(self) -> dict:
        """Return a shallow dictionary copy of all loaded parameters."""
        return dict(vars(self))


def load_cfg(path: str = DEFAULT_CFG_PATH) -> VslamConfig:
    """Load all localparam definitions from a SystemVerilog configuration package."""
    parsed = {}
    with open(path, "r", encoding="utf-8") as f:
        for lineno, raw_line in enumerate(f, start=1):
            clean = _strip_line_comment(raw_line).strip()
            if not clean:
                continue
            if clean.startswith("localparam"):
                m = _LOCALPARAM_RE.match(clean)
                if not m:
                    raise ValueError(f"{path}:{lineno}: malformed localparam line: {raw_line.rstrip()}")
                name, val_str = m.group(1), m.group(2)
                parsed[name] = _parse_sv_literal(val_str)

    if not parsed:
        raise ValueError(f"{path}: no localparam entries found")
    return VslamConfig(**parsed)


CFG = load_cfg()


def verify_frontend_sync(cfg: VslamConfig = CFG, repo_root: str | None = None) -> list[str]:
    """Verify static C/SVH constants stay synchronized with vslam_cfg_pkg.sv."""
    root = repo_root or os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "../.."))
    errors: list[str] = []

    orb_match_h = os.path.join(root, "hw/matcher/hls/orb_match.h")
    c_defs: dict[str, int] = {}
    def_re = re.compile(r"^\s*#define\s+(ORB_\w+)\s+\(?(-?\d+)\)?\b")
    with open(orb_match_h, "r", encoding="utf-8") as f:
        for line in f:
            m = def_re.match(line)
            if m:
                c_defs[m.group(1)] = int(m.group(2))

    c_checks = {
        "ORB_LANES": int(cfg.MATCH_LANES),
        "ORB_MAX_TRAIN": int(cfg.MATCH_MAX_TRAIN),
        "ORB_MAX_QUERY": int(cfg.MATCH_MAX_QUERY),
        "ORB_TH_LOW": int(cfg.MATCH_TH_DIST),
        "ORB_HISTO_LENGTH": int(cfg.ORIENT_HIST_BINS),
        "ORB_DIST_NONE": int(cfg.MATCH_DIST_NONE),
        "ORB_RATIO_LIM_LEN": int(cfg.MATCH_LIM_LEN),
    }
    for macro, expected in c_checks.items():
        if macro not in c_defs:
            errors.append(f"{orb_match_h}: missing #define {macro}")
        elif c_defs[macro] != expected:
            errors.append(f"{orb_match_h}: {macro}={c_defs[macro]} != vslam_cfg_pkg ({expected})")

    tan_svh = os.path.join(root, "hw/orientation/rtl/orient_tan_table.svh")
    svh_vals: dict[str, int] = {}
    svh_re = re.compile(r"^\s*localparam\s+int\s+(TBL_NSECT|FRAC_BITS)\s*=\s*(\d+)\s*;")
    with open(tan_svh, "r", encoding="utf-8") as f:
        for line in f:
            m = svh_re.match(line)
            if m:
                svh_vals[m.group(1)] = int(m.group(2))

    svh_checks = {
        "TBL_NSECT": int(cfg.N_SECT),
        "FRAC_BITS": int(cfg.ORIENT_TAN_FRAC),
    }
    for param, expected in svh_checks.items():
        if param not in svh_vals:
            errors.append(f"{tan_svh}: missing localparam int {param}")
        elif svh_vals[param] != expected:
            errors.append(f"{tan_svh}: {param}={svh_vals[param]} != vslam_cfg_pkg ({expected})")

    rb_svh = os.path.join(root, "hw/rbrief/rtl/rbrief_lut.svh")
    if os.path.exists(rb_svh):
        rb_vals: dict[str, int] = {}
        rb_re = re.compile(r"^\s*localparam\s+int\s+(RBRIEF_PATTERN_OPENCV|RBRIEF_CMP_LT_GEN)\s*=\s*(\d+)\s*;")
        with open(rb_svh, "r", encoding="utf-8") as f:
            for line in f:
                m = rb_re.match(line)
                if m:
                    rb_vals[m.group(1)] = int(m.group(2))
        for param, expected in {
            "RBRIEF_PATTERN_OPENCV": int(cfg.PATTERN_USE_OPENCV),
            "RBRIEF_CMP_LT_GEN": int(cfg.BRIEF_CMP_LT),
        }.items():
            if param not in rb_vals:
                errors.append(f"{rb_svh}: missing localparam int {param}")
            elif rb_vals[param] != expected:
                errors.append(f"{rb_svh}: {param}={rb_vals[param]} != vslam_cfg_pkg ({expected})")
    else:
        errors.append(f"{rb_svh}: missing generated LUT header (run hw/rbrief/model/rbrief_python.py)")

    return errors


def _main() -> None:
    ap = argparse.ArgumentParser(description="VslamCihuyy single-source config tool.")
    ap.add_argument("--check", action="store_true", help="Verify static C/SVH constants match vslam_cfg_pkg.sv")
    args = ap.parse_args()
    if args.check:
        errs = verify_frontend_sync()
        if errs:
            for e in errs:
                print(f"SYNC ERROR: {e}")
            raise SystemExit(1)
        print("VSLAM_CFG_SYNC: PASS")
    else:
        for k, v in sorted(CFG.as_dict().items()):
            print(f"{k} = {v!r}")


if __name__ == "__main__":
    _main()
