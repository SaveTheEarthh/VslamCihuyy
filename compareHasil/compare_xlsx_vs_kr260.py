#!/usr/bin/env python3
"""Compare a Python-simulation .xlsx report line-by-line against a KR260 JSON run.

Prints a compact overall benchmark summary, highlights every paired video frame
that differs significantly or needs special attention (status mismatches,
hardware errors, large feature/match/inlier/reprojection/rotation deltas, or
latency spikes), and summarizes worst-case frames.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from collections import Counter
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import openpyxl


def _repo_root() -> Path:
    return Path(__file__).resolve().parent.parent


def _to_int(val: Any, default: int = 0) -> int:
    if val is None or isinstance(val, bool):
        return int(val) if isinstance(val, bool) else default
    try:
        f = float(val)
        return default if math.isnan(f) else int(round(f))
    except (TypeError, ValueError):
        return default


def _to_float(val: Any, default: float = 0.0) -> float:
    if val is None:
        return default
    try:
        f = float(val)
        return default if math.isnan(f) else f
    except (TypeError, ValueError):
        return default


def _safe_mean(vals: List[float]) -> float:
    return statistics.mean(vals) if vals else float("nan")


def _safe_median(vals: List[float]) -> float:
    return statistics.median(vals) if vals else float("nan")


def _load_xlsx(path: Path) -> Tuple[Dict[str, str], Dict[str, Any], List[Dict[str, Any]]]:
    wb = openpyxl.load_workbook(path, data_only=True)

    video_info: Dict[str, str] = {}
    if "Video_Info" in wb.sheetnames:
        ws = wb["Video_Info"]
        for r in range(2, ws.max_row + 1):
            k = ws.cell(r, 1).value
            v = ws.cell(r, 2).value
            if k is not None:
                video_info[str(k)] = "" if v is None else str(v)

    totals: Dict[str, Any] = {}
    if "Totals" in wb.sheetnames:
        ws = wb["Totals"]
        for r in range(2, ws.max_row + 1):
            k = ws.cell(r, 1).value
            v = ws.cell(r, 2).value
            if k is not None:
                totals[str(k)] = v

    if "Per_Frame_Matches" not in wb.sheetnames:
        raise ValueError(f"Workbook '{path}' is missing required sheet 'Per_Frame_Matches'")

    ws_pf = wb["Per_Frame_Matches"]
    headers = [ws_pf.cell(1, c).value for c in range(1, ws_pf.max_column + 1)]
    rows: List[Dict[str, Any]] = []
    for r in range(2, ws_pf.max_row + 1):
        row = {str(headers[c - 1]): ws_pf.cell(r, c).value for c in range(1, ws_pf.max_column + 1) if headers[c - 1] is not None}
        if row.get("video_frame") is not None:
            rows.append(row)
    return video_info, totals, rows


def _kr_status(frame: Dict[str, Any], idx: int) -> str:
    st = frame.get("status")
    if st:
        return str(st)
    if idx == 0:
        return "init_kf"
    return "accepted" if frame.get("pose_ok") else "lost"


def _kr_rot_step_deg(kr_frames: List[Dict[str, Any]], idx: int) -> float:
    if idx <= 0 or not kr_frames[idx].get("pose_ok"):
        return 0.0
    r0_raw = kr_frames[idx - 1].get("R_wc")
    r1_raw = kr_frames[idx].get("R_wc")
    if r0_raw is None or r1_raw is None:
        return 0.0
    r0 = np.asarray(r0_raw, dtype=np.float64)
    r1 = np.asarray(r1_raw, dtype=np.float64)
    d_r = r0.T @ r1
    cos_theta = float(np.clip((np.trace(d_r) - 1.0) * 0.5, -1.0, 1.0))
    return float(math.degrees(math.acos(cos_theta)))


def _has_hw_err(err_flags: Dict[str, Any]) -> Tuple[bool, str]:
    if not err_flags:
        return False, ""
    parts: List[str] = []
    n_drop = _to_int(err_flags.get("n_dropped"), 0)
    kp_ovf = _to_int(err_flags.get("kp_ovf_mask"), 0)
    arb_ovf = _to_int(err_flags.get("arb_ovf_mask"), 0)
    tlast_err = bool(err_flags.get("tlast_err", False))
    if n_drop > 0:
        parts.append(f"drop={n_drop}")
    if kp_ovf != 0:
        parts.append(f"kp_ovf=0x{kp_ovf:x}")
    if arb_ovf != 0:
        parts.append(f"arb_ovf=0x{arb_ovf:x}")
    if tlast_err:
        parts.append("tlast_err")
    return bool(parts), ",".join(parts)


class _Color:
    def __init__(self, enabled: bool) -> None:
        self.enabled = enabled

    def wrap(self, text: str, code: str) -> str:
        return f"\033[{code}m{text}\033[0m" if self.enabled else text

    def bold(self, text: str) -> str:
        return self.wrap(text, "1")

    def red(self, text: str) -> str:
        return self.wrap(text, "91")

    def yellow(self, text: str) -> str:
        return self.wrap(text, "93")

    def cyan(self, text: str) -> str:
        return self.wrap(text, "96")

    def green(self, text: str) -> str:
        return self.wrap(text, "92")

    def dim(self, text: str) -> str:
        return self.wrap(text, "2")


def _evaluate_pair(
    vf: int,
    xr: Dict[str, Any],
    kr_frames: List[Dict[str, Any]],
    kr_idx: int,
    args: argparse.Namespace,
) -> Dict[str, Any]:
    kr = kr_frames[kr_idx]
    is_init = (kr_idx == 0) or (str(xr.get("status")) == "init_kf")

    xl_raw = _to_int(xr.get("n_raw"))
    kr_raw = _to_int(kr.get("raw_kps"))
    d_raw = kr_raw - xl_raw

    xl_oct = _to_int(xr.get("n_oct"))
    kr_oct = _to_int(kr.get("kept_kps"))
    d_oct = kr_oct - xl_oct

    xl_mat = _to_int(xr.get("n_matches"))
    kr_mat = _to_int(kr.get("n_matches"))
    d_mat = kr_mat - xl_mat

    xl_inl = _to_int(xr.get("inliers"))
    kr_inl = _to_int(kr.get("n_inliers"))
    d_inl = kr_inl - xl_inl

    xl_rep = _to_float(xr.get("median_reproj_px"), float("nan"))
    kr_rep = _to_float(kr.get("med_reproj_px"), float("nan"))
    d_rep = (kr_rep - xl_rep) if (not math.isnan(xl_rep) and not math.isnan(kr_rep)) else float("nan")

    xl_rot = _to_float(xr.get("rot_step_deg"), 0.0)
    kr_rot = _kr_rot_step_deg(kr_frames, kr_idx)
    d_rot = kr_rot - xl_rot

    xl_st = str(xr.get("status") or "unknown")
    kr_st = _kr_status(kr, kr_idx)

    xl_acc = xl_st == "accepted"
    kr_acc = bool(kr.get("pose_ok", False))
    both_acc = xl_acc and kr_acc

    kr_tot_ms = _to_float(kr.get("total_ms"), 0.0)
    hw_bad, hw_detail = _has_hw_err(kr.get("err_flags") or {})

    tags: List[str] = []
    notes: List[str] = []
    severity_rank = 0  # 0=clean, 1=MED, 2=HIGH, 3=CRITICAL

    if hw_bad:
        tags.append("HW_ERR")
        notes.append(f"HW_ERR({hw_detail})")
        severity_rank = max(severity_rank, 3)

    if xl_st != kr_st:
        tags.append("STATUS")
        notes.append(f"STATUS({xl_st}->{kr_st})")
        severity_rank = max(severity_rank, 2)

    if not math.isnan(kr_rep) and kr_rep >= 0.75:
        tags.append("REPROJ_HIGH")
        notes.append(f"REPROJ_HIGH({kr_rep:.3f}px)")
        severity_rank = max(severity_rank, 2)
    elif both_acc and not math.isnan(d_rep) and abs(d_rep) >= args.reproj_thr:
        tags.append("REPROJ")
        notes.append(f"REPROJ({d_rep:+.3f}px)")
        severity_rank = max(severity_rank, 1)

    if both_acc and abs(d_rot) >= args.rot_thr:
        tags.append("ROT")
        notes.append(f"ROT({d_rot:+.2f}deg)")
        severity_rank = max(severity_rank, 2)

    raw_pct_hit = xl_raw >= 50 and abs(d_raw) >= 0.05 * xl_raw
    if abs(d_raw) >= args.raw_thr or raw_pct_hit:
        tags.append("RAW")
        notes.append(f"RAW({d_raw:+d})")
        severity_rank = max(severity_rank, 1)

    if abs(d_oct) >= args.oct_thr:
        tags.append("OCT")
        notes.append(f"OCT({d_oct:+d})")
        severity_rank = max(severity_rank, 1)

    if not is_init and abs(d_mat) >= args.mat_thr:
        tags.append("MAT")
        notes.append(f"MAT({d_mat:+d})")
        severity_rank = max(severity_rank, 1)

    if both_acc and abs(d_inl) >= args.inl_thr:
        tags.append("INL")
        notes.append(f"INL({d_inl:+d})")
        severity_rank = max(severity_rank, 1)

    if kr_tot_ms >= args.lat_thr:
        tags.append("LAT")
        notes.append(f"LAT({kr_tot_ms:.1f}ms)")
        severity_rank = max(severity_rank, 1)

    sev_label = {0: "OK", 1: "MED", 2: "HIGH", 3: "CRIT"}[severity_rank]
    return {
        "vf": vf,
        "s_idx": _to_int(xr.get("sample_idx"), vf),
        "kr_idx": kr_idx,
        "is_init": is_init,
        "xl_raw": xl_raw,
        "kr_raw": kr_raw,
        "d_raw": d_raw,
        "xl_oct": xl_oct,
        "kr_oct": kr_oct,
        "d_oct": d_oct,
        "xl_mat": xl_mat,
        "kr_mat": kr_mat,
        "d_mat": d_mat,
        "xl_inl": xl_inl,
        "kr_inl": kr_inl,
        "d_inl": d_inl,
        "xl_rep": xl_rep,
        "kr_rep": kr_rep,
        "d_rep": d_rep,
        "xl_rot": xl_rot,
        "kr_rot": kr_rot,
        "d_rot": d_rot,
        "xl_st": xl_st,
        "kr_st": kr_st,
        "both_acc": both_acc,
        "kr_tot_ms": kr_tot_ms,
        "hw_bad": hw_bad,
        "tags": tags,
        "notes": notes,
        "severity_rank": severity_rank,
        "sev_label": sev_label,
    }


def _fmt_pair_int(a: int, b: int) -> str:
    return f"{a:>4}/{b:<4}"


def _fmt_pair_float(a: float, b: float, fmt: str = ".2f") -> str:
    sa = "---" if math.isnan(a) else f"{a:{fmt}}"
    sb = "---" if math.isnan(b) else f"{b:{fmt}}"
    return f"{sa:>5}/{sb:<5}"


def _print_summary(
    xlsx_path: Path,
    json_path: Path,
    video_info: Dict[str, str],
    paired: List[Dict[str, Any]],
    unmatched_vfs: List[int],
    kr_total_frames: int,
    c: _Color,
) -> None:
    xl_runtime_s = _to_float(video_info.get("runtime_s"), float("nan"))
    kr_paired_s = sum(p["kr_tot_ms"] for p in paired) / 1000.0
    speedup_str = (
        f"{xl_runtime_s / kr_paired_s:.1f}x faster"
        if (not math.isnan(xl_runtime_s) and kr_paired_s > 0.0)
        else "n/a"
    )

    xl_raws = [float(p["xl_raw"]) for p in paired]
    kr_raws = [float(p["kr_raw"]) for p in paired]
    xl_octs = [float(p["xl_oct"]) for p in paired]
    kr_octs = [float(p["kr_oct"]) for p in paired]

    non_init = [p for p in paired if not p["is_init"]]
    xl_acc = [p for p in paired if p["xl_st"] == "accepted"]
    kr_acc = [p for p in paired if p["kr_st"] == "accepted"]
    both_acc = [p for p in paired if p["both_acc"]]

    xl_reps = [p["xl_rep"] for p in xl_acc if not math.isnan(p["xl_rep"])]
    kr_reps = [p["kr_rep"] for p in kr_acc if not math.isnan(p["kr_rep"])]
    rot_abs = [abs(p["d_rot"]) for p in both_acc]
    hw_errs = sum(1 for p in paired if p["hw_bad"])

    print(c.bold("=== VSLAM LINE-BY-LINE COMPARISON: XLSX (Python) vs KR260 (FPGA) ==="))
    print(f"XLSX : {xlsx_path} (video={video_info.get('video', '?')}, stride={video_info.get('stride', '?')}, rows={len(paired) + len(unmatched_vfs)})")
    print(f"JSON : {json_path} (kr_frames={kr_total_frames})")
    print(
        f"Paired: {len(paired)} exact video frames (vf={paired[0]['vf']}..{paired[-1]['vf']})"
        + (f" | UNMATCHED vf count={len(unmatched_vfs)} ({unmatched_vfs[:5]}...)" if unmatched_vfs else "")
    )
    if not math.isnan(xl_runtime_s):
        print(
            f"Runtime (paired {len(paired)}f): XLSX={xl_runtime_s:.2f}s vs KR260={kr_paired_s:.2f}s "
            f"({1000.0 * kr_paired_s / max(1, len(paired)):.1f} ms/f, {len(paired) / kr_paired_s:.2f} FPS) -> {c.green(speedup_str)}"
        )
    else:
        print(f"Runtime (paired {len(paired)}f): KR260={kr_paired_s:.2f}s ({1000.0 * kr_paired_s / max(1, len(paired)):.1f} ms/f)")
    print(
        f"Features: mean_raw XL={_safe_mean(xl_raws):.1f} vs KR={_safe_mean(kr_raws):.1f} | "
        f"mean_oct XL={_safe_mean(xl_octs):.1f} vs KR={_safe_mean(kr_octs):.1f}"
    )
    print(
        f"Tracking: accepted XL={len(xl_acc)}/{len(non_init)} vs KR={len(kr_acc)}/{len(non_init)} | "
        f"med_inliers XL={_safe_median([float(p['xl_inl']) for p in xl_acc]):.1f} vs "
        f"KR={_safe_median([float(p['kr_inl']) for p in kr_acc]):.1f} | "
        f"med_reproj XL={_safe_median(xl_reps):.3f}px vs KR={_safe_median(kr_reps):.3f}px"
    )
    print(
        f"Rotation: med |d_rot|={_safe_median(rot_abs):.3f} deg (n={len(both_acc)}) | "
        f"HW errors (drop/ovf/tlast)={hw_errs}"
    )
    print()


def _print_table(paired: List[Dict[str, Any]], show_all: bool, c: _Color) -> None:
    rows_to_show = paired if show_all else [p for p in paired if p["severity_rank"] > 0]
    title = "ALL PAIRED FRAMES (--show-all)" if show_all else f"FRAMES WITH DIFFERENCES OR SPECIAL ATTENTION ({len(rows_to_show)}/{len(paired)})"
    print(c.bold(f"--- {title} ---"))

    if not rows_to_show:
        print(c.green("All paired frames are within tolerances! Re-run with --show-all to inspect every row."))
        return

    header = (
        f"{'SEV':<4} {'vf':>4} {'idx':>3} | {'raw(XL/KR)':^9} {'dRaw':>5} | "
        f"{'oct(XL/KR)':^9} | {'mat(XL/KR)':^9} | {'inl(XL/KR)':^9} | "
        f"{'rep(XL/KR)':^11} | {'rot(XL/KR)':^11} | {'ms':>6} | "
        f"{'status(XL->KR)':<24} | ATTENTION"
    )
    print(c.bold(header))
    print("-" * len(header))

    for p in rows_to_show:
        st_col = p["xl_st"] if p["xl_st"] == p["kr_st"] else f"{p['xl_st']}->{p['kr_st']}"
        attn = ", ".join(p["notes"]) if p["notes"] else "OK"
        line = (
            f"{p['sev_label']:<4} {p['vf']:>4} {p['s_idx']:>3} | "
            f"{_fmt_pair_int(p['xl_raw'], p['kr_raw'])} {p['d_raw']:>+5d} | "
            f"{_fmt_pair_int(p['xl_oct'], p['kr_oct'])} | "
            f"{_fmt_pair_int(p['xl_mat'], p['kr_mat'])} | "
            f"{_fmt_pair_int(p['xl_inl'], p['kr_inl'])} | "
            f"{_fmt_pair_float(p['xl_rep'], p['kr_rep'], '.2f')} | "
            f"{_fmt_pair_float(p['xl_rot'], p['kr_rot'], '.1f')} | "
            f"{p['kr_tot_ms']:>6.1f} | "
            f"{st_col:<24} | {attn}"
        )
        if p["severity_rank"] == 3:
            print(c.red(line))
        elif p["severity_rank"] == 2:
            print(c.yellow(line))
        elif p["severity_rank"] == 1:
            print(c.cyan(line))
        else:
            print(c.dim(line))


def _print_digest(paired: List[Dict[str, Any]], c: _Color) -> None:
    flagged = [p for p in paired if p["severity_rank"] > 0]
    clean = len(paired) - len(flagged)
    tag_counts: Counter[str] = Counter()
    for p in flagged:
        for t in p["tags"]:
            tag_counts[t] += 1

    print()
    print(c.bold("--- SPECIAL ATTENTION DIGEST ---"))
    print(f"Clean frames: {clean}/{len(paired)} | Flagged frames: {len(flagged)}/{len(paired)}")
    if tag_counts:
        summary_tags = ", ".join(f"{k}={v}" for k, v in tag_counts.most_common())
        print(f"Flag counts : {summary_tags}")

    worst_raw = max(paired, key=lambda p: abs(p["d_raw"]))
    non_init = [p for p in paired if not p["is_init"]]
    both_acc = [p for p in paired if p["both_acc"]]
    worst_lat = max(paired, key=lambda p: p["kr_tot_ms"])

    worst_parts = [f"max |dRaw|={abs(worst_raw['d_raw'])} at vf={worst_raw['vf']}"]
    if non_init:
        w_mat = max(non_init, key=lambda p: abs(p["d_mat"]))
        worst_parts.append(f"max |dMat|={abs(w_mat['d_mat'])} at vf={w_mat['vf']}")
    if both_acc:
        w_inl = max(both_acc, key=lambda p: abs(p["d_inl"]))
        w_rot = max(both_acc, key=lambda p: abs(p["d_rot"]))
        worst_parts.append(f"max |dInl|={abs(w_inl['d_inl'])} at vf={w_inl['vf']}")
        worst_parts.append(f"max |dRot|={abs(w_rot['d_rot']):.2f}deg at vf={w_rot['vf']}")
        with_rep = [p for p in both_acc if not math.isnan(p["kr_rep"])]
        if with_rep:
            w_rep = max(with_rep, key=lambda p: p["kr_rep"])
            worst_parts.append(f"max KR_reproj={w_rep['kr_rep']:.3f}px at vf={w_rep['vf']}")
    worst_parts.append(f"max KR_lat={worst_lat['kr_tot_ms']:.1f}ms at vf={worst_lat['vf']}")
    print("Worst cases : " + " | ".join(worst_parts))


def main(argv: Optional[List[str]] = None) -> int:
    root = _repo_root()
    ap = argparse.ArgumentParser(
        description="Compare Python VSLAM .xlsx report line-by-line against KR260 JSON run"
    )
    ap.add_argument(
        "--xlsx",
        default=str(root / "compareHasil" / "hasilNew.xlsx"),
        help="Path to simulation .xlsx report (default: compareHasil/hasilNew.xlsx)",
    )
    ap.add_argument(
        "--json",
        default=str(root / "sw" / "host" / "results" / "kria_dummy" / "dummy_reseed_run.json"),
        help="Path to KR260 run JSON (default: sw/host/results/kria_dummy/dummy_reseed_run.json)",
    )
    ap.add_argument(
        "--kr-stride",
        type=int,
        default=2,
        help="Video stride used for KR260 JSON (default: 2 -> kr_idx = vf // kr_stride)",
    )
    ap.add_argument("--show-all", action="store_true", help="Show all paired frames, not only flagged ones")
    ap.add_argument("--no-color", action="store_true", help="Disable ANSI colors")
    ap.add_argument("--raw-thr", type=int, default=15, help="Flag if |KR_raw - XL_raw| >= N (default: 15)")
    ap.add_argument("--oct-thr", type=int, default=5, help="Flag if |KR_oct - XL_oct| >= N (default: 5)")
    ap.add_argument("--mat-thr", type=int, default=30, help="Flag if |KR_mat - XL_mat| >= N (default: 30)")
    ap.add_argument("--inl-thr", type=int, default=30, help="Flag if |KR_inl - XL_inl| >= N (default: 30)")
    ap.add_argument("--reproj-thr", type=float, default=0.25, help="Flag if |d_reproj| >= px (default: 0.25)")
    ap.add_argument("--rot-thr", type=float, default=1.5, help="Flag if |d_rot| >= deg (default: 1.5)")
    ap.add_argument("--lat-thr", type=float, default=250.0, help="Flag if KR total_ms >= ms (default: 250.0)")
    args = ap.parse_args(argv)

    if args.kr_stride <= 0:
        raise ValueError("--kr-stride must be > 0")

    xlsx_path = Path(args.xlsx)
    json_path = Path(args.json)
    video_info, _totals, xl_rows = _load_xlsx(xlsx_path)
    with open(json_path, encoding="utf-8") as fh:
        kr_data = json.load(fh)
    kr_frames: List[Dict[str, Any]] = kr_data.get("frames", [])

    paired: List[Dict[str, Any]] = []
    unmatched_vfs: List[int] = []
    for xr in xl_rows:
        vf = _to_int(xr.get("video_frame"), -1)
        if vf < 0 or (vf % args.kr_stride) != 0:
            unmatched_vfs.append(vf)
            continue
        kr_idx = vf // args.kr_stride
        if kr_idx >= len(kr_frames):
            unmatched_vfs.append(vf)
            continue
        paired.append(_evaluate_pair(vf, xr, kr_frames, kr_idx, args))

    if not paired:
        print(f"No matching video_frame entries between '{xlsx_path}' and '{json_path}' (kr_stride={args.kr_stride}).")
        return 1

    use_color = sys.stdout.isatty() and not args.no_color
    c = _Color(use_color)
    _print_summary(xlsx_path, json_path, video_info, paired, unmatched_vfs, len(kr_frames), c)
    _print_table(paired, args.show_all, c)
    _print_digest(paired, c)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
