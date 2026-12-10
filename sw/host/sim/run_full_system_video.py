#!/usr/bin/env python3
"""Closed-loop full-system video runner: PL RTL vslam_pl_top (Vivado xsim) <-> PS orb_records + orb_backend."""

import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import time
from typing import Dict, List, Optional, Tuple

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
HOST_DIR = os.path.normpath(os.path.join(HERE, ".."))
ROOT = os.path.normpath(os.path.join(HERE, "../../.."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HOST_DIR, "src"))
sys.path.insert(0, os.path.join(ROOT, "common/model"))
sys.path.insert(0, os.path.join(ROOT, "hw/pyramid/model"))
sys.path.insert(0, os.path.join(ROOT, "hw/frontend_top/model"))
sys.path.insert(0, os.path.join(ROOT, "hw/orientation/model"))
sys.path.insert(0, os.path.join(ROOT, "hw/rbrief/model"))

from vslam_cfg import CFG
from orb_records import pack_matcher_job_stream, parse_frame_bin, unpack_matcher_output, angle_u16_from_quad_sec
from orb_backend import distribute_oct_tree, estimate_pose_and_triangulate, scale_to_level0, undistort_points
from orb_pyramid_golden import build_pyramid
from orb_frontend_golden import fast_score, gaussian7, nms3x3
from orientation_only import HALF as ORI_HALF, OrientationModule
from rbrief_python import make_pattern, rbrief as rbrief_desc
from trig_decoder import decode_trig
from vslam_pl_golden import orb_match_ref_py

VIVADO_BIN = r"D:\Apps\Vivado\2026.1\Vivado\bin"
XSIM_WORK = r"C:\Users\ASUS\.gemini\antigravity-cli\brain\6748b3a6-ee03-4817-9df8-4e1071eb011f\scratch\xsim_vid"


def _golden_extract_kps(img_u8: np.ndarray, pattern, ori_mod: OrientationModule, fast_thr: int) -> List[Dict]:
    """Hardware-faithful 4-level ORB golden feature list matching orb_extractor_ip order per level."""
    pyr_rounding = "round" if CFG.PYR_ROUND else "floor"
    pyr = build_pyramid(img_u8, levels=CFG.PYR_LEVELS, rounding=pyr_rounding)
    feats: List[Dict] = []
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
        for r in ori_results:
            c_val, s_val = decode_trig(r.quadrant, r.sector)
            win37 = [
                g6[row][r.x - ORI_HALF : r.x + ORI_HALF + 1]
                for row in range(r.y - ORI_HALF, r.y + ORI_HALF + 1)
            ]
            d_int = rbrief_desc(win37, pattern, c_val, s_val)
            desc_hex = int(d_int).to_bytes(32, "big").hex()
            feats.append({
                "level": lvl,
                "x": int(r.x + 3),
                "y": int(r.y + 3),
                "score": int(score_map[(r.x, r.y)]),
                "angle_u16": int(angle_u16_from_quad_sec(r.quadrant, r.sector, n_sect=CFG.N_SECT)),
                "desc_hex": desc_hex,
            })
    return feats


def _verify_rtl_frame_bitexact(pkt, gold_feats: List[Dict], frame_idx: int) -> None:
    """Assert parsed RTL Buffer-A .bin matches hardware golden features bit-for-bit."""
    assert pkt.header.n_records == len(gold_feats), (
        f"frame {frame_idx}: RTL n_records={pkt.header.n_records} != golden {len(gold_feats)}"
    )
    rtl_set = {
        (kp["level"], int(kp["x"]), int(kp["y"]), kp["score"], kp["angle_u16"], kp["desc_hex"])
        for kp in pkt.keypoints
    }
    gold_set = {
        (g["level"], g["x"], g["y"], g["score"], g["angle_u16"], g["desc_hex"])
        for g in gold_feats
    }
    assert rtl_set == gold_set, f"frame {frame_idx}: RTL vs golden feature/descriptor mismatch"


def _compile_xsim(width: int, height: int) -> None:
    os.makedirs(XSIM_WORK, exist_ok=True)
    rtl_files = []
    with open(os.path.join(ROOT, "scripts/rtl.f"), encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line and not line.startswith("#") and not line.startswith("+incdir"):
                rtl_files.append(os.path.join(ROOT, line))

    ori_inc = os.path.join(ROOT, "hw/orientation/rtl")
    rb_inc = os.path.join(ROOT, "hw/rbrief/rtl")
    tb_sv = os.path.join(ROOT, "hw/frontend_top/tb/tb_vslam_video.sv")
    defs_f = os.path.join(XSIM_WORK, "xvlog_defs.f")
    with open(defs_f, "w", encoding="utf-8") as fd:
        fd.write(f"-d\nVID_IMG_W={int(width)}\n-d\nVID_IMG_H={int(height)}\n")

    subprocess.run(
        [os.path.join(VIVADO_BIN, "xvlog.bat"), "-nolog", "-sv", "-f", "xvlog_defs.f", "-i", ori_inc, "-i", rb_inc, *rtl_files, tb_sv],
        cwd=XSIM_WORK,
        check=True,
    )
    subprocess.run(
        [os.path.join(VIVADO_BIN, "xelab.bat"), "-nolog", "tb_vslam_video", "-s", "snap_vid", "-L", "xil_defaultlib"],
        cwd=XSIM_WORK,
        check=True,
    )


def _run_xsim_mode(mode: str, xsim_io_rel: str = "io") -> str:
    opt_name = f"xsim_{mode}.f"
    opt_path = os.path.join(XSIM_WORK, opt_name)
    with open(opt_path, "w", encoding="utf-8") as fh:
        fh.write(
            "\n".join(
                [
                    "-nolog",
                    "snap_vid",
                    "-testplusarg",
                    f"mode={mode}",
                    "-testplusarg",
                    f"workdir={xsim_io_rel}",
                    "-runall",
                ]
            )
            + "\n"
        )
    proc = subprocess.run(
        [os.path.join(VIVADO_BIN, "xsim.bat"), "-f", opt_name],
        cwd=XSIM_WORK,
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode != 0:
        if proc.stdout:
            print(proc.stdout, flush=True)
        if proc.stderr:
            print(proc.stderr, flush=True)
        raise RuntimeError(f"xsim mode={mode} failed with rc={proc.returncode}")
    out = proc.stdout + "\n" + proc.stderr
    for line in out.splitlines():
        if line.startswith("[RTL_") or "TB_RESULT:" in line or "ERR:" in line:
            print(line, flush=True)
    assert "TB_RESULT: PASS" in out, f"xsim mode={mode} did not report TB_RESULT: PASS"
    return out


def rot_angle_deg(R: np.ndarray) -> float:
    tr = np.clip((np.trace(R) - 1.0) * 0.5, -1.0, 1.0)
    return math.degrees(math.acos(float(tr)))


def _apply_loop_closure(
    R_poses: List[np.ndarray],
    C_poses: List[np.ndarray],
    dt_steps: List[np.ndarray],
    local_clouds: List[Tuple[int, np.ndarray]],
    lc_info: Dict,
) -> Tuple[np.ndarray, np.ndarray, Dict]:
    """1-loop SE(3) chordal relaxation using a PL-verified loop closure (a -> b)."""
    a = int(lc_info["a"])
    b = int(lc_info["b"])
    R_ab = lc_info["R"]
    t_ab = lc_info["t"]
    n = len(R_poses)

    R_target_b = R_poses[a] @ R_ab.T
    E_R = R_poses[b].T @ R_target_b
    omega, _ = cv2.Rodrigues(E_R)
    omega = omega.reshape(3)
    rot_err_deg = rot_angle_deg(E_R)

    R_closed: List[np.ndarray] = []
    span = float(max(1, b - a))
    for k in range(n):
        if k <= a:
            R_closed.append(R_poses[k].copy())
        elif k <= b:
            alpha = (k - a) / span
            dR, _ = cv2.Rodrigues(alpha * omega)
            R_closed.append(R_poses[k] @ dR)
        else:
            R_closed.append(R_poses[k] @ E_R)

    C_rot: List[np.ndarray] = [C_poses[k].copy() if k <= a else np.zeros(3, dtype=np.float64) for k in range(n)]
    for k in range(max(1, a + 1), n):
        C_rot[k] = C_rot[k - 1] + (R_closed[k - 1] @ dt_steps[k])

    s = np.zeros(n, dtype=np.float64)
    for k in range(a + 1, b + 1):
        s[k] = s[k - 1] + float(np.linalg.norm(C_rot[k] - C_rot[k - 1]))

    nz_steps = [float(np.linalg.norm(dt)) for dt in dt_steps if np.linalg.norm(dt) > 1e-6]
    med_step = float(np.median(nz_steps)) if nz_steps else 1.0
    u_ab = R_closed[a] @ (-R_ab.T @ t_ab)
    C_target_b = C_rot[a] + 0.5 * med_step * u_ab
    delta_C = C_target_b - C_rot[b]

    C_closed: List[np.ndarray] = []
    for k in range(n):
        if k <= a:
            C_closed.append(C_rot[k].copy())
        elif k <= b:
            w = (s[k] / s[b]) if s[b] > 1e-9 else ((k - a) / span)
            C_closed.append(C_rot[k] + w * delta_C)
        else:
            C_closed.append(C_rot[k] + delta_C)

    closed_pts = [
        (R_closed[pidx] @ pts.T).T + C_closed[pidx]
        for pidx, pts in local_clouds
        if len(pts) > 0
    ]
    cloud_arr = np.vstack(closed_pts) if closed_pts else np.zeros((0, 3))
    traj_arr = np.vstack(C_closed) if C_closed else np.zeros((0, 3))

    stats = {
        "a": a,
        "b": b,
        "rot_err_deg": round(rot_err_deg, 2),
        "open_gap_unscaled": round(float(np.linalg.norm(C_poses[b] - C_poses[a])), 3),
        "closed_gap_unscaled": round(float(np.linalg.norm(C_closed[b] - C_closed[a])), 3),
    }
    return traj_arr, cloud_arr, stats


def render_plot(
    out_png: str,
    video_name: str,
    orig_dims: Tuple[int, int],
    rtl_dims: Tuple[int, int],
    K: np.ndarray,
    frame_logs: List[Dict],
    best_pair: Optional[Dict],
    best_lc: Optional[Dict],
    last_track_vis: Optional[Dict],
    traj_raw: np.ndarray,
    traj_closed: np.ndarray,
    map_pts: np.ndarray,
    n_ext_exact: int,
    n_mat_exact: int,
    n_odom_pairs: int,
    n_total_pairs: int,
    lc_stats: Optional[Dict],
) -> None:
    plt.style.use("dark_background")
    fig, axes = plt.subplots(2, 2, figsize=(14, 10), dpi=130)
    fig.patch.set_facecolor("#0f141c")
    for ax in axes.flat:
        ax.set_facecolor("#181f2b")

    accepted = [f for f in frame_logs if f["status"] == "accepted"]
    med_inl = float(np.median([f["inliers"] for f in accepted])) if accepted else 0.0
    med_rep = float(np.median([f["median_reproj_px"] for f in accepted])) if accepted else 0.0
    tot_rot = sum(f["rot_step_deg"] for f in accepted if f["rot_step_deg"] is not None)
    lc_txt = (
        f"LC={best_lc['n_inliers']}/{len(best_lc['pts0'])}"
        if best_lc is not None
        else "LC=none"
    )
    fig.suptitle(
        f"VslamCihuyy FULL CLOSED-LOOP SYSTEM (PL RTL vslam_pl_top + PS Backend): {video_name}\n"
        f"{orig_dims[0]}x{orig_dims[1]} -> {rtl_dims[0]}x{rtl_dims[1]} | "
        f"RTL Ext bit-exact={n_ext_exact}/{len(frame_logs)} | RTL Match bit-exact={n_mat_exact}/{n_total_pairs} (odom+LC) | "
        f"Accepted={len(accepted)}/{n_odom_pairs} | Rot={tot_rot:.1f}deg | {lc_txt} | Med reproj={med_rep:.2f} px",
        fontsize=11.0,
        fontweight="bold",
        color="#34d399",
        y=0.98,
    )

    ax0 = axes[0, 0]
    top_pair = best_lc if best_lc is not None else best_pair
    if top_pair is not None:
        im0, im1 = top_pair["im0"], top_pair["im1"]
        gap = 8
        canvas = np.zeros((max(im0.shape[0], im1.shape[0]), im0.shape[1] + gap + im1.shape[1]), dtype=np.uint8)
        canvas[: im0.shape[0], : im0.shape[1]] = im0
        canvas[: im1.shape[0], im0.shape[1] + gap :] = im1
        ax0.imshow(canvas, cmap="gray", vmin=0, vmax=255)
        xoff = im0.shape[1] + gap
        for (x0, y0), (x1, y1), inl in zip(top_pair["pts0"], top_pair["pts1"], top_pair["inliers"]):
            col = "#34d399" if inl else "#f87171"
            ax0.plot([x0, x1 + xoff], [y0, y1], color=col, linewidth=0.9, alpha=0.75 if inl else 0.3)
            ax0.scatter([x0, x1 + xoff], [y0, y1], color=col, s=8, alpha=0.85)
        if best_lc is not None:
            ax0.set_title(
                f"PL orb_match_top Loop-Closure (frame {top_pair['src0']} <-> {top_pair['src1']}): "
                f"{top_pair['n_inliers']}/{len(top_pair['pts0'])} inliers, {top_pair['med_reproj']:.2f} px",
                fontsize=10,
                color="#e8eef6",
            )
        else:
            ax0.set_title(
                f"PL orb_match_top Pair (frame {top_pair['src0']} -> {top_pair['src1']}): "
                f"{top_pair['n_inliers']}/{len(top_pair['pts0'])} RANSAC inliers",
                fontsize=10,
                color="#e8eef6",
            )
    else:
        ax0.set_title("PL orb_match_top Best Pair", fontsize=10)
    ax0.axis("off")

    ax1 = axes[0, 1]
    if last_track_vis is not None:
        ax1.imshow(last_track_vis["im"], cmap="gray", vmin=0, vmax=255)
        for (x0, y0), (x1, y1), ok in zip(last_track_vis["pts0"], last_track_vis["pts1"], last_track_vis["inliers"]):
            ax1.plot([x0, x1], [y0, y1], color="#38bdf8" if ok else "#facc15", linewidth=1.0, alpha=0.8)
            ax1.scatter([x1], [y1], color="#34d399" if ok else "#f87171", s=9)
        ax1.set_title(
            f"RTL Match Flow Vectors (frame {last_track_vis['src0']} -> {last_track_vis['src1']}, "
            f"med_disp={last_track_vis['med_disp']:.2f} px)",
            fontsize=10,
            color="#e8eef6",
        )
    else:
        ax1.set_title("RTL Match Flow Vectors", fontsize=10)
    ax1.axis("off")

    ax2 = axes[1, 0]
    xs = [f["sample_idx"] for f in frame_logs]
    ax2.plot(xs, [f["rtl_raw"] for f in frame_logs], label="PL Buffer-A feats", color="#94a3b8", linewidth=1.4)
    ax2.plot(xs, [f["rtl_matches"] for f in frame_logs], label="PL orb_match_top matches", color="#facc15", linewidth=1.6)
    ax2.plot(xs, [f["inliers"] for f in frame_logs], label="PS RANSAC inliers", color="#34d399", linewidth=1.8)
    ax2.set_xlabel("Sampled Frame Index", fontsize=9)
    ax2.set_ylabel("Count", fontsize=9)
    ax2.grid(True, alpha=0.2)
    ax2_r = ax2.twinx()
    rep_x = [f["sample_idx"] for f in accepted]
    rep_y = [f["median_reproj_px"] for f in accepted]
    if rep_x:
        ax2_r.plot(rep_x, rep_y, "o--", color="#fb7185", markersize=4.0, linewidth=1.1, label="Med reproj (px)")
    ax2_r.set_ylabel("Median Reproj (px)", color="#fb7185", fontsize=9)
    ax2_r.set_ylim(0.0, max(1.5, max(rep_y) * 1.25) if rep_y else 2.0)
    h1, l1 = ax2.get_legend_handles_labels()
    h2, l2 = ax2_r.get_legend_handles_labels()
    ax2.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=7.5, framealpha=0.6)
    ax2.set_title(f"Closed-Loop RTL Extract -> RTL Match -> PS Inliers (Med {med_inl:.0f})", fontsize=10, color="#e8eef6")

    ax3 = axes[1, 1]
    if len(map_pts) > 0:
        ax3.scatter(map_pts[:, 0], map_pts[:, 2], s=6, color="#38bdf8", alpha=0.35, label=f"Map pts ({len(map_pts)})")
    if len(traj_raw) > 0:
        ax3.plot(
            traj_raw[:, 0],
            traj_raw[:, 2],
            "--",
            color="#f59e0b",
            alpha=0.65,
            linewidth=1.4,
            label="Open-loop VO",
        )
    if len(traj_closed) > 0:
        ax3.plot(
            traj_closed[:, 0],
            traj_closed[:, 2],
            "-o",
            color="#34d399",
            markersize=3.6,
            linewidth=1.8,
            label="Loop-closed VO (PL LC)" if lc_stats is not None else "Camera pose steps",
        )
        if lc_stats is not None:
            ia, ib = lc_stats["a"], lc_stats["b"]
            ax3.plot(
                [traj_closed[ia, 0], traj_closed[ib, 0]],
                [traj_closed[ia, 2], traj_closed[ib, 2]],
                ":",
                color="#e879f9",
                linewidth=2.0,
                label=f"PL LC link ({ia}<->{ib})",
            )
        ax3.scatter([traj_closed[0, 0]], [traj_closed[0, 2]], color="#facc15", s=65, zorder=5, label="Start")
        ax3.scatter([traj_closed[-1, 0]], [traj_closed[-1, 2]], color="#f87171", s=65, marker="^", zorder=5, label="End")
    ax3.set_xlabel("World X (unscaled)", fontsize=9)
    ax3.set_ylabel("World Z (unscaled)", fontsize=9)
    ax3.set_aspect("equal", adjustable="datalim")
    ax3.grid(True, alpha=0.25)
    ax3.legend(loc="best", fontsize=7.5, framealpha=0.6)
    ax3.set_title(
        f"Unscaled Monocular Trajectory (X-Z) · Provisional K (fx={K[0,0]:.1f})",
        fontsize=10,
        color="#e8eef6",
    )

    plt.tight_layout(rect=[0.0, 0.0, 1.0, 0.92])
    os.makedirs(os.path.dirname(os.path.abspath(out_png)), exist_ok=True)
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser(description="Closed-loop vslam_pl_top xsim + PS backend on testVid.mp4")
    ap.add_argument("--video", default=os.path.join(ROOT, "testVid.mp4"))
    ap.add_argument("--width", type=int, default=104)
    ap.add_argument("--height", type=int, default=184)
    ap.add_argument("--stride", type=int, default=24)
    ap.add_argument("--max-frames", type=int, default=30)
    ap.add_argument("--workdir", default=os.path.join(ROOT, "build/testVid_full_system"))
    ap.add_argument("--plot", default=os.path.join(HOST_DIR, "results", "testVid_full_system_result.png"))
    ap.add_argument("--artifact-copy", default="")
    ap.add_argument("--skip-compile", action="store_true")
    ap.add_argument("--th-dist", type=int, default=64)
    ap.add_argument("--ratio", type=float, default=0.9)
    ap.add_argument("--same-level-only", action="store_true")
    ap.add_argument("--min-disp", type=float, default=0.8)
    ap.add_argument("--no-loop-closure", action="store_true")
    args = ap.parse_args()

    os.makedirs(args.workdir, exist_ok=True)
    xsim_io = os.path.join(XSIM_WORK, "io")
    os.makedirs(xsim_io, exist_ok=True)
    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        raise SystemExit(f"Cannot open video: {args.video}")
    w_orig = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h_orig = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = float(cap.get(cv2.CAP_PROP_FPS))
    total_video_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))

    imgs_u8: List[np.ndarray] = []
    vid_indices: List[int] = []
    src_idx = 0
    while len(imgs_u8) < args.max_frames:
        ok, bgr = cap.read()
        if not ok:
            break
        if src_idx % args.stride == 0:
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            rsz = cv2.resize(gray, (args.width, args.height), interpolation=cv2.INTER_AREA)
            imgs_u8.append(rsz)
            vid_indices.append(src_idx)
        src_idx += 1
    cap.release()

    n_frames = len(imgs_u8)
    print(f"Loaded {n_frames} frames ({w_orig}x{h_orig} -> {args.width}x{args.height}, stride={args.stride})", flush=True)

    # Emit pixel hex inputs for PL vslam_pl_top extraction
    with open(os.path.join(xsim_io, "video_meta.hex"), "w") as fm:
        fm.write(f"{n_frames} {int(CFG.FAST_THR)}\n")
    for f_idx, im in enumerate(imgs_u8):
        flat = im.reshape(-1)
        with open(os.path.join(xsim_io, f"frame_{f_idx:04d}_pix.hex"), "w") as fp:
            for b in range(0, len(flat), 4):
                w32 = (
                    int(flat[b])
                    | (int(flat[b + 1]) << 8)
                    | (int(flat[b + 2]) << 16)
                    | (int(flat[b + 3]) << 24)
                )
                fp.write(f"{w32:08x}\n")

    t0 = time.time()
    print("=== Phase 1: Compiling vslam_pl_top + tb_vslam_video in Vivado xsim ===", flush=True)
    snap_dir = os.path.join(XSIM_WORK, "xsim.dir", "snap_vid")
    if args.skip_compile and os.path.exists(snap_dir):
        print(f"Reusing compiled xsim snapshot: {snap_dir}", flush=True)
    else:
        _compile_xsim(args.width, args.height)

    print("=== Phase 2: Running PL RTL Extractor (vslam_pl_top.u_extractor) ===", flush=True)
    _run_xsim_mode("extract", "io")
    for f_idx in range(n_frames):
        fname = f"frame_{f_idx:04d}_rtl.bin"
        shutil.copy2(os.path.join(xsim_io, fname), os.path.join(args.workdir, fname))

    print("=== Phase 3: Parsing RTL Buffer-A .bin, verifying bit-exactness, packing Buffer-B jobs ===", flush=True)
    fx = fy = 0.85 * max(args.width, args.height)
    K = np.array([[fx, 0.0, args.width * 0.5], [0.0, fy, args.height * 0.5], [0.0, 0.0, 1.0]], dtype=np.float64)
    pattern = make_pattern(seed=CFG.PATTERN_SEED)
    ori_mod = OrientationModule(n_sectors=CFG.N_SECT, rounding="paper", tan_frac_bits=CFG.ORIENT_TAN_FRAC)

    parsed_frames: List[Dict] = []
    n_ext_exact = 0
    for f_idx, im in enumerate(imgs_u8):
        bin_path = os.path.join(args.workdir, f"frame_{f_idx:04d}_rtl.bin")
        pkt = parse_frame_bin(bin_path)
        gold_feats = _golden_extract_kps(im, pattern, ori_mod, CFG.FAST_THR)
        _verify_rtl_frame_bitexact(pkt, gold_feats, f_idx)
        n_ext_exact += 1

        kps, descs = distribute_oct_tree(pkt.keypoints, pkt.descriptors, args.width, args.height, CFG.BACKEND_MAX_FEATURES)
        kps = scale_to_level0(kps, scale_factor=CFG.PYR_SCALE_FACTOR)
        pts = np.array([[kp["x_l0"], kp["y_l0"]] for kp in kps], dtype=np.float64) if kps else np.zeros((0, 2))
        und = undistort_points(pts, K, dist_coeffs=None)
        for kp, uv in zip(kps, und):
            kp["x_u"] = float(uv[0])
            kp["y_u"] = float(uv[1])

        parsed_frames.append({
            "sample_idx": f_idx,
            "video_frame": vid_indices[f_idx],
            "time_s": round(vid_indices[f_idx] / max(fps, 1e-6), 3),
            "buf_a_bytes": os.path.getsize(bin_path),
            "n_raw": pkt.header.n_records,
            "kps": kps,
            "descs": descs,
        })

    # Emit Buffer-B jobs for consecutive odometry pairs (p -> p+1) + loop-closure candidates (a -> b)
    n_odom = max(0, n_frames - 1)
    pair_specs: List[Tuple[str, int, int, Dict]] = []

    def _pack_and_write(p_idx: int, idx_a: int, idx_b: int, use_win: bool, kind: str) -> None:
        fa = parsed_frames[idx_a]
        fb = parsed_frames[idx_b]
        job = pack_matcher_job_stream(
            fa["kps"],
            fa["descs"],
            fb["kps"],
            fb["descs"],
            args.width,
            args.height,
            ratio=args.ratio,
            win_r=CFG.MATCH_WIN_R,
            th_dist=args.th_dist,
            one_to_one=True,
            check_orient=True,
            use_window=use_win,
            same_level_only=args.same_level_only,
        )
        n_t = job["n_train"]
        n_q = job["n_query"]
        flags = int(job["one_to_one"]) | (int(job["check_orient"]) << 1)
        n_words = len(job["stream_u64"])
        with open(os.path.join(xsim_io, f"pair_{p_idx:04d}_cfg.hex"), "w") as fc:
            fc.write(f"{n_t} {n_q} {job['th_dist']} {flags} {n_words}\n")
        with open(os.path.join(xsim_io, f"pair_{p_idx:04d}_stream.hex"), "w") as fs:
            for w in job["stream_u64"]:
                fs.write(f"{int(w):016x}\n")
        pair_specs.append((kind, idx_a, idx_b, job))

    for p_idx in range(n_odom):
        _pack_and_write(p_idx, p_idx, p_idx + 1, use_win=True, kind="odom")

    if (not args.no_loop_closure) and n_frames >= 12:
        lc_idx = n_odom
        for b in range(max(4, n_frames - 6), n_frames):
            for a in range(0, min(4, n_frames - 8)):
                _pack_and_write(lc_idx, a, b, use_win=False, kind="lc")
                lc_idx += 1

    n_pairs = len(pair_specs)
    with open(os.path.join(xsim_io, "match_meta.hex"), "w") as fm:
        fm.write(f"{n_pairs}\n")

    if n_pairs > 0:
        print(f"=== Phase 4: Running PL RTL Matcher ({n_odom} odom + {n_pairs - n_odom} LC candidates) ===", flush=True)
        _run_xsim_mode("match", "io")
        for p_idx in range(n_pairs):
            fname = f"pair_{p_idx:04d}_rtl_match.hex"
            shutil.copy2(os.path.join(xsim_io, fname), os.path.join(args.workdir, fname))

    print("=== Phase 5: Unpacking RTL matches, verifying bit-exactness, solving 3D pose, loop closure & map ===", flush=True)
    n_mat_exact = 0
    R_wc = np.eye(3, dtype=np.float64)
    C_w = np.zeros(3, dtype=np.float64)
    R_poses: List[np.ndarray] = [R_wc.copy()]
    C_poses: List[np.ndarray] = [C_w.copy()]
    dt_steps: List[np.ndarray] = [np.zeros(3, dtype=np.float64)]
    local_clouds: List[Tuple[int, np.ndarray]] = []
    prev_kp3d_world: Dict[int, np.ndarray] = {}
    best_pair: Optional[Dict] = None
    best_lc: Optional[Dict] = None
    last_track_vis: Optional[Dict] = None
    frame_logs: List[Dict] = []

    if n_frames > 0:
        f0 = parsed_frames[0]
        frame_logs.append({
            "sample_idx": 0,
            "video_frame": f0["video_frame"],
            "time_s": f0["time_s"],
            "rtl_raw": f0["n_raw"],
            "buf_a_bytes": f0["buf_a_bytes"],
            "rtl_matches": 0,
            "med_disp_px": 0.0,
            "inliers": 0,
            "median_reproj_px": None,
            "rot_step_deg": None,
            "status": "init_kf",
        })

    for p_idx, (kind, idx_a, idx_b, job) in enumerate(pair_specs):
        f0 = parsed_frames[idx_a]
        f1 = parsed_frames[idx_b]

        with open(os.path.join(args.workdir, f"pair_{p_idx:04d}_rtl_match.hex")) as fr:
            raw_words = [int(line.strip(), 16) for line in fr if line.strip()]
        rtl_decoded = unpack_matcher_output(raw_words)

        # Bit-exact verification against vslam_pl_golden.orb_match_ref_py
        n_t = job["n_train"]
        n_q = job["n_query"]
        t_recs = [{"desc_bytes": job["train_descs_sorted"][j]} for j in range(n_t)]
        q_recs = [{"desc_bytes": f1["descs"][i]} for i in range(n_q)]
        exp_m, exp_d, _ = orb_match_ref_py(
            t_recs,
            [int(v) for v in job["train_meta_u64"]],
            q_recs,
            job["query_meta0"],
            job["query_meta1"],
            job["th_dist"],
            [int(v) for v in job["ratio_lim"]],
            int(job["one_to_one"]),
            int(job["check_orient"]),
        )
        assert rtl_decoded == [(m, d) for m, d in zip(exp_m, exp_d)], f"pair {p_idx}: RTL matcher mismatch!"
        n_mat_exact += 1

        matches = []
        sorted_map = job["sorted_train_indices"]
        for q_idx, (tr_sorted_idx, dist) in enumerate(rtl_decoded):
            if tr_sorted_idx >= 0:
                matches.append((sorted_map[tr_sorted_idx], q_idx, dist))

        if kind == "lc":
            if len(matches) >= 12:
                pts0 = np.array([[f0["kps"][i]["x_u"], f0["kps"][i]["y_u"]] for i, _, _ in matches])
                pts1 = np.array([[f1["kps"][j]["x_u"], f1["kps"][j]["y_u"]] for _, j, _ in matches])
                try:
                    pose = estimate_pose_and_triangulate(
                        pts0, pts1, K, ransac_iters=CFG.RANSAC_ITERS, thresh_px=CFG.RANSAC_THRESH_PX
                    )
                    inl_mask = pose["inliers"]
                    n_inl = int(inl_mask.sum())
                    med_rep = float(pose["median_reproj_px"])
                    if n_inl >= 18 and med_rep < 1.5 and (best_lc is None or n_inl > best_lc["n_inliers"]):
                        best_lc = {
                            "a": idx_a,
                            "b": idx_b,
                            "src0": f0["video_frame"],
                            "src1": f1["video_frame"],
                            "im0": imgs_u8[idx_a],
                            "im1": imgs_u8[idx_b],
                            "pts0": pts0,
                            "pts1": pts1,
                            "inliers": inl_mask,
                            "n_inliers": n_inl,
                            "med_reproj": med_rep,
                            "R": pose["R"],
                            "t": pose["t"],
                        }
                except Exception:
                    pass
            continue

        rec: Dict = {
            "sample_idx": idx_b,
            "video_frame": f1["video_frame"],
            "time_s": f1["time_s"],
            "rtl_raw": f1["n_raw"],
            "buf_a_bytes": f1["buf_a_bytes"],
            "rtl_matches": len(matches),
            "med_disp_px": 0.0,
            "inliers": 0,
            "median_reproj_px": None,
            "rot_step_deg": None,
            "status": "low_matches",
        }
        dt_step = np.zeros(3, dtype=np.float64)

        if len(matches) >= 12:
            pts0 = np.array([[f0["kps"][i]["x_u"], f0["kps"][i]["y_u"]] for i, _, _ in matches])
            pts1 = np.array([[f1["kps"][j]["x_u"], f1["kps"][j]["y_u"]] for _, j, _ in matches])
            med_disp = float(np.median(np.linalg.norm(pts1 - pts0, axis=1)))
            rec["med_disp_px"] = round(med_disp, 3)

            if med_disp < args.min_disp:
                rec["status"] = "low_parallax"
                prev_kp3d_world = {}
            else:
                try:
                    pose = estimate_pose_and_triangulate(
                        pts0, pts1, K, ransac_iters=CFG.RANSAC_ITERS, thresh_px=CFG.RANSAC_THRESH_PX
                    )
                    inl_mask = pose["inliers"]
                    n_inl = int(inl_mask.sum())
                    med_rep = float(pose["median_reproj_px"])
                    rec["inliers"] = n_inl
                    rec["median_reproj_px"] = round(med_rep, 3)

                    if n_inl >= 10 and med_rep < 3.0:
                        R_rel = pose["R"]
                        t_rel = pose["t"]
                        pts3d_cam0 = pose["pts3d"]
                        inlier_matches = [m for m, keep in zip(matches, inl_mask) if keep]

                        ratios = []
                        for (i_kp, _, _), x_cur in zip(inlier_matches, pts3d_cam0):
                            if i_kp in prev_kp3d_world and x_cur[2] > 0.1:
                                d_prev = float(np.linalg.norm(prev_kp3d_world[i_kp] - C_w))
                                d_cur = float(np.linalg.norm(x_cur))
                                if 0.05 < d_cur < 200.0 and d_prev > 0.05:
                                    ratios.append(d_prev / d_cur)
                        step_scale = float(np.clip(np.median(ratios), 0.25, 4.0)) if len(ratios) >= 5 else 1.0

                        C_prev = C_w.copy()
                        R_prev = R_wc.copy()
                        dt_step = -step_scale * (R_rel.T @ t_rel)
                        C_w = C_prev + (R_prev @ dt_step)
                        R_wc = R_prev @ R_rel.T

                        d_c0 = np.linalg.norm(pts3d_cam0, axis=1)
                        keep_c = (pts3d_cam0[:, 2] > 0.05) & (d_c0 < 25.0)
                        if np.any(keep_c):
                            local_clouds.append((idx_a, step_scale * pts3d_cam0[keep_c]))

                        prev_kp3d_world = {}
                        for (_, j_kp, _), x_c0 in zip(inlier_matches, pts3d_cam0):
                            if 0.05 < x_c0[2] and np.linalg.norm(x_c0) < 25.0:
                                prev_kp3d_world[j_kp] = C_prev + R_prev @ (step_scale * x_c0)

                        rec["rot_step_deg"] = round(rot_angle_deg(R_rel), 3)
                        rec["status"] = "accepted"

                        vis_info = {
                            "src0": f0["video_frame"],
                            "src1": f1["video_frame"],
                            "im0": imgs_u8[idx_a],
                            "im1": imgs_u8[idx_b],
                            "im": imgs_u8[idx_b],
                            "pts0": pts0,
                            "pts1": pts1,
                            "inliers": inl_mask,
                            "n_inliers": n_inl,
                            "med_disp": med_disp,
                        }
                        if best_pair is None or n_inl > best_pair["n_inliers"]:
                            best_pair = vis_info
                        last_track_vis = vis_info
                    else:
                        rec["status"] = "rejected"
                        prev_kp3d_world = {}
                except Exception as exc:
                    rec["status"] = f"pose_err:{exc}"
                    prev_kp3d_world = {}
        else:
            prev_kp3d_world = {}

        R_poses.append(R_wc.copy())
        C_poses.append(C_w.copy())
        dt_steps.append(dt_step)
        frame_logs.append(rec)

    elapsed_s = time.time() - t0
    traj_raw = np.vstack(C_poses) if C_poses else np.zeros((0, 3))
    lc_stats: Optional[Dict] = None
    if best_lc is not None:
        traj_closed, cloud_arr, lc_stats = _apply_loop_closure(R_poses, C_poses, dt_steps, local_clouds, best_lc)
    else:
        traj_closed = traj_raw
        raw_pts = [(R_poses[pidx] @ pts.T).T + C_poses[pidx] for pidx, pts in local_clouds if len(pts) > 0]
        cloud_arr = np.vstack(raw_pts) if raw_pts else np.zeros((0, 3))

    accepted = [f for f in frame_logs if f["status"] == "accepted"]
    status_counts: Dict[str, int] = {}
    for f in frame_logs:
        k = f["status"].split(":")[0]
        status_counts[k] = status_counts.get(k, 0) + 1

    lc_summary = None
    if best_lc is not None and lc_stats is not None:
        lc_summary = {
            "sample_a": best_lc["a"],
            "sample_b": best_lc["b"],
            "video_frame_a": best_lc["src0"],
            "video_frame_b": best_lc["src1"],
            "rtl_matches": int(len(best_lc["pts0"])),
            "inliers": best_lc["n_inliers"],
            "median_reproj_px": round(best_lc["med_reproj"], 3),
            "rot_err_deg": lc_stats["rot_err_deg"],
            "open_loop_gap_unscaled": lc_stats["open_gap_unscaled"],
            "closed_loop_gap_unscaled": lc_stats["closed_gap_unscaled"],
        }

    summary = {
        "video": args.video,
        "orig_dims": [w_orig, h_orig],
        "rtl_dims": [args.width, args.height],
        "fps": round(fps, 3),
        "total_video_frames": total_video_frames,
        "stride": args.stride,
        "sampled_frames": n_frames,
        "matcher_cfg": {
            "th_dist": args.th_dist,
            "ratio": args.ratio,
            "same_level_only": args.same_level_only,
            "min_disp": args.min_disp,
        },
        "rtl_ext_bitexact_frames": f"{n_ext_exact}/{n_frames}",
        "rtl_mat_bitexact_pairs": f"{n_mat_exact}/{n_pairs}",
        "rtl_mat_odom_pairs": n_odom,
        "rtl_mat_lc_pairs": n_pairs - n_odom,
        "runtime_s": round(elapsed_s, 2),
        "provisional_K": {"fx": K[0, 0], "fy": K[1, 1], "cx": K[0, 2], "cy": K[1, 2], "dist_coeffs": None},
        "status_counts": status_counts,
        "loop_closure": lc_summary,
        "totals": {
            "total_buf_a_bytes": sum(f["buf_a_bytes"] for f in parsed_frames),
            "mean_rtl_feats": round(float(np.mean([f["rtl_raw"] for f in frame_logs])), 1) if frame_logs else 0.0,
            "median_rtl_matches": round(float(np.median([f["rtl_matches"] for f in frame_logs[1:]])), 1) if n_odom else 0.0,
            "median_inliers_accepted": round(float(np.median([f["inliers"] for f in accepted])), 1) if accepted else 0.0,
            "median_reproj_px_accepted": round(float(np.median([f["median_reproj_px"] for f in accepted])), 3) if accepted else None,
            "map_points_3d": int(len(cloud_arr)),
            "unscaled_path_length": round(float(np.sum(np.linalg.norm(np.diff(traj_closed, axis=0), axis=1))), 3) if len(traj_closed) > 1 else 0.0,
            "cumulative_rot_deg": round(sum(f["rot_step_deg"] for f in accepted if f["rot_step_deg"] is not None), 2),
            "open_loop_end_to_start": round(float(np.linalg.norm(traj_raw[-1] - traj_raw[0])), 3) if len(traj_raw) > 1 else 0.0,
            "closed_loop_end_to_start": round(float(np.linalg.norm(traj_closed[-1] - traj_closed[0])), 3) if len(traj_closed) > 1 else 0.0,
        },
        "frames": frame_logs,
    }

    sum_path = os.path.join(args.workdir, "summary.json")
    with open(sum_path, "w", encoding="utf-8") as fs:
        json.dump(summary, fs, indent=2)

    render_plot(
        args.plot,
        os.path.basename(args.video),
        (w_orig, h_orig),
        (args.width, args.height),
        K,
        frame_logs,
        best_pair,
        best_lc,
        last_track_vis,
        traj_raw,
        traj_closed,
        cloud_arr,
        n_ext_exact,
        n_mat_exact,
        n_odom,
        n_pairs,
        lc_stats,
    )
    if args.artifact_copy:
        shutil.copy2(args.plot, args.artifact_copy)

    print(f"FULL_SYSTEM_PASS: RTL_EXT={n_ext_exact}/{n_frames}, RTL_MAT={n_mat_exact}/{n_pairs} (odom={n_odom}, lc={n_pairs - n_odom})")
    print(f"STATUS_COUNTS: {json.dumps(status_counts)}")
    print(f"LOOP_CLOSURE: {json.dumps(lc_summary)}")
    print(f"TOTALS: {json.dumps(summary['totals'])}")


if __name__ == "__main__":
    main()
