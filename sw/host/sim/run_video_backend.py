#!/usr/bin/env python3
"""Run VslamCihuyy hardware-faithful ORB frontend + PS backend (orb_records + orb_backend) on an MP4 video."""

import argparse
import json
import math
import os
import shutil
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
sys.path.insert(0, os.path.join(HOST_DIR, "src"))
sys.path.insert(0, os.path.join(ROOT, "common/model"))
sys.path.insert(0, os.path.join(ROOT, "hw/pyramid/model"))
sys.path.insert(0, os.path.join(ROOT, "hw/frontend_top/model"))
sys.path.insert(0, os.path.join(ROOT, "hw/orientation/model"))
sys.path.insert(0, os.path.join(ROOT, "hw/rbrief/model"))

from vslam_cfg import CFG
from orb_records import parse_frame_bin, pack_matcher_buffer_b, write_frame_bin, angle_u16_from_quad_sec
from orb_backend import (
    distribute_oct_tree,
    estimate_pose_and_triangulate,
    match_descriptors,
    scale_to_level0,
    undistort_points,
)
from orb_pyramid_golden import build_pyramid
from orb_frontend_golden import fast_score, gaussian7, nms3x3
from orientation_only import HALF as ORI_HALF, OrientationModule
from rbrief_python import make_pattern, rbrief as rbrief_desc
from trig_decoder import decode_trig


def extract_hw_golden(
    img_u8: np.ndarray,
    pattern,
    ori_mod: OrientationModule,
    fast_thr: int,
    out_bin: str,
    frame_id: int,
    timestamp_ns: int,
) -> Tuple[int, int]:
    """Run hardware-faithful 4-level ORB frontend and emit Buffer-A .bin."""
    H0, W0 = img_u8.shape
    pyr_rounding = "round" if CFG.PYR_ROUND else "floor"
    pyr = build_pyramid(img_u8, levels=CFG.PYR_LEVELS, rounding=pyr_rounding)
    kps: List[Dict] = []
    descs: List[np.ndarray] = []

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
            kps.append({
                "x": r.x + 3,
                "y": r.y + 3,
                "level": lvl,
                "score": score_map[(r.x, r.y)],
                "quad": r.quadrant,
                "sector": r.sector,
                "angle_u16": angle_u16_from_quad_sec(r.quadrant, r.sector, n_sect=CFG.N_SECT),
            })
            descs.append(np.frombuffer(int(d_int).to_bytes(32, "little"), dtype=np.uint8))

    desc_arr = np.vstack(descs) if descs else np.zeros((0, 32), dtype=np.uint8)
    write_frame_bin(out_bin, W0, H0, kps, desc_arr, frame_id=frame_id, timestamp_ns=timestamp_ns)
    return len(kps), os.path.getsize(out_bin)


def compute_resize_dims(w_orig: int, h_orig: int, max_side: int) -> Tuple[int, int]:
    """Scale preserving aspect ratio with even dims and min side >= 160 for 4 pyramid levels."""
    long_side = max(w_orig, h_orig)
    scale = min(1.0, float(max_side) / float(long_side))
    rw = max(160, (int(round(w_orig * scale)) // 2) * 2)
    rh = max(160, (int(round(h_orig * scale)) // 2) * 2)
    return rw, rh


def rot_angle_deg(R: np.ndarray) -> float:
    tr = np.clip((np.trace(R) - 1.0) * 0.5, -1.0, 1.0)
    return math.degrees(math.acos(float(tr)))


def render_summary_plot(
    out_png: str,
    video_name: str,
    orig_dims: Tuple[int, int],
    proc_dims: Tuple[int, int],
    K: np.ndarray,
    frame_logs: List[Dict],
    best_pair: Optional[Dict],
    last_track_vis: Optional[Dict],
    traj: np.ndarray,
    map_pts: np.ndarray,
) -> None:
    plt.style.use("dark_background")
    fig, axes = plt.subplots(2, 2, figsize=(14, 10), dpi=130)
    fig.patch.set_facecolor("#0f141c")
    for ax in axes.flat:
        ax.set_facecolor("#181f2b")

    accepted = [f for f in frame_logs if f["status"] == "accepted"]
    med_inl = float(np.median([f["inliers"] for f in accepted])) if accepted else 0.0
    med_rep = float(np.median([f["median_reproj_px"] for f in accepted])) if accepted else 0.0
    fig.suptitle(
        f"VslamCihuyy Backend Run: {video_name} ({orig_dims[0]}x{orig_dims[1]} -> {proc_dims[0]}x{proc_dims[1]}, "
        f"provisional fx=fy={K[0,0]:.1f} px)\n"
        f"Sampled={len(frame_logs)} frames | Accepted pose steps={len(accepted)} | "
        f"Median inliers={med_inl:.0f} | Median reproj={med_rep:.2f} px",
        fontsize=12,
        fontweight="bold",
        color="#e8eef6",
        y=0.98,
    )

    # Panel 1: Best keyframe pair matches
    ax0 = axes[0, 0]
    if best_pair is not None:
        im0, im1 = best_pair["im0"], best_pair["im1"]
        gap = 8
        canvas = np.zeros((max(im0.shape[0], im1.shape[0]), im0.shape[1] + gap + im1.shape[1]), dtype=np.uint8)
        canvas[: im0.shape[0], : im0.shape[1]] = im0
        canvas[: im1.shape[0], im0.shape[1] + gap :] = im1
        ax0.imshow(canvas, cmap="gray", vmin=0, vmax=255)
        xoff = im0.shape[1] + gap
        for (x0, y0), (x1, y1), inl in zip(best_pair["pts0"], best_pair["pts1"], best_pair["inliers"]):
            col = "#34d399" if inl else "#f87171"
            alp = 0.65 if inl else 0.25
            ax0.plot([x0, x1 + xoff], [y0, y1], color=col, linewidth=0.8, alpha=alp)
            ax0.scatter([x0, x1 + xoff], [y0, y1], color=col, s=6, alpha=0.8)
        ax0.set_title(
            f"Best Pair Matches (frame {best_pair['src0']} -> {best_pair['src1']}): "
            f"{best_pair['n_inliers']}/{len(best_pair['pts0'])} RANSAC inliers",
            fontsize=10,
            color="#e8eef6",
        )
    else:
        ax0.text(0.5, 0.5, "No accepted keyframe match pair", ha="center", va="center")
        ax0.set_title("Best Pair Matches", fontsize=10)
    ax0.axis("off")

    # Panel 2: Keypoint tracks on sample frame
    ax1 = axes[0, 1]
    if last_track_vis is not None:
        ax1.imshow(last_track_vis["im"], cmap="gray", vmin=0, vmax=255)
        pts0, pts1, inl = last_track_vis["pts0"], last_track_vis["pts1"], last_track_vis["inliers"]
        for (x0, y0), (x1, y1), ok in zip(pts0, pts1, inl):
            c = "#38bdf8" if ok else "#facc15"
            ax1.plot([x0, x1], [y0, y1], color=c, linewidth=1.0, alpha=0.75)
            ax1.scatter([x1], [y1], color="#34d399" if ok else "#f87171", s=8)
        ax1.set_title(
            f"2D Motion Flow Vectors (frame {last_track_vis['src0']} -> {last_track_vis['src1']}, "
            f"med_disp={last_track_vis['med_disp']:.2f} px)",
            fontsize=10,
            color="#e8eef6",
        )
    else:
        ax1.text(0.5, 0.5, "No motion tracks available", ha="center", va="center")
        ax1.set_title("2D Motion Flow Vectors", fontsize=10)
    ax1.axis("off")

    # Panel 3: Per-frame counts & reprojection error
    ax2 = axes[1, 0]
    xs = [f["sample_idx"] for f in frame_logs]
    n_ext = [f["n_raw"] for f in frame_logs]
    n_oct = [f["n_oct"] for f in frame_logs]
    n_mat = [f["n_matches"] for f in frame_logs]
    n_inl = [f["inliers"] for f in frame_logs]
    ax2.plot(xs, n_ext, label="Buffer-A raw feats", color="#94a3b8", linewidth=1.3)
    ax2.plot(xs, n_oct, label=f"OctTree kept (cap={CFG.BACKEND_MAX_FEATURES})", color="#38bdf8", linewidth=1.4)
    ax2.plot(xs, n_mat, label="Matches", color="#facc15", linewidth=1.5)
    ax2.plot(xs, n_inl, label="RANSAC inliers", color="#34d399", linewidth=1.7)
    ax2.set_xlabel("Sampled Frame Index", fontsize=9)
    ax2.set_ylabel("Count", fontsize=9)
    ax2.grid(True, alpha=0.2)
    ax2_r = ax2.twinx()
    rep_x = [f["sample_idx"] for f in accepted]
    rep_y = [f["median_reproj_px"] for f in accepted]
    if rep_x:
        ax2_r.plot(rep_x, rep_y, "o--", color="#fb7185", markersize=3.5, linewidth=1.0, label="Med reproj (px)")
    ax2_r.set_ylabel("Median Reproj (px)", color="#fb7185", fontsize=9)
    ax2_r.set_ylim(0.0, max(1.5, max(rep_y) * 1.25) if rep_y else 2.0)
    h1, l1 = ax2.get_legend_handles_labels()
    h2, l2 = ax2_r.get_legend_handles_labels()
    ax2.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=7.5, framealpha=0.6)
    ax2.set_title("Per-Frame Features, Matches, Inliers & Reproj Error", fontsize=10, color="#e8eef6")

    # Panel 4: Unscaled monocular X-Z trajectory + triangulated map points
    ax3 = axes[1, 1]
    if len(map_pts) > 0:
        ax3.scatter(map_pts[:, 0], map_pts[:, 2], s=5, color="#38bdf8", alpha=0.35, label=f"Map pts ({len(map_pts)})")
    if len(traj) > 0:
        ax3.plot(traj[:, 0], traj[:, 2], "-o", color="#34d399", markersize=3.5, linewidth=1.6, label="Camera pose steps")
        ax3.scatter([traj[0, 0]], [traj[0, 2]], color="#facc15", s=60, zorder=5, label="Start")
        ax3.scatter([traj[-1, 0]], [traj[-1, 2]], color="#f87171", s=60, marker="^", zorder=5, label="End")
    ax3.set_xlabel("World X (unscaled)", fontsize=9)
    ax3.set_ylabel("World Z (unscaled)", fontsize=9)
    ax3.set_aspect("equal", adjustable="datalim")
    ax3.grid(True, alpha=0.25)
    ax3.legend(loc="best", fontsize=8, framealpha=0.6)
    ax3.set_title("Unscaled Monocular Trajectory (X-Z) & Sparse Map · Provisional K", fontsize=10, color="#e8eef6")

    plt.tight_layout(rect=[0.0, 0.0, 1.0, 0.94])
    os.makedirs(os.path.dirname(os.path.abspath(out_png)), exist_ok=True)
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)


def run_video(args) -> None:
    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        raise SystemExit(f"Cannot open video: {args.video}")

    w_orig = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h_orig = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = float(cap.get(cv2.CAP_PROP_FPS))
    total_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    stride = args.stride if args.stride > 0 else max(1, total_frames // max(1, args.max_frames))

    rw, rh = compute_resize_dims(w_orig, h_orig, args.max_width)
    fx = fy = 0.85 * max(rw, rh)
    K = np.array([[fx, 0.0, rw * 0.5], [0.0, fy, rh * 0.5], [0.0, 0.0, 1.0]], dtype=np.float64)

    frames_dir = os.path.join(args.out_dir, "frames")
    os.makedirs(frames_dir, exist_ok=True)

    pattern = make_pattern(seed=CFG.PATTERN_SEED)
    ori_mod = OrientationModule(n_sectors=CFG.N_SECT, rounding="paper", tan_frac_bits=CFG.ORIENT_TAN_FRAC)

    frame_logs: List[Dict] = []
    # Current world pose (R_wc maps camera coords -> world vector; C_w is world camera position)
    R_wc = np.eye(3, dtype=np.float64)
    C_w = np.zeros(3, dtype=np.float64)
    traj: List[np.ndarray] = [C_w.copy()]
    all_map_pts: List[np.ndarray] = []

    kf_state: Optional[Dict] = None
    best_pair: Optional[Dict] = None
    last_track_vis: Optional[Dict] = None
    consec_low_matches = 0
    total_buf_a_bytes = 0
    total_buf_b_bytes = 0

    src_idx = 0
    sample_idx = 0
    t_start = time.time()

    while sample_idx < args.max_frames:
        ok, bgr = cap.read()
        if not ok:
            break
        if src_idx % stride != 0:
            src_idx += 1
            continue

        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        img_u8 = cv2.resize(gray, (rw, rh), interpolation=cv2.INTER_AREA)
        ts_ns = int(round((src_idx / max(fps, 1e-6)) * 1e9))
        bin_path = os.path.join(frames_dir, f"frame_{sample_idx:04d}.bin")

        n_raw, buf_a_bytes = extract_hw_golden(img_u8, pattern, ori_mod, CFG.FAST_THR, bin_path, sample_idx, ts_ns)
        pkt = parse_frame_bin(bin_path)
        kps, descs = distribute_oct_tree(
            pkt.keypoints, pkt.descriptors, rw, rh, CFG.BACKEND_MAX_FEATURES
        )
        kps = scale_to_level0(kps, scale_factor=CFG.PYR_SCALE_FACTOR)
        pts = np.array([[kp["x_l0"], kp["y_l0"]] for kp in kps], dtype=np.float64) if kps else np.zeros((0, 2))
        und = undistort_points(pts, K, dist_coeffs=None)
        for kp, uv in zip(kps, und):
            kp["x_u"] = float(uv[0])
            kp["y_u"] = float(uv[1])

        buf_b = pack_matcher_buffer_b(kps, descs, rw, rh, ratio=CFG.MATCH_RATIO)
        buf_b_bytes = len(buf_b["train_bytes"])
        total_buf_a_bytes += buf_a_bytes
        total_buf_b_bytes += buf_b_bytes

        rec: Dict = {
            "sample_idx": sample_idx,
            "video_frame": src_idx,
            "time_s": round(src_idx / max(fps, 1e-6), 3),
            "n_raw": n_raw,
            "n_oct": len(kps),
            "buf_a_bytes": buf_a_bytes,
            "buf_b_bytes": buf_b_bytes,
            "ref_sample": kf_state["sample_idx"] if kf_state else -1,
            "n_matches": 0,
            "med_disp_px": 0.0,
            "inliers": 0,
            "median_reproj_px": None,
            "rot_step_deg": None,
            "step_scale": None,
            "status": "init_kf",
        }

        if kf_state is None:
            kf_state = {
                "sample_idx": sample_idx,
                "video_frame": src_idx,
                "img_u8": img_u8,
                "kps": kps,
                "descs": descs,
                "R_wc": R_wc.copy(),
                "C_w": C_w.copy(),
                "kp3d_world": {},
            }
        else:
            mres = match_descriptors(
                kf_state["kps"],
                kf_state["descs"],
                kps,
                descs,
                max_dist=CFG.MATCH_MAX_DIST,
                ratio=CFG.MATCH_RATIO,
                check_orientation=True,
                hist_bins=CFG.ORIENT_HIST_BINS,
            )
            matches = mres["matches"]
            rec["n_matches"] = len(matches)

            if len(matches) < 15:
                consec_low_matches += 1
                rec["status"] = "low_matches"
                # Re-seed keyframe if scene panned completely past old keyframe
                if consec_low_matches >= 2:
                    rec["status"] = "reseed_kf"
                    kf_state = {
                        "sample_idx": sample_idx,
                        "video_frame": src_idx,
                        "img_u8": img_u8,
                        "kps": kps,
                        "descs": descs,
                        "R_wc": R_wc.copy(),
                        "C_w": C_w.copy(),
                        "kp3d_world": {},
                    }
                    consec_low_matches = 0
            else:
                consec_low_matches = 0
                pts0 = np.array([[kf_state["kps"][i]["x_u"], kf_state["kps"][i]["y_u"]] for i, _, _ in matches])
                pts1 = np.array([[kps[j]["x_u"], kps[j]["y_u"]] for _, j, _ in matches])
                disp = np.linalg.norm(pts1 - pts0, axis=1)
                med_disp = float(np.median(disp))
                rec["med_disp_px"] = round(med_disp, 3)

                if med_disp < 1.5:
                    rec["status"] = "low_parallax"
                else:
                    try:
                        pose = estimate_pose_and_triangulate(
                            pts0,
                            pts1,
                            K,
                            ransac_iters=CFG.RANSAC_ITERS,
                            thresh_px=CFG.RANSAC_THRESH_PX,
                        )
                        inl_mask = pose["inliers"]
                        n_inl = int(inl_mask.sum())
                        med_rep = float(pose["median_reproj_px"])
                        rec["inliers"] = n_inl
                        rec["median_reproj_px"] = round(med_rep, 3)

                        if n_inl >= 12 and med_rep < 3.0:
                            R_rel = pose["R"]
                            t_rel = pose["t"]
                            pts3d_cam0 = pose["pts3d"]  # shape (n_inl, 3) in kf_state cam coords

                            # Relative scale propagation from shared landmarks seen in kf_state
                            inlier_matches = [m for m, keep in zip(matches, inl_mask) if keep]
                            ratios = []
                            R_kf = kf_state["R_wc"]
                            C_kf = kf_state["C_w"]
                            prev_map = kf_state["kp3d_world"]
                            for (i_kp, _, _), x_cur_c0 in zip(inlier_matches, pts3d_cam0):
                                if i_kp in prev_map and x_cur_c0[2] > 0.1:
                                    d_prev = float(np.linalg.norm(prev_map[i_kp] - C_kf))
                                    d_cur = float(np.linalg.norm(x_cur_c0))
                                    if 0.05 < d_cur < 200.0 and d_prev > 0.05:
                                        ratios.append(d_prev / d_cur)
                            step_scale = float(np.clip(np.median(ratios), 0.25, 4.0)) if len(ratios) >= 6 else 1.0

                            C1_in_kf = -step_scale * (R_rel.T @ t_rel)
                            C_new = C_kf + R_kf @ C1_in_kf
                            R_new = R_kf @ R_rel.T
                            R_wc, C_w = R_new, C_new
                            traj.append(C_w.copy())

                            # Lift triangulated inlier points to world coords (bounded for clean cloud)
                            d_c0 = np.linalg.norm(pts3d_cam0, axis=1)
                            keep_cloud = (pts3d_cam0[:, 2] > 0.05) & (d_c0 < 25.0)
                            if np.any(keep_cloud):
                                X_w_good = (R_kf @ (step_scale * pts3d_cam0[keep_cloud]).T).T + C_kf
                                all_map_pts.append(X_w_good)

                            next_kp3d = {}
                            for (_, j_kp, _), x_c0 in zip(inlier_matches, pts3d_cam0):
                                if 0.05 < x_c0[2] and np.linalg.norm(x_c0) < 25.0:
                                    next_kp3d[j_kp] = C_kf + R_kf @ (step_scale * x_c0)

                            rec["rot_step_deg"] = round(rot_angle_deg(R_rel), 3)
                            rec["step_scale"] = round(step_scale, 3)
                            rec["status"] = "accepted"

                            vis_info = {
                                "src0": kf_state["video_frame"],
                                "src1": src_idx,
                                "im0": kf_state["img_u8"],
                                "im1": img_u8,
                                "im": img_u8,
                                "pts0": pts0,
                                "pts1": pts1,
                                "inliers": inl_mask,
                                "n_inliers": n_inl,
                                "med_disp": med_disp,
                            }
                            if best_pair is None or n_inl > best_pair["n_inliers"]:
                                best_pair = vis_info
                            last_track_vis = vis_info

                            # Advance keyframe reference
                            kf_state = {
                                "sample_idx": sample_idx,
                                "video_frame": src_idx,
                                "img_u8": img_u8,
                                "kps": kps,
                                "descs": descs,
                                "R_wc": R_wc.copy(),
                                "C_w": C_w.copy(),
                                "kp3d_world": next_kp3d,
                            }
                        else:
                            rec["status"] = "rejected"
                    except Exception as exc:
                        rec["status"] = f"pose_err:{exc}"

        frame_logs.append(rec)
        print(
            f"[{sample_idx:02d} vid={src_idx:03d} t={rec['time_s']:5.2f}s] "
            f"raw={rec['n_raw']:3d} oct={rec['n_oct']:3d} mat={rec['n_matches']:3d} "
            f"disp={rec['med_disp_px']:5.2f} inl={rec['inliers']:3d} status={rec['status']}",
            flush=True,
        )
        sample_idx += 1
        src_idx += 1

    cap.release()
    elapsed_s = time.time() - t_start

    traj_arr = np.vstack(traj) if traj else np.zeros((0, 3))
    cloud_arr = np.vstack(all_map_pts) if all_map_pts else np.zeros((0, 3))

    accepted = [f for f in frame_logs if f["status"] == "accepted"]
    status_counts: Dict[str, int] = {}
    for f in frame_logs:
        k = f["status"].split(":")[0]
        status_counts[k] = status_counts.get(k, 0) + 1

    total_path_len = float(np.sum(np.linalg.norm(np.diff(traj_arr, axis=0), axis=1))) if len(traj_arr) > 1 else 0.0
    total_rot_deg = sum(f["rot_step_deg"] for f in accepted if f["rot_step_deg"] is not None)

    summary = {
        "video": args.video,
        "orig_dims": [w_orig, h_orig],
        "proc_dims": [rw, rh],
        "fps": round(fps, 3),
        "total_video_frames": total_frames,
        "duration_s": round(total_frames / max(fps, 1e-6), 3),
        "stride": stride,
        "sampled_frames": len(frame_logs),
        "runtime_s": round(elapsed_s, 2),
        "provisional_K": {"fx": K[0, 0], "fy": K[1, 1], "cx": K[0, 2], "cy": K[1, 2], "dist_coeffs": None},
        "status_counts": status_counts,
        "totals": {
            "total_buf_a_bytes": total_buf_a_bytes,
            "total_buf_b_bytes": total_buf_b_bytes,
            "mean_raw_feats": round(float(np.mean([f["n_raw"] for f in frame_logs])), 1) if frame_logs else 0.0,
            "mean_oct_kps": round(float(np.mean([f["n_oct"] for f in frame_logs])), 1) if frame_logs else 0.0,
            "median_matches_non_init": round(float(np.median([f["n_matches"] for f in frame_logs[1:]])), 1) if len(frame_logs) > 1 else 0.0,
            "median_inliers_accepted": round(float(np.median([f["inliers"] for f in accepted])), 1) if accepted else 0.0,
            "median_reproj_px_accepted": round(float(np.median([f["median_reproj_px"] for f in accepted])), 3) if accepted else None,
            "map_points_3d": int(len(cloud_arr)),
            "unscaled_path_length": round(total_path_len, 3),
            "cumulative_rot_deg": round(total_rot_deg, 2),
        },
        "frames": frame_logs,
    }

    sum_path = os.path.join(args.out_dir, "summary.json")
    with open(sum_path, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)

    render_summary_plot(
        args.plot,
        os.path.basename(args.video),
        (w_orig, h_orig),
        (rw, rh),
        K,
        frame_logs,
        best_pair,
        last_track_vis,
        traj_arr,
        cloud_arr,
    )
    if args.artifact_copy:
        shutil.copy2(args.plot, args.artifact_copy)

    print(f"SUMMARY_JSON: {sum_path}")
    print(f"PLOT_PNG: {args.plot}")
    print(f"TOTALS: {json.dumps(summary['totals'])}")
    print(f"STATUS_COUNTS: {json.dumps(status_counts)}")


def main() -> None:
    p = argparse.ArgumentParser(description="Run VslamCihuyy ORB frontend + PS backend on an MP4 video.")
    p.add_argument("--video", default=os.path.join(ROOT, "testVid.mp4"))
    p.add_argument("--max-width", type=int, default=320)
    p.add_argument("--stride", type=int, default=0)
    p.add_argument("--max-frames", type=int, default=50)
    p.add_argument("--out-dir", default=os.path.join(ROOT, "build/testVid_backend"))
    p.add_argument("--plot", default=os.path.join(HOST_DIR, "results", "testVid_backend_result.png"))
    p.add_argument("--artifact-copy", default="")
    run_video(p.parse_args())


if __name__ == "__main__":
    main()
