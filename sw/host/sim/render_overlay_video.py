#!/usr/bin/env python3
"""Render a synced side-by-side + 3D-reprojection overlay comparison video from saved PL RTL results."""

import argparse
import json
import os
import sys
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
HOST_DIR = os.path.normpath(os.path.join(HERE, ".."))
ROOT = os.path.normpath(os.path.join(HERE, "../../.."))
sys.path.insert(0, os.path.join(HOST_DIR, "src"))
sys.path.insert(0, os.path.join(ROOT, "common/model"))

from vslam_cfg import CFG
from orb_records import pack_matcher_job_stream, parse_frame_bin, unpack_matcher_output
from orb_backend import distribute_oct_tree, estimate_pose_and_triangulate, scale_to_level0, undistort_points


def _to_cc(pts: np.ndarray) -> np.ndarray:
    """Convert OpenCV camera-world (X, Y-down, Z-fwd) to Z-up (X, Z, -Y)."""
    if len(pts) == 0:
        return pts
    return np.column_stack([pts[:, 0], pts[:, 2], -pts[:, 1]])


def _close_loop_poses(
    R_poses: List[np.ndarray],
    C_poses: List[np.ndarray],
    dt_steps: List[np.ndarray],
    local_clouds: List[Tuple[int, np.ndarray]],
    lc_info: Dict,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """1-loop SE(3) chordal relaxation matching run_full_system_video._apply_loop_closure."""
    a, b = int(lc_info["a"]), int(lc_info["b"])
    R_ab, t_ab = lc_info["R"], lc_info["t"]
    n = len(R_poses)
    R_target_b = R_poses[a] @ R_ab.T
    E_R = R_poses[b].T @ R_target_b
    omega, _ = cv2.Rodrigues(E_R)
    omega = omega.reshape(3)

    R_closed: List[np.ndarray] = []
    span = float(max(1, b - a))
    for k in range(n):
        if k <= a:
            R_closed.append(R_poses[k].copy())
        elif k <= b:
            dR, _ = cv2.Rodrigues(((k - a) / span) * omega)
            R_closed.append(R_poses[k] @ dR)
        else:
            R_closed.append(R_poses[k] @ E_R)

    C_rot = [C_poses[k].copy() if k <= a else np.zeros(3, dtype=np.float64) for k in range(n)]
    for k in range(max(1, a + 1), n):
        C_rot[k] = C_rot[k - 1] + (R_closed[k - 1] @ dt_steps[k])

    s = np.zeros(n, dtype=np.float64)
    for k in range(a + 1, b + 1):
        s[k] = s[k - 1] + float(np.linalg.norm(C_rot[k] - C_rot[k - 1]))

    nz_steps = [float(np.linalg.norm(dt)) for dt in dt_steps if np.linalg.norm(dt) > 1e-6]
    med_step = float(np.median(nz_steps)) if nz_steps else 1.0
    u_ab = R_closed[a] @ (-R_ab.T @ t_ab)
    delta_C = (C_rot[a] + 0.5 * med_step * u_ab) - C_rot[b]

    C_closed: List[np.ndarray] = []
    for k in range(n):
        if k <= a:
            C_closed.append(C_rot[k].copy())
        elif k <= b:
            w = (s[k] / s[b]) if s[b] > 1e-9 else ((k - a) / span)
            C_closed.append(C_rot[k] + w * delta_C)
        else:
            C_closed.append(C_rot[k] + delta_C)

    closed_pts = [(R_closed[pidx] @ pts.T).T + C_closed[pidx] for pidx, pts in local_clouds if len(pts) > 0]
    cloud_arr = np.vstack(closed_pts) if closed_pts else np.zeros((0, 3), dtype=np.float64)
    return np.asarray(R_closed, dtype=np.float64), np.vstack(C_closed), cloud_arr


def _sample_video_bgr(video_path: str, stride: int, n_frames: int, w: int, h: int) -> List[Optional[np.ndarray]]:
    cap = cv2.VideoCapture(video_path)
    frames: List[Optional[np.ndarray]] = []
    idx = 0
    while cap.isOpened() and len(frames) < n_frames:
        ok, bgr = cap.read()
        if not ok:
            break
        if idx % stride == 0:
            frames.append(cv2.resize(bgr, (w, h), interpolation=cv2.INTER_AREA))
        idx += 1
    cap.release()
    while len(frames) < n_frames:
        frames.append(None)
    return frames


def _solve_and_cache(workdir: str, video_path: str, summary: Dict, npz_path: str) -> Dict[str, np.ndarray]:
    """Solve closed-loop 3D poses + birth-tagged landmarks + inlier flow from saved RTL files."""
    w, h = [int(v) for v in summary["rtl_dims"]]
    stride = int(summary["stride"])
    n_frames = int(summary["sampled_frames"])
    mcfg = summary["matcher_cfg"]
    kcfg = summary["provisional_K"]
    K = np.array([[float(kcfg["fx"]), 0.0, float(kcfg["cx"])],
                  [0.0, float(kcfg["fy"]), float(kcfg["cy"])],
                  [0.0, 0.0, 1.0]], dtype=np.float64)
    use_lc = int(summary.get("rtl_mat_lc_pairs", 0)) > 0
    imgs_bgr = _sample_video_bgr(video_path, stride, n_frames, w, h)

    parsed: List[Dict] = []
    for f_idx in range(n_frames):
        pkt = parse_frame_bin(os.path.join(workdir, f"frame_{f_idx:04d}_rtl.bin"))
        kps, descs = distribute_oct_tree(pkt.keypoints, pkt.descriptors, w, h, CFG.BACKEND_MAX_FEATURES)
        kps = scale_to_level0(kps, scale_factor=CFG.PYR_SCALE_FACTOR)
        pts = np.array([[kp["x_l0"], kp["y_l0"]] for kp in kps], dtype=np.float64) if kps else np.zeros((0, 2))
        und = undistort_points(pts, K, dist_coeffs=None)
        for kp, uv in zip(kps, und):
            kp["x_u"], kp["y_u"] = float(uv[0]), float(uv[1])
        parsed.append({"kps": kps, "descs": descs})

    n_odom = max(0, n_frames - 1)
    pair_specs: List[Tuple[str, int, int, Dict]] = []
    for p_idx in range(n_odom):
        fa, fb = parsed[p_idx], parsed[p_idx + 1]
        job = pack_matcher_job_stream(
            fa["kps"], fa["descs"], fb["kps"], fb["descs"], w, h,
            ratio=float(mcfg["ratio"]), win_r=CFG.MATCH_WIN_R, th_dist=int(mcfg["th_dist"]),
            one_to_one=True, check_orient=True, use_window=True, same_level_only=bool(mcfg["same_level_only"]),
        )
        pair_specs.append(("odom", p_idx, p_idx + 1, job))
    if use_lc and n_frames >= 12:
        for b in range(max(4, n_frames - 6), n_frames):
            for a in range(0, min(4, n_frames - 8)):
                fa, fb = parsed[a], parsed[b]
                job = pack_matcher_job_stream(
                    fa["kps"], fa["descs"], fb["kps"], fb["descs"], w, h,
                    ratio=float(mcfg["ratio"]), win_r=CFG.MATCH_WIN_R, th_dist=int(mcfg["th_dist"]),
                    one_to_one=True, check_orient=True, use_window=False, same_level_only=bool(mcfg["same_level_only"]),
                )
                pair_specs.append(("lc", a, b, job))

    R_wc, C_w = np.eye(3, dtype=np.float64), np.zeros(3, dtype=np.float64)
    R_poses, C_poses, dt_steps = [R_wc.copy()], [C_w.copy()], [np.zeros(3, dtype=np.float64)]
    local_clouds: List[Tuple[int, np.ndarray]] = []
    local_colors, birth_chunks = [], []
    prev_kp3d_world: Dict[int, np.ndarray] = {}
    best_lc: Optional[Dict] = None
    flow_p0_list, flow_p1_list = [], []
    flow_offsets = [0]

    for p_idx, (kind, idx_a, idx_b, job) in enumerate(pair_specs):
        f0, f1 = parsed[idx_a], parsed[idx_b]
        with open(os.path.join(workdir, f"pair_{p_idx:04d}_rtl_match.hex"), encoding="utf-8") as fr:
            raw_words = [int(line.strip(), 16) for line in fr if line.strip()]
        rtl_dec = unpack_matcher_output(raw_words)
        smap = job["sorted_train_indices"]
        matches = [(smap[tr], qi, dist) for qi, (tr, dist) in enumerate(rtl_dec) if tr >= 0]

        if kind == "lc":
            if len(matches) >= 12:
                pts0 = np.array([[f0["kps"][i]["x_u"], f0["kps"][i]["y_u"]] for i, _, _ in matches])
                pts1 = np.array([[f1["kps"][j]["x_u"], f1["kps"][j]["y_u"]] for _, j, _ in matches])
                try:
                    pose = estimate_pose_and_triangulate(pts0, pts1, K, ransac_iters=CFG.RANSAC_ITERS, thresh_px=CFG.RANSAC_THRESH_PX)
                    n_inl = int(pose["inliers"].sum())
                    if n_inl >= 18 and float(pose["median_reproj_px"]) < 1.5 and (best_lc is None or n_inl > best_lc["n_inliers"]):
                        best_lc = {"a": idx_a, "b": idx_b, "n_inliers": n_inl, "R": pose["R"], "t": pose["t"]}
                except Exception:
                    pass
            continue

        dt_step = np.zeros(3, dtype=np.float64)
        accepted = False
        kf0_pts, kf1_pts = np.zeros((0, 2), dtype=np.float32), np.zeros((0, 2), dtype=np.float32)
        if len(matches) >= 12:
            pts0 = np.array([[f0["kps"][i]["x_u"], f0["kps"][i]["y_u"]] for i, _, _ in matches])
            pts1 = np.array([[f1["kps"][j]["x_u"], f1["kps"][j]["y_u"]] for _, j, _ in matches])
            if float(np.median(np.linalg.norm(pts1 - pts0, axis=1))) >= float(mcfg["min_disp"]):
                try:
                    pose = estimate_pose_and_triangulate(pts0, pts1, K, ransac_iters=CFG.RANSAC_ITERS, thresh_px=CFG.RANSAC_THRESH_PX)
                    inl_mask = pose["inliers"]
                    if int(inl_mask.sum()) >= 10 and float(pose["median_reproj_px"]) < 3.0:
                        R_rel, t_rel, pts3d_cam0 = pose["R"], pose["t"], pose["pts3d"]
                        inl_m = [m for m, keep in zip(matches, inl_mask) if keep]
                        kf0_pts = pts0[inl_mask].astype(np.float32)
                        kf1_pts = pts1[inl_mask].astype(np.float32)
                        ratios = []
                        for (i_kp, _, _), x_c in zip(inl_m, pts3d_cam0):
                            if i_kp in prev_kp3d_world and x_c[2] > 0.1:
                                d_p, d_c = float(np.linalg.norm(prev_kp3d_world[i_kp] - C_w)), float(np.linalg.norm(x_c))
                                if 0.05 < d_c < 200.0 and d_p > 0.05:
                                    ratios.append(d_p / d_c)
                        step_scale = float(np.clip(np.median(ratios), 0.25, 4.0)) if len(ratios) >= 5 else 1.0
                        C_prev, R_prev = C_w.copy(), R_wc.copy()
                        dt_step = -step_scale * (R_rel.T @ t_rel)
                        C_w = C_prev + (R_prev @ dt_step)
                        R_wc = R_prev @ R_rel.T

                        keep_c = (pts3d_cam0[:, 2] > 0.05) & (np.linalg.norm(pts3d_cam0, axis=1) < 25.0)
                        if np.any(keep_c):
                            local_clouds.append((idx_a, step_scale * pts3d_cam0[keep_c]))
                            bgr_im = imgs_bgr[idx_a]
                            cols = []
                            for m_rec, keep in zip(inl_m, keep_c):
                                if keep:
                                    if bgr_im is None:
                                        cols.append([255, 200, 120])
                                    else:
                                        kp = f0["kps"][m_rec[0]]
                                        px = int(np.clip(round(kp["x_l0"]), 0, w - 1))
                                        py = int(np.clip(round(kp["y_l0"]), 0, h - 1))
                                        cols.append(bgr_im[py, px].tolist())
                            local_colors.append(np.array(cols, dtype=np.uint8))
                            birth_chunks.append(np.full(len(cols), idx_a, dtype=np.int32))

                        prev_kp3d_world = {
                            j_kp: C_prev + R_prev @ (step_scale * x_c0)
                            for (_, j_kp, _), x_c0 in zip(inl_m, pts3d_cam0)
                            if 0.05 < x_c0[2] and np.linalg.norm(x_c0) < 25.0
                        }
                        accepted = True
                except Exception:
                    pass
        if not accepted:
            prev_kp3d_world = {}
        flow_p0_list.append(kf0_pts)
        flow_p1_list.append(kf1_pts)
        flow_offsets.append(flow_offsets[-1] + len(kf0_pts))
        R_poses.append(R_wc.copy())
        C_poses.append(C_w.copy())
        dt_steps.append(dt_step)

    if best_lc is not None:
        R_closed, C_closed, cloud_xyz = _close_loop_poses(R_poses, C_poses, dt_steps, local_clouds, best_lc)
        lc_pair = np.array([best_lc["a"], best_lc["b"]], dtype=np.int32)
    else:
        R_closed = np.asarray(R_poses, dtype=np.float64)
        C_closed = np.vstack(C_poses)
        raw_pts = [(R_poses[pidx] @ pts.T).T + C_poses[pidx] for pidx, pts in local_clouds if len(pts) > 0]
        cloud_xyz = np.vstack(raw_pts) if raw_pts else np.zeros((0, 3), dtype=np.float64)
        lc_pair = np.array([-1, -1], dtype=np.int32)

    data = {
        "R_closed": R_closed,
        "C_closed": C_closed,
        "cloud_xyz": cloud_xyz,
        "cloud_bgr": np.vstack(local_colors) if local_colors else np.zeros((0, 3), dtype=np.uint8),
        "cloud_birth_k": np.concatenate(birth_chunks) if birth_chunks else np.zeros((0,), dtype=np.int32),
        "lc_pair": lc_pair,
        "kf_pts0": np.vstack(flow_p0_list) if flow_p0_list else np.zeros((0, 2), dtype=np.float32),
        "kf_pts1": np.vstack(flow_p1_list) if flow_p1_list else np.zeros((0, 2), dtype=np.float32),
        "kf_offsets": np.asarray(flow_offsets, dtype=np.int32),
    }
    np.savez_compressed(npz_path, **data)
    return data


def _proj_3d_panel(pts_cc: np.ndarray, center: np.ndarray, yaw: float, pitch: float, dist: float, w: int, h: int) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Project Z-up 3D points into panel pixel coords + depth mask."""
    cyw, syw = np.cos(yaw), np.sin(yaw)
    cpt, spt = np.cos(pitch), np.sin(pitch)
    r_v = np.array([cyw, syw, 0.0])
    f_v = np.array([-cpt * syw, cpt * cyw, -spt])
    u_v = np.array([spt * syw, -spt * cyw, cpt])
    d = pts_cc - center
    xc = d @ r_v
    yc = d @ u_v
    zc = d @ f_v + dist
    focal = min(w, h) * 0.90
    valid = zc > 0.15
    inv = np.where(valid, focal / np.maximum(zc, 0.15), 0.0)
    px = w * 0.5 + xc * inv
    py = h * 0.5 - yc * inv
    return px, py, zc


def _depth_bgr(z: float, z_lo: float = 0.8, z_hi: float = 12.0) -> Tuple[int, int, int]:
    """Near=warm orange/yellow -> mid=green -> far=cyan in BGR."""
    t = float(np.clip((z - z_lo) / max(1e-6, z_hi - z_lo), 0.0, 1.0))
    if t < 0.5:
        u = t * 2.0
        r, g, b = 255, int(110 + 145 * u), int(30 + 60 * u)
    else:
        u = (t - 0.5) * 2.0
        r, g, b = int(255 * (1.0 - u) + 60 * u), int(255 - 35 * u), int(90 + 165 * u)
    return (b, g, r)


def _traj_bgr(idx: int, total: int) -> Tuple[int, int, int]:
    u = idx / max(1, total - 1)
    r = int(np.clip(40 + 215 * min(1.0, 2.0 * u), 0, 255))
    g = int(np.clip(255 - 185 * max(0.0, 2.0 * u - 1.0) - 35 * min(1.0, 2.0 * u), 0, 255))
    b = int(np.clip(110 * max(0.0, 1.0 - 2.0 * u) + 40, 0, 255))
    return (b, g, r)


def _render_left_video(
    bgr: np.ndarray, vf: int, total_vf: int, k0: int, n_frames: int, time_s: float,
    C_cur: np.ndarray, R_cur: np.ndarray, K: np.ndarray, rtl_dims: Tuple[int, int],
    cloud_xyz: np.ndarray, cloud_birth: np.ndarray, pts0: np.ndarray, pts1: np.ndarray,
    flog: Dict, lw: int, lh: int,
) -> np.ndarray:
    panel = cv2.resize(bgr, (lw, lh), interpolation=cv2.INTER_AREA)
    rw, rh = rtl_dims
    sx, sy = lw / float(rw), lh / float(rh)

    # Current keyframe inlier ORB flow lines
    for p0, p1 in zip(pts0, pts1):
        cv2.line(panel, (int(round(p0[0] * sx)), int(round(p0[1] * sy))),
                 (int(round(p1[0] * sx)), int(round(p1[1] * sy))), (60, 220, 100), 1, cv2.LINE_AA)

    # Reproject accumulated 3D landmarks into current interpolated camera pose
    n_reproj = 0
    mask_acc = cloud_birth <= k0
    if np.any(mask_acc):
        pts_acc = cloud_xyz[mask_acc]
        b_acc = cloud_birth[mask_acc]
        Xc = (R_cur.T @ (pts_acc - C_cur).T).T
        z_ok = (Xc[:, 2] > 0.2) & (Xc[:, 2] < 18.0)
        if np.any(z_ok):
            Xc = Xc[z_ok]
            b_acc = b_acc[z_ok]
            u = K[0, 0] * (Xc[:, 0] / Xc[:, 2]) + K[0, 2]
            v = K[1, 1] * (Xc[:, 1] / Xc[:, 2]) + K[1, 2]
            in_img = (u >= 0) & (u < rw) & (v >= 0) & (v < rh)
            u, v, zc, b_acc = u[in_img], v[in_img], Xc[in_img, 2], b_acc[in_img]
            order = np.argsort(-zc)
            n_reproj = len(order)
            for idx in order:
                px, py = int(round(u[idx] * sx)), int(round(v[idx] * sy))
                is_new = b_acc[idx] >= max(0, k0 - 1)
                rad = 4 if is_new else 3
                col = _depth_bgr(float(zc[idx]))
                cv2.circle(panel, (px, py), rad + 1, (15, 15, 15), -1, cv2.LINE_AA)
                cv2.circle(panel, (px, py), rad, col, -1, cv2.LINE_AA)

    # Top & bottom translucent HUD bars
    ov = panel.copy()
    cv2.rectangle(ov, (0, 0), (lw, 58), (15, 20, 28), -1)
    cv2.rectangle(ov, (0, lh - 30), (lw, lh), (15, 20, 28), -1)
    panel = cv2.addWeighted(ov, 0.72, panel, 0.28, 0)

    cv2.putText(panel, f"Video Frame {vf}/{total_vf - 1} (KF {k0}/{n_frames - 1})  t={time_s:.1f}s",
                (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (240, 245, 250), 1, cv2.LINE_AA)
    rep_str = "-" if flog["median_reproj_px"] is None else f"{flog['median_reproj_px']:.2f}px"
    cv2.putText(panel, f"RTL Feats:{flog['rtl_raw']}  Mat:{flog['rtl_matches']}  Inl:{flog['inliers']}  Reproj3D:{n_reproj}  Err:{rep_str}",
                (10, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (120, 235, 190), 1, cv2.LINE_AA)
    cv2.putText(panel, "3D Map Reproj Depth: Near", (10, lh - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (110, 140, 255), 1, cv2.LINE_AA)
    for bi in range(12):
        x0 = 205 + bi * 12
        cv2.rectangle(panel, (x0, lh - 18), (x0 + 11, lh - 8), _depth_bgr(0.8 + bi * 1.0), -1)
    cv2.putText(panel, "Far", (354, lh - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 220, 80), 1, cv2.LINE_AA)
    return panel


def _render_3d_panel(
    k0: int, C_cur: np.ndarray, R_cur: np.ndarray,
    traj_cc: np.ndarray, cloud_cc: np.ndarray, cloud_bgr: np.ndarray, cloud_birth: np.ndarray,
    lc_pair: np.ndarray, center: np.ndarray, radius: float, pw: int, ph: int,
) -> np.ndarray:
    canvas = np.full((ph, pw, 3), (23, 17, 13), dtype=np.uint8)
    yaw, pitch, dist = -0.68, 0.52, radius * 2.15

    # Floor grid at z = center[2]
    step = float(10 ** np.floor(np.log10(max(1.0, radius)))) * 0.5
    ext = step * 8
    g_pts = []
    for i in range(-8, 9):
        k = i * step
        g_pts.extend([[center[0] + k, center[1] - ext, center[2]], [center[0] + k, center[1] + ext, center[2]],
                      [center[0] - ext, center[1] + k, center[2]], [center[0] + ext, center[1] + k, center[2]]])
    g_px, g_py, g_z = _proj_3d_panel(np.array(g_pts), center, yaw, pitch, dist, pw, ph)
    for i in range(0, len(g_px), 2):
        if g_z[i] > 0.2 and g_z[i + 1] > 0.2:
            cv2.line(canvas, (int(g_px[i]), int(g_py[i])), (int(g_px[i + 1]), int(g_py[i + 1])), (42, 36, 30), 1, cv2.LINE_AA)

    # Full loop ghost trajectory
    t_px, t_py, t_z = _proj_3d_panel(traj_cc, center, yaw, pitch, dist, pw, ph)
    for i in range(len(traj_cc) - 1):
        if t_z[i] > 0.2 and t_z[i + 1] > 0.2:
            cv2.line(canvas, (int(t_px[i]), int(t_py[i])), (int(t_px[i + 1]), int(t_py[i + 1])), (65, 60, 55), 1, cv2.LINE_AA)

    # Accumulated 3D map points (painter depth sorted)
    acc = cloud_birth <= k0
    n_acc = int(acc.sum())
    if n_acc > 0:
        pts_a, bgr_a, ba = cloud_cc[acc], cloud_bgr[acc], cloud_birth[acc]
        px, py, pz = _proj_3d_panel(pts_a, center, yaw, pitch, dist, pw, ph)
        vis = (pz > 0.2) & (px >= -5) & (px < pw + 5) & (py >= -5) & (py < ph + 5)
        idxs = np.where(vis)[0]
        idxs = idxs[np.argsort(-pz[idxs])]
        for idx in idxs:
            is_new = ba[idx] >= max(0, k0 - 1)
            col = (255, 225, 70) if is_new else (int(bgr_a[idx, 0]), int(bgr_a[idx, 1]), int(bgr_a[idx, 2]))
            cv2.circle(canvas, (int(px[idx]), int(py[idx])), 2 if is_new else 1, col, -1)

    # Active trajectory up to k0 + current interpolated pose
    cur_cc = _to_cc(C_cur.reshape(1, 3))[0]
    act_cc = np.vstack([traj_cc[: k0 + 1], cur_cc.reshape(1, 3)])
    a_px, a_py, a_z = _proj_3d_panel(act_cc, center, yaw, pitch, dist, pw, ph)
    for i in range(len(act_cc) - 1):
        if a_z[i] > 0.2 and a_z[i + 1] > 0.2:
            cv2.line(canvas, (int(a_px[i]), int(a_py[i])), (int(a_px[i + 1]), int(a_py[i + 1])),
                     _traj_bgr(i, len(traj_cc)), 2, cv2.LINE_AA)

    # Loop-closure edge once closed frame reached
    lc_ok = lc_pair[0] >= 0 and k0 >= int(lc_pair[1]) - 1
    if lc_ok:
        a_i, b_i = int(lc_pair[0]), int(lc_pair[1])
        if t_z[a_i] > 0.2 and t_z[b_i] > 0.2:
            cv2.line(canvas, (int(t_px[a_i]), int(t_py[a_i])), (int(t_px[b_i]), int(t_py[b_i])), (230, 90, 240), 2, cv2.LINE_AA)

    # Live 3D camera frustum pyramid (scale relative to scene radius)
    fs = max(0.35, radius * 0.085)
    corners_cam = np.array([[0.0, 0.0, 0.0], [-fs * 0.65, -fs * 0.85, fs * 1.35],
                            [fs * 0.65, -fs * 0.85, fs * 1.35], [fs * 0.65, fs * 0.85, fs * 1.35],
                            [-fs * 0.65, fs * 0.85, fs * 1.35]])
    corners_w = (R_cur @ corners_cam.T).T + C_cur
    f_px, f_py, f_z = _proj_3d_panel(_to_cc(corners_w), center, yaw, pitch, dist, pw, ph)
    edges = [(0, 1), (0, 2), (0, 3), (0, 4), (1, 2), (2, 3), (3, 4), (4, 1)]
    for u_i, v_i in edges:
        if f_z[u_i] > 0.15 and f_z[v_i] > 0.15:
            cv2.line(canvas, (int(f_px[u_i]), int(f_py[u_i])), (int(f_px[v_i]), int(f_py[v_i])), (255, 255, 255), 2, cv2.LINE_AA)
    if f_z[0] > 0.15:
        cv2.circle(canvas, (int(f_px[0]), int(f_py[0])), 4, (80, 90, 255), -1, cv2.LINE_AA)

    cv2.putText(canvas, f"LIVE 3D SPARSE MAP + CAMERA FRUSTUM (Z-up) | Accum Map Pts: {n_acc}/{len(cloud_cc)}",
                (14, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (235, 215, 110), 1, cv2.LINE_AA)
    if lc_ok:
        cv2.putText(canvas, f"LOOP CLOSURE VERIFIED (KF {int(lc_pair[0])}<->{int(lc_pair[1])})",
                    (14, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (230, 110, 250), 1, cv2.LINE_AA)
    return canvas


def _render_topdown_panel(
    k0: int, C_cur: np.ndarray, R_cur: np.ndarray,
    traj_cc: np.ndarray, cloud_cc: np.ndarray, cloud_birth: np.ndarray,
    lc_pair: np.ndarray, pw: int, ph: int,
) -> np.ndarray:
    canvas = np.full((ph, pw, 3), (18, 15, 12), dtype=np.uint8)
    focus = traj_cc if len(traj_cc) > 0 else cloud_cc
    lo = np.percentile(focus[:, :2], 0, axis=0)
    hi = np.percentile(focus[:, :2], 100, axis=0)
    pad = max(1.5, float(np.max(hi - lo)) * 0.35)
    cx_w, cy_w = float((lo[0] + hi[0]) * 0.5), float((lo[1] + hi[1]) * 0.5)
    span_x = max(4.0, float(hi[0] - lo[0]) + 2.0 * pad)
    span_y = max(4.0, float(hi[1] - lo[1]) + 2.0 * pad)
    scale = min((pw - 60) / span_x, (ph - 45) / span_y)

    def _to_px(xy: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        return (pw * 0.5 + (xy[:, 0] - cx_w) * scale, ph * 0.55 - (xy[:, 1] - cy_w) * scale)

    # Accumulated map points (top-down X-Y Z-up, equal to OpenCV X-Z)
    acc = cloud_birth <= k0
    if np.any(acc):
        mx, my = _to_px(cloud_cc[acc, :2])
        ba = cloud_birth[acc]
        ok = (mx >= 0) & (mx < pw) & (my >= 0) & (my < ph)
        for px, py, b_val in zip(mx[ok], my[ok], ba[ok]):
            col = (240, 225, 80) if b_val >= max(0, k0 - 1) else (130, 100, 45)
            canvas[int(py), int(px)] = col

    # Ghost loop & active trajectory
    tx, ty = _to_px(traj_cc[:, :2])
    for i in range(len(traj_cc) - 1):
        cv2.line(canvas, (int(tx[i]), int(ty[i])), (int(tx[i + 1]), int(ty[i + 1])), (65, 65, 65), 1, cv2.LINE_AA)
    cur_cc = _to_cc(C_cur.reshape(1, 3))[0]
    act_xy = np.vstack([traj_cc[: k0 + 1, :2], cur_cc[:2]])
    ax, ay = _to_px(act_xy)
    for i in range(len(act_xy) - 1):
        cv2.line(canvas, (int(ax[i]), int(ay[i])), (int(ax[i + 1]), int(ay[i + 1])), _traj_bgr(i, len(traj_cc)), 2, cv2.LINE_AA)

    if lc_pair[0] >= 0 and k0 >= int(lc_pair[1]) - 1:
        a_i, b_i = int(lc_pair[0]), int(lc_pair[1])
        cv2.line(canvas, (int(tx[a_i]), int(ty[a_i])), (int(tx[b_i]), int(ty[b_i])), (230, 90, 240), 2, cv2.LINE_AA)

    # Start dot + live camera heading arrow
    cv2.circle(canvas, (int(tx[0]), int(ty[0])), 5, (60, 240, 120), -1, cv2.LINE_AA)
    fwd_cc = _to_cc((R_cur @ np.array([[0.0, 0.0, 1.0]]).T).T)[0]
    p_cur = (int(ax[-1]), int(ay[-1]))
    p_tip = (int(ax[-1] + fwd_cc[0] * 18), int(ay[-1] - fwd_cc[1] * 18))
    cv2.arrowedLine(canvas, p_cur, p_tip, (255, 255, 255), 2, cv2.LINE_AA, tipLength=0.35)
    cv2.circle(canvas, p_cur, 4, (80, 90, 255), -1, cv2.LINE_AA)

    pct = int(round(100.0 * k0 / max(1, len(traj_cc) - 1)))
    cv2.putText(canvas, f"BIRD'S-EYE TRAJECTORY (Top View) | Progress: {pct}%",
                (14, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (180, 235, 195), 1, cv2.LINE_AA)
    return canvas


def main() -> None:
    ap = argparse.ArgumentParser(description="Overlay raw video with 3D VSLAM map comparison.")
    ap.add_argument("--workdir", default="build/testVid_full_v2")
    ap.add_argument("--video", default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--preview", default=None)
    ap.add_argument("--video-step", type=int, default=2)
    ap.add_argument("--recompute", action="store_true")
    args = ap.parse_args()

    workdir = args.workdir if os.path.isabs(args.workdir) else os.path.join(ROOT, args.workdir)
    out_mp4 = os.path.join(workdir, "vslam_overlay_comparison.mp4") if args.out is None else (args.out if os.path.isabs(args.out) else os.path.join(ROOT, args.out))
    out_prev = os.path.join(workdir, "vslam_overlay_preview.png") if args.preview is None else (args.preview if os.path.isabs(args.preview) else os.path.join(ROOT, args.preview))

    # Fail fast on sandbox write restriction before doing RANSAC
    chk_path = os.path.join(os.path.dirname(out_mp4), ".write_check")
    os.makedirs(os.path.dirname(out_mp4), exist_ok=True)
    with open(chk_path, "w", encoding="utf-8") as fw:
        fw.write("ok")
    os.remove(chk_path)

    with open(os.path.join(workdir, "summary.json"), encoding="utf-8") as fs:
        summary = json.load(fs)
    vid_arg = args.video if args.video is not None else summary["video"]
    vid_path = vid_arg if os.path.isabs(vid_arg) else os.path.join(ROOT, vid_arg)

    npz_path = os.path.join(workdir, "poses_3d.npz")
    if os.path.exists(npz_path) and not args.recompute:
        with np.load(npz_path, allow_pickle=False) as d:
            cache = {k: d[k] for k in d.files}
    else:
        cache = _solve_and_cache(workdir, vid_path, summary, npz_path)

    R_closed, C_closed = cache["R_closed"], cache["C_closed"]
    cloud_xyz, cloud_bgr, cloud_birth = cache["cloud_xyz"], cache["cloud_bgr"], cache["cloud_birth_k"]
    lc_pair = cache["lc_pair"]
    kf_pts0, kf_pts1, kf_offsets = cache["kf_pts0"], cache["kf_pts1"], cache["kf_offsets"]

    traj_cc = _to_cc(C_closed)
    cloud_cc = _to_cc(cloud_xyz)
    center = np.median(traj_cc, axis=0) if len(traj_cc) else np.zeros(3)
    all_cc = np.vstack([cloud_cc, traj_cc]) if len(cloud_cc) else traj_cc
    radius = max(1.0, float(np.percentile(np.linalg.norm(all_cc - center, axis=1), 90)))

    kcfg = summary["provisional_K"]
    K = np.array([[float(kcfg["fx"]), 0.0, float(kcfg["cx"])],
                  [0.0, float(kcfg["fy"]), float(kcfg["cy"])],
                  [0.0, 0.0, 1.0]], dtype=np.float64)
    rw, rh = [int(v) for v in summary["rtl_dims"]]
    stride = int(summary["stride"])
    n_frames = int(summary["sampled_frames"])
    frame_logs = summary["frames"]

    cap = cv2.VideoCapture(vid_path)
    fps = float(cap.get(cv2.CAP_PROP_FPS)) or float(summary["fps"])
    total_vf = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) or int(summary["total_video_frames"])
    step = max(1, int(args.video_step))
    out_fps = fps / float(step)

    is_landscape = rw > rh
    cw, ch = (1280, 800) if is_landscape else (1250, 800)
    writer = cv2.VideoWriter(out_mp4, cv2.VideoWriter_fourcc(*"mp4v"), out_fps, (cw, ch))
    if not writer.isOpened():
        raise RuntimeError(f"Failed to open VideoWriter: {out_mp4}")

    preview_targets = [0, int(total_vf * 0.28), int(total_vf * 0.62), max(0, total_vf - step)]
    preview_snaps: Dict[int, np.ndarray] = {}

    vf = 0
    written = 0
    while cap.isOpened():
        ok, bgr = cap.read()
        if not ok:
            break
        if vf % step == 0:
            kf_f = min(vf / float(stride), float(n_frames - 1))
            k0 = int(kf_f)
            k1 = min(k0 + 1, n_frames - 1)
            alpha = kf_f - k0
            C_cur = (1.0 - alpha) * C_closed[k0] + alpha * C_closed[k1]
            w_vec, _ = cv2.Rodrigues(R_closed[k0].T @ R_closed[k1])
            dR, _ = cv2.Rodrigues(alpha * w_vec)
            R_cur = R_closed[k0] @ dR

            p_idx = min(k0, len(kf_offsets) - 2)
            s0, s1 = int(kf_offsets[p_idx]), int(kf_offsets[p_idx + 1])
            flog = frame_logs[min(k0 + 1, len(frame_logs) - 1)]
            frame_out = np.zeros((ch, cw, 3), dtype=np.uint8)
            if is_landscape:
                vid_p = _render_left_video(bgr, vf, total_vf, k0, n_frames, vf / max(fps, 1e-6),
                                           C_cur, R_cur, K, (rw, rh), cloud_xyz, cloud_birth,
                                           kf_pts0[s0:s1], kf_pts1[s0:s1], flog, 640, 360)
                td_p = _render_topdown_panel(k0, C_cur, R_cur, traj_cc, cloud_cc, cloud_birth, lc_pair, 640, 440)
                m3_p = _render_3d_panel(k0, C_cur, R_cur, traj_cc, cloud_cc, cloud_bgr, cloud_birth, lc_pair, center, radius, 640, 800)
                frame_out[:360, :640] = vid_p
                frame_out[360:, :640] = td_p
                frame_out[:, 640:] = m3_p
            else:
                left = _render_left_video(bgr, vf, total_vf, k0, n_frames, vf / max(fps, 1e-6),
                                          C_cur, R_cur, K, (rw, rh), cloud_xyz, cloud_birth,
                                          kf_pts0[s0:s1], kf_pts1[s0:s1], flog, 450, 800)
                top_r = _render_3d_panel(k0, C_cur, R_cur, traj_cc, cloud_cc, cloud_bgr, cloud_birth, lc_pair, center, radius, 800, 520)
                bot_r = _render_topdown_panel(k0, C_cur, R_cur, traj_cc, cloud_cc, cloud_birth, lc_pair, 800, 280)
                frame_out[:, :450] = left
                frame_out[:520, 450:] = top_r
                frame_out[520:, 450:] = bot_r
            writer.write(frame_out)
            written += 1

            for ti, tgt in enumerate(preview_targets):
                if ti not in preview_snaps and vf >= tgt:
                    preview_snaps[ti] = frame_out.copy()
        vf += 1

    cap.release()
    writer.release()

    # Save 2x2 verification contact sheet
    tw = cw // 2
    tiles = [cv2.resize(preview_snaps.get(i, np.zeros((ch, cw, 3), dtype=np.uint8)), (tw, 400), interpolation=cv2.INTER_AREA) for i in range(4)]
    sheet = np.vstack([np.hstack([tiles[0], tiles[1]]), np.hstack([tiles[2], tiles[3]])])
    cv2.imwrite(out_prev, sheet)

    print(f"OVERLAY_VIDEO: PASS frames={written} fps={out_fps:.2f} map_pts={len(cloud_xyz)} -> {out_mp4}")
    print(f"PREVIEW_SHEET: {out_prev}")


if __name__ == "__main__":
    main()
