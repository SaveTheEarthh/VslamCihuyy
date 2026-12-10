#!/usr/bin/env python3
"""KR260 live/offline PS VSLAM runner using the pluggable Layer-1 `VslamFpgaDriver`.

Works identically with:
  - `--backend mock` : Local bit-exact software emulation on a dev PC (no FPGA needed)
  - `--backend pynq` : Kria KR260 Ubuntu + Kria-PYNQ (`--bit local_assets/vslam.bit`)
  - `--backend uio`  : Kria KR260 Ubuntu + `xmutil loadapp` (`/dev/uio*` + `/dev/udmabuf0`)

Supports three input sources:
  - `--video <path.mp4>` : Recorded video file (e.g. dummy.mp4)
  - `--frames <dir>`     : Directory of sorted `.png`/`.jpg`/`.pgm` images
  - `--camera <index>`   : Live USB 3.0 UVC camera on KR260 (`cv2.VideoCapture`)

Exports optional JSON trajectory/timings (`--out-json`), TUM trajectory (`--out-traj`),
3D colored point cloud (`--out-ply`), and annotated overlay video (`--out-video`).
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import re
import sys
import time
from typing import Callable, Dict, Iterator, List, Optional, Tuple

import cv2
import numpy as np

_SRC_DIR = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.normpath(os.path.join(_SRC_DIR, "../../.."))
for _p in (_SRC_DIR, os.path.join(_ROOT, "common/model")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from vslam_cfg import CFG
from orb_records import pack_matcher_job_stream
from orb_backend import (
    distribute_oct_tree,
    estimate_pose_and_triangulate,
    estimate_pose_and_triangulate_cv2,
    scale_to_level0,
    undistort_points,
)
from vslam_fpga_driver import VslamFpgaDriver, create_driver


def _rot_to_quat_xyzw(R: np.ndarray) -> Tuple[float, float, float, float]:
    """Convert 3x3 rotation matrix to unit quaternion `(qx, qy, qz, qw)`."""
    tr = float(R[0, 0] + R[1, 1] + R[2, 2])
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(max(1e-12, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) * 2.0
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(max(1e-12, 1.0 + R[1, 1] - R[0, 0] - R[2, 2])) * 2.0
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(max(1e-12, 1.0 + R[2, 2] - R[0, 0] - R[1, 1])) * 2.0
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm > 0.0:
        qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    return qx, qy, qz, qw


def _parse_frame_timestamp_ns(path: str, raw_idx: int) -> int:
    """Parse TUM filename timestamp `<sec>.<frac>.png` to integer ns, or fallback."""
    stem = os.path.splitext(os.path.basename(path))[0]
    m = re.fullmatch(r"(\d+)\.(\d+)", stem)
    if m:
        sec = int(m.group(1))
        frac = (m.group(2) + "000000000")[:9]
        return sec * 1_000_000_000 + int(frac)
    return int(raw_idx * 50_000_000)


def _write_tum_trajectory(path: str, records: List[Dict]) -> None:
    """Write TUM-format trajectory (`timestamp_s tx ty tz qx qy qz qw`)."""
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("# timestamp_s tx ty tz qx qy qz qw\n")
        for r in records:
            ts_ns = int(r["timestamp_ns"])
            sec, rem_ns = divmod(ts_ns, 1_000_000_000)
            usec = (rem_ns + 500) // 1000
            if usec >= 1_000_000:
                sec += 1
                usec -= 1_000_000
            tx, ty, tz = r["t_wc"]
            qx, qy, qz, qw = _rot_to_quat_xyzw(np.asarray(r["R_wc"], dtype=np.float64))
            fh.write(f"{sec}.{usec:06d} {tx:.6f} {ty:.6f} {tz:.6f} {qx:.6f} {qy:.6f} {qz:.6f} {qw:.6f}\n")


def _write_ply_xyzrgb(path: str, xyz: np.ndarray, rgb: np.ndarray, raw_cv_axes: bool = False) -> None:
    """Write ASCII PLY point cloud with XYZ floats and uint8 RGB colors."""
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    pts = np.asarray(xyz, dtype=np.float64).reshape(-1, 3) if len(xyz) else np.zeros((0, 3), dtype=np.float64)
    cols = np.asarray(rgb, dtype=np.uint8).reshape(-1, 3) if len(rgb) else np.zeros((0, 3), dtype=np.uint8)
    if not raw_cv_axes and len(pts) > 0:
        pts = np.column_stack([pts[:, 0], pts[:, 2], -pts[:, 1]])
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(
            "ply\n"
            "format ascii 1.0\n"
            f"element vertex {len(pts)}\n"
            "property float x\n"
            "property float y\n"
            "property float z\n"
            "property uchar red\n"
            "property uchar green\n"
            "property uchar blue\n"
            "end_header\n"
        )
        for (x, y, z), (r, g, b) in zip(pts, cols):
            fh.write(f"{x:.6f} {y:.6f} {z:.6f} {int(r)} {int(g)} {int(b)}\n")


def _render_overlay_frame(
    bgr: np.ndarray,
    kps: List[Dict],
    prev_kps: Optional[List[Dict]],
    inlier_pairs: List[Tuple[int, int]],
    traj_xz: List[Tuple[float, float]],
    stats_line: str,
    panel_w: int = 320,
) -> np.ndarray:
    """Compose left image overlay (keypoints + inlier tracks + HUD) and right XZ map panel."""
    h, w = bgr.shape[:2]
    left = bgr.copy()
    for kp in kps:
        cv2.circle(left, (int(round(kp["x_l0"])), int(round(kp["y_l0"]))), 2, (40, 220, 90), -1)
    if prev_kps is not None:
        for qi, ti in inlier_pairs:
            p0 = (int(round(prev_kps[qi]["x_l0"])), int(round(prev_kps[qi]["y_l0"])))
            p1 = (int(round(kps[ti]["x_l0"])), int(round(kps[ti]["y_l0"])))
            cv2.line(left, p0, p1, (255, 220, 40), 1, cv2.LINE_AA)
            cv2.circle(left, p1, 3, (0, 200, 255), -1)

    cv2.rectangle(left, (0, 0), (w, 28), (18, 22, 28), -1)
    cv2.putText(left, stats_line, (8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (235, 240, 245), 1, cv2.LINE_AA)

    panel = np.full((h, panel_w, 3), 20, dtype=np.uint8)
    for gx in range(40, panel_w, 40):
        cv2.line(panel, (gx, 32), (gx, h - 1), (36, 40, 48), 1)
    for gy in range(40, h, 40):
        cv2.line(panel, (0, gy), (panel_w - 1, gy), (36, 40, 48), 1)
    cv2.putText(panel, "Top-Down Trajectory (X-Z)", (12, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (200, 220, 255), 1, cv2.LINE_AA)

    if len(traj_xz) > 0:
        arr = np.asarray(traj_xz, dtype=np.float64)
        xs = arr[:, 0]
        zs = arr[:, 1]
        min_x, max_x = float(xs.min()), float(xs.max())
        min_z, max_z = float(zs.min()), float(zs.max())
        span = max(2.0, max_x - min_x, max_z - min_z) * 1.25
        cx = 0.5 * (min_x + max_x)
        cz = 0.5 * (min_z + max_z)
        usable = float(min(panel_w - 36, h - 64))
        scale = usable / span
        pts_px = []
        for x_val, z_val in arr:
            px = int(round(panel_w * 0.5 + (x_val - cx) * scale))
            py = int(round((h + 24) * 0.5 - (z_val - cz) * scale))
            pts_px.append((px, py))
        if len(pts_px) >= 2:
            cv2.polylines(panel, [np.array(pts_px, dtype=np.int32)], False, (70, 220, 120), 2, cv2.LINE_AA)
        cv2.circle(panel, pts_px[0], 4, (255, 160, 40), -1)
        cv2.circle(panel, pts_px[-1], 5, (60, 80, 255), -1)
        cv2.putText(
            panel,
            f"span={span:.1f}u poses={len(traj_xz)}",
            (12, h - 12),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.44,
            (170, 180, 190),
            1,
            cv2.LINE_AA,
        )

    return np.hstack([left, panel])


def _resize_frame(img: np.ndarray, width: int, height: int, mode: str = "crop") -> np.ndarray:
    """Resize `img` to `(width, height)`, preserving aspect via center-crop by default."""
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


def _iter_frames(
    width: int,
    height: int,
    video: Optional[str],
    frames_dir: Optional[str],
    camera: Optional[int],
    stride: int,
    max_frames: int,
    with_bgr: bool = False,
    resize_mode: str = "crop",
) -> Iterator[Tuple]:
    """Yield `(frame_idx, timestamp_ns, gray_u8[, bgr_u8])`."""
    if frames_dir is not None:
        exts = ("*.png", "*.jpg", "*.jpeg", "*.pgm", "*.bmp")
        paths: List[str] = []
        for ext in exts:
            paths.extend(glob.glob(os.path.join(frames_dir, ext)))
        paths.sort()
        emitted = 0
        for raw_idx in range(0, len(paths), max(1, stride)):
            if max_frames > 0 and emitted >= max_frames:
                break
            bgr = cv2.imread(paths[raw_idx], cv2.IMREAD_COLOR)
            if bgr is None:
                continue
            bgr = _resize_frame(bgr, width, height, mode=resize_mode)
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            ts = _parse_frame_timestamp_ns(paths[raw_idx], raw_idx)
            yield (emitted, ts, gray, bgr) if with_bgr else (emitted, ts, gray)
            emitted += 1
        return

    src: object = video if video is not None else int(camera or 0)
    cap = cv2.VideoCapture(src)
    if not cap.isOpened():
        raise RuntimeError(f"Failed to open video/camera source: {src}")
    if camera is not None:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    try:
        raw_idx = 0
        emitted = 0
        t_base = time.monotonic_ns()
        while max_frames <= 0 or emitted < max_frames:
            ok, bgr = cap.read()
            if not ok or bgr is None:
                break
            if raw_idx % max(1, stride) == 0:
                if bgr.ndim == 2:
                    bgr_use = cv2.cvtColor(bgr, cv2.COLOR_GRAY2BGR)
                else:
                    bgr_use = bgr
                bgr_use = _resize_frame(bgr_use, width, height, mode=resize_mode)
                gray = cv2.cvtColor(bgr_use, cv2.COLOR_BGR2GRAY)
                ts_ns = time.monotonic_ns() - t_base if camera is not None else int(raw_idx * 33_333_333)
                yield (emitted, ts_ns, gray, bgr_use) if with_bgr else (emitted, ts_ns, gray)
                emitted += 1
            raw_idx += 1
    finally:
        cap.release()


def _prep_keypoints(
    pkt,
    K: np.ndarray,
    dist_coeffs: Optional[Tuple[float, ...]],
    max_features: int,
) -> Tuple[List[Dict], np.ndarray]:
    kps, descs = distribute_oct_tree(pkt.keypoints, pkt.descriptors, pkt.header.width, pkt.header.height, max_features)
    if len(kps) > 0 and "x_l0" not in kps[0]:
        kps = scale_to_level0(kps, float(CFG.PYR_SCALE_FACTOR))
    if dist_coeffs is not None and len(kps) > 0:
        pts_raw = np.array([[kp["x_l0"], kp["y_l0"]] for kp in kps], dtype=np.float64)
        pts_un = undistort_points(pts_raw, K, dist_coeffs, iters=int(CFG.UNDISTORT_ITERS))
        for kp, (ux, uy) in zip(kps, pts_un):
            kp["x_l0"] = float(ux)
            kp["y_l0"] = float(uy)
    return kps, descs


def run_vslam_session(
    driver: VslamFpgaDriver,
    frames_iter: Iterator[Tuple],
    K: np.ndarray,
    dist_coeffs: Optional[Tuple[float, ...]] = None,
    max_features: int = int(CFG.BACKEND_MAX_FEATURES),
    fast_thr: int = int(CFG.FAST_THR),
    th_dist: int = int(CFG.MATCH_TH_DIST),
    ratio: float = float(CFG.MATCH_INIT_RATIO),
    win_r: float = float(CFG.MATCH_WIN_R),
    min_matches: int = 15,
    min_disp_px: float = 0.8,
    pose_mode: str = "cv2",
    out_video: Optional[str] = None,
    out_ply: Optional[str] = None,
    out_traj: Optional[str] = None,
    raw_cv_axes: bool = False,
    video_fps: float = 20.0,
    on_frame: Optional[Callable[[np.ndarray, Dict], Optional[bool]]] = None,
    verbose: bool = True,
    reseed_after: int = 2,
    reseed_min_kps: int = 30,
) -> Dict:
    """Run closed-loop monocular visual odometry over `frames_iter` using `driver`."""
    if pose_mode not in ("cv2", "scipy"):
        raise ValueError(f"Unknown pose_mode '{pose_mode}'; expected 'cv2' or 'scipy'")

    info = driver.probe()
    width, height = int(info["width"]), int(info["height"])

    R_wc = np.eye(3, dtype=np.float64)
    t_wc = np.zeros(3, dtype=np.float64)
    prev_kps: Optional[List[Dict]] = None
    prev_descs: Optional[np.ndarray] = None
    prev_kp3d_world: Dict[int, np.ndarray] = {}
    lost_streak = 0
    status_counts: Dict[str, int] = {}

    records: List[Dict] = []
    traj_xz: List[Tuple[float, float]] = []
    map_xyz_chunks: List[np.ndarray] = []
    map_rgb_chunks: List[np.ndarray] = []
    total_map_pts = 0
    max_map_pts = 50_000

    writer: Optional[cv2.VideoWriter] = None
    if out_video:
        os.makedirs(os.path.dirname(os.path.abspath(out_video)), exist_ok=True)
        writer = cv2.VideoWriter(
            out_video,
            cv2.VideoWriter_fourcc(*"mp4v"),
            float(video_fps),
            (width + 320, height),
        )
        if not writer.isOpened():
            raise RuntimeError(f"Failed to open output VideoWriter: {out_video}")

    try:
        for item in frames_iter:
            if len(item) == 4:
                fidx, ts_ns, gray, bgr = item
            else:
                fidx, ts_ns, gray = item
                bgr = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR) if (writer is not None or on_frame is not None) else None

            t_frame0 = time.perf_counter()

            # 1. PL Feature Extraction (DMA0), skipping unused desc_hex strings
            pkt, ext_st = driver.extract_frame(
                gray,
                frame_id=fidx,
                timestamp_ns=ts_ns,
                thr=fast_thr,
                include_desc_hex=False,
                cull_max_features=max_features,
            )

            # 2. PS Mid-Stage: OctTree + L0 scale + optional undistort
            t_ps0 = time.perf_counter()
            kps, descs = _prep_keypoints(pkt, K, dist_coeffs, max_features=max_features)
            ps_prep_ms = (time.perf_counter() - t_ps0) * 1e3

            match_ms = 0.0
            pose_ms = 0.0
            n_matches = 0
            n_inliers = 0
            med_reproj = float("nan")
            med_disp = 0.0
            pose_ok = False
            inlier_pairs: List[Tuple[int, int]] = []
            ref_kps_for_draw = prev_kps

            if prev_kps is None or prev_descs is None:
                status = "init_kf" if len(kps) >= 8 else "low_kps"
            elif len(kps) < 8:
                status = "low_matches"
                lost_streak += 1
            else:
                # 3. PS Buffer-B Pack + PL Descriptor Matching (DMA1)
                t_pack0 = time.perf_counter()
                job = pack_matcher_job_stream(
                    train_kps_l0=kps,
                    train_descs=descs,
                    query_kps_l0=prev_kps,
                    query_descs=prev_descs,
                    width=width,
                    height=height,
                    ratio=ratio,
                    win_r=win_r,
                    th_dist=th_dist,
                )
                ps_prep_ms += (time.perf_counter() - t_pack0) * 1e3
                matches, mat_st = driver.match_job(job, unmap_train_indices=True)
                match_ms = mat_st.elapsed_ms

                pairs = [(qi, ti) for qi, (ti, _d) in enumerate(matches) if ti >= 0]
                n_matches = len(pairs)
                if n_matches < min_matches:
                    status = "low_matches"
                    lost_streak += 1
                else:
                    pts0 = np.array([[prev_kps[qi]["x_l0"], prev_kps[qi]["y_l0"]] for qi, _ in pairs], dtype=np.float64)
                    pts1 = np.array([[kps[ti]["x_l0"], kps[ti]["y_l0"]] for _, ti in pairs], dtype=np.float64)
                    med_disp = float(np.median(np.linalg.norm(pts1 - pts0, axis=1)))
                    if med_disp < min_disp_px:
                        status = "low_disp"
                    else:
                        t_pose0 = time.perf_counter()
                        try:
                            if pose_mode == "cv2":
                                res = estimate_pose_and_triangulate_cv2(pts0, pts1, K)
                            else:
                                res = estimate_pose_and_triangulate(pts0, pts1, K)
                            pose_ms = (time.perf_counter() - t_pose0) * 1e3
                            inl_mask = np.asarray(res["inliers"], dtype=bool)
                            n_inliers = int(np.sum(inl_mask))
                            med_reproj = float(res["median_reproj_px"])
                            if n_inliers >= 8 and med_reproj < 4.0:
                                inlier_pairs = [p for p, keep in zip(pairs, inl_mask) if keep]
                                R_rel = res["R"]
                                t_rel = res["t"]
                                pts3d_cam0 = np.asarray(res["pts3d"], dtype=np.float64)

                                # Propagate monocular step scale via shared triangulated landmarks
                                ratios = []
                                for (qi, _ti), x_c in zip(inlier_pairs, pts3d_cam0):
                                    if qi in prev_kp3d_world and x_c[2] > 0.1:
                                        d_p = float(np.linalg.norm(prev_kp3d_world[qi] - t_wc))
                                        d_c = float(np.linalg.norm(x_c))
                                        if 0.05 < d_c < 200.0 and d_p > 0.05:
                                            ratios.append(d_p / d_c)
                                step_scale = float(np.clip(np.median(ratios), 0.25, 4.0)) if len(ratios) >= 5 else 1.0

                                C_prev = t_wc.copy()
                                R_prev = R_wc.copy()
                                dt_step = -step_scale * (R_rel.T @ t_rel)
                                t_wc = C_prev + (R_prev @ dt_step)
                                R_wc = R_prev @ R_rel.T

                                X_w_all = C_prev + (R_prev @ (step_scale * pts3d_cam0).T).T
                                d_c0 = np.linalg.norm(pts3d_cam0, axis=1)
                                keep_3d = (pts3d_cam0[:, 2] > 0.05) & (d_c0 < 250.0)
                                if out_ply is not None and total_map_pts < max_map_pts and np.any(keep_3d):
                                    X_keep = X_w_all[keep_3d]
                                    if bgr is not None:
                                        cols = []
                                        for (qi, _ti), kflag in zip(inlier_pairs, keep_3d):
                                            if kflag:
                                                px = int(np.clip(round(prev_kps[qi]["x_l0"]), 0, width - 1))
                                                py = int(np.clip(round(prev_kps[qi]["y_l0"]), 0, height - 1))
                                                b_c, g_c, r_c = bgr[py, px]
                                                cols.append([int(r_c), int(g_c), int(b_c)])
                                        col_arr = np.asarray(cols, dtype=np.uint8)
                                    else:
                                        col_arr = np.tile(np.array([[120, 200, 255]], dtype=np.uint8), (len(X_keep), 1))
                                    map_xyz_chunks.append(X_keep)
                                    map_rgb_chunks.append(col_arr)
                                    total_map_pts += len(X_keep)

                                prev_kp3d_world = {
                                    ti: X_w_all[idx]
                                    for idx, ((_qi, ti), kflag) in enumerate(zip(inlier_pairs, keep_3d))
                                    if kflag
                                }
                                pose_ok = True
                        except (ValueError, RuntimeError):
                            pose_ms = (time.perf_counter() - t_pose0) * 1e3
                        if pose_ok:
                            status = "accepted"
                            lost_streak = 0
                        else:
                            status = "rejected"
                            lost_streak += 1

            if pose_ok:
                prev_kps, prev_descs = kps, descs
            elif prev_kps is None and len(kps) >= 8:
                prev_kps, prev_descs = kps, descs
            elif reseed_after > 0 and lost_streak >= reseed_after and len(kps) >= reseed_min_kps:
                status = "reseed_kf"
                prev_kps, prev_descs = kps, descs
                prev_kp3d_world = {}
                lost_streak = 0

            status_counts[status] = status_counts.get(status, 0) + 1
            total_ms = (time.perf_counter() - t_frame0) * 1e3
            traj_xz.append((float(t_wc[0]), float(t_wc[2])))
            records.append({
                "frame_id": fidx,
                "timestamp_ns": ts_ns,
                "raw_kps": ext_st.n_records,
                "kept_kps": len(kps),
                "n_matches": n_matches,
                "n_inliers": n_inliers,
                "med_disp_px": med_disp,
                "med_reproj_px": None if np.isnan(med_reproj) else med_reproj,
                "pose_ok": pose_ok,
                "status": status,
                "t_wc": t_wc.tolist(),
                "R_wc": R_wc.tolist(),
                "extract_ms": round(ext_st.elapsed_ms, 3),
                "ps_prep_ms": round(ps_prep_ms, 3),
                "match_ms": round(match_ms, 3),
                "pose_ms": round(pose_ms, 3),
                "total_ms": round(total_ms, 3),
                "err_flags": {
                    "n_dropped": ext_st.n_dropped,
                    "kp_ovf_mask": ext_st.kp_ovf_mask,
                    "arb_ovf_mask": ext_st.arb_ovf_mask,
                    "tlast_err": ext_st.tlast_err,
                },
            })

            pose_tag = "OK" if pose_ok else ("RS" if status == "reseed_kf" else "--")
            should_continue = True
            if (writer is not None or on_frame is not None) and bgr is not None:
                fps_inst = 1000.0 / total_ms if total_ms > 0.0 else 0.0
                hud = (
                    f"f={fidx:04d} kps={len(kps)} mat={n_matches} inl={n_inliers} "
                    f"{pose_tag} {total_ms:.1f}ms ({fps_inst:.1f} FPS)"
                )
                panel_frame = _render_overlay_frame(bgr, kps, ref_kps_for_draw, inlier_pairs, traj_xz, hud)
                if writer is not None:
                    writer.write(panel_frame)
                if on_frame is not None:
                    if on_frame(panel_frame, records[-1]) is False:
                        should_continue = False

            if verbose:
                print(
                    f"[f={fidx:04d}] raw={ext_st.n_records:4d} kept={len(kps):3d} "
                    f"match={n_matches:3d} inl={n_inliers:3d} pose={pose_tag} | "
                    f"ext={ext_st.elapsed_ms:6.2f}ms prep={ps_prep_ms:5.2f}ms "
                    f"mat={match_ms:6.2f}ms pose={pose_ms:5.2f}ms tot={total_ms:6.2f}ms"
                )
            if not should_continue:
                break
    except KeyboardInterrupt:
        print(f"\n[STOP] Interrupted by user after {len(records)} frames; finalizing outputs...")
    finally:
        if writer is not None:
            writer.release()

    if out_traj:
        _write_tum_trajectory(out_traj, records)

    if out_ply:
        cam_xyz = np.array([r["t_wc"] for r in records], dtype=np.float64) if records else np.zeros((0, 3), dtype=np.float64)
        cam_rgb = np.tile(np.array([[255, 60, 60]], dtype=np.uint8), (len(cam_xyz), 1))
        if map_xyz_chunks:
            all_xyz = np.vstack(map_xyz_chunks + ([cam_xyz] if len(cam_xyz) else []))
            all_rgb = np.vstack(map_rgb_chunks + ([cam_rgb] if len(cam_rgb) else []))
        else:
            all_xyz, all_rgb = cam_xyz, cam_rgb
        _write_ply_xyzrgb(out_ply, all_xyz, all_rgb, raw_cv_axes=raw_cv_axes)

    avg_tot = float(np.mean([r["total_ms"] for r in records])) if records else 0.0
    return {
        "width": width,
        "height": height,
        "pose_mode": pose_mode,
        "frames_processed": len(records),
        "poses_recovered": sum(1 for r in records if r["pose_ok"]),
        "reseed_count": status_counts.get("reseed_kf", 0),
        "status_counts": status_counts,
        "map_points": total_map_pts,
        "avg_total_ms": round(avg_tot, 3),
        "avg_fps": round(1000.0 / avg_tot, 2) if avg_tot > 0 else 0.0,
        "out_traj": out_traj,
        "out_ply": out_ply,
        "out_video": out_video,
        "frames": records,
    }


def _load_calib(calib_path: str, w: int, h: int) -> Tuple[np.ndarray, Optional[Tuple[float, ...]]]:
    with open(calib_path, encoding="utf-8") as fh:
        data = json.load(fh)
    K = np.asarray(data["K"], dtype=np.float64).reshape(3, 3)
    cw = int(data.get("width", w))
    ch = int(data.get("height", h))
    if (cw, ch) != (w, h) and cw > 0 and ch > 0:
        sx = float(w) / float(cw)
        sy = float(h) / float(ch)
        K = K.copy()
        K[0, 0] *= sx
        K[0, 2] *= sx
        K[1, 1] *= sy
        K[1, 2] *= sy
    dc_raw = data.get("dist_coeffs")
    dist_coeffs = tuple(float(x) for x in dc_raw) if dc_raw is not None else None
    return K, dist_coeffs


def main() -> int:
    ap = argparse.ArgumentParser(description="KR260 PS VSLAM runner (mock / pynq / uio)")
    ap.add_argument("--backend", choices=("mock", "pynq", "uio"), default="mock")
    ap.add_argument("--bit", default=None, help="Path to vslam.bit (for --backend pynq)")
    ap.add_argument("--width", type=int, default=int(CFG.SIM_IMG_W), help="Frame width (used by --backend mock)")
    ap.add_argument("--height", type=int, default=int(CFG.SIM_IMG_H), help="Frame height (used by --backend mock)")
    src_grp = ap.add_mutually_exclusive_group(required=True)
    src_grp.add_argument("--video", default=None, help="Path to MP4/AVI video file")
    src_grp.add_argument("--frames", default=None, help="Directory of image frames")
    src_grp.add_argument("--camera", type=int, default=None, help="USB UVC camera index (e.g. 0)")
    ap.add_argument("--stride", type=int, default=1)
    ap.add_argument("--max-frames", type=int, default=30)
    ap.add_argument("--fx", type=float, default=None, help="Focal length fx (default 0.9*width)")
    ap.add_argument("--fy", type=float, default=None, help="Focal length fy (default 0.9*width)")
    ap.add_argument("--calib", default=None, help="Optional calibration JSON from calibrate_camera.py")
    ap.add_argument("--pose-mode", choices=("cv2", "scipy"), default="cv2", help="Pose backend (default cv2)")
    ap.add_argument(
        "--resize-mode",
        choices=("crop", "stretch"),
        default="crop",
        help="Resize aspect handling for non-4:3 inputs (default center-crop then resize)",
    )
    ap.add_argument("--thr", type=int, default=int(CFG.FAST_THR))
    ap.add_argument("--th-dist", type=int, default=int(CFG.MATCH_TH_DIST))
    ap.add_argument("--ratio", type=float, default=float(CFG.MATCH_INIT_RATIO))
    ap.add_argument("--min-disp", type=float, default=0.8)
    ap.add_argument("--reseed-after", type=int, default=2, help="Consecutive lost frames before keyframe reseed (<=0 disables)")
    ap.add_argument("--reseed-min-kps", type=int, default=30, help="Min kept keypoints required to reseed keyframe")
    ap.add_argument("--max-features", type=int, default=int(CFG.BACKEND_MAX_FEATURES))
    ap.add_argument("--out-json", default=None, help="Optional output JSON trajectory/timing report")
    ap.add_argument("--out-traj", default=None, help="Optional output TUM trajectory .txt")
    ap.add_argument("--out-ply", default=None, help="Optional output 3D point cloud .ply")
    ap.add_argument("--raw-cv-axes", action="store_true", help="Keep raw OpenCV XYZ axes in --out-ply")
    ap.add_argument("--out-video", default=None, help="Optional output annotated overlay .mp4")
    ap.add_argument("--video-fps", type=float, default=20.0, help="FPS for --out-video (default 20.0)")
    args = ap.parse_args()

    need_bgr = bool(args.out_video or args.out_ply)
    with create_driver(args.backend, bitfile=args.bit, width=args.width, height=args.height) as drv:
        info = drv.probe()
        w, h = int(info["width"]), int(info["height"])
        dist_coeffs: Optional[Tuple[float, ...]] = None
        if args.calib:
            K, dist_coeffs = _load_calib(args.calib, w, h)
        else:
            fx = args.fx if args.fx is not None else 0.9 * w
            fy = args.fy if args.fy is not None else 0.9 * w
            K = np.array([[fx, 0.0, 0.5 * w], [0.0, fy, 0.5 * h], [0.0, 0.0, 1.0]], dtype=np.float64)
        print(
            f"[KR260-VSLAM] backend={args.backend} pose_mode={args.pose_mode} "
            f"PL_IMG_DIM={w}x{h} fx={K[0, 0]:.1f} fy={K[1, 1]:.1f}"
        )

        frames_it = _iter_frames(
            w,
            h,
            args.video,
            args.frames,
            args.camera,
            args.stride,
            args.max_frames,
            with_bgr=need_bgr,
            resize_mode=args.resize_mode,
        )
        summary = run_vslam_session(
            drv,
            frames_it,
            K=K,
            dist_coeffs=dist_coeffs,
            max_features=args.max_features,
            fast_thr=args.thr,
            th_dist=args.th_dist,
            ratio=args.ratio,
            min_disp_px=args.min_disp,
            pose_mode=args.pose_mode,
            out_video=args.out_video,
            out_ply=args.out_ply,
            out_traj=args.out_traj,
            raw_cv_axes=args.raw_cv_axes,
            video_fps=args.video_fps,
            reseed_after=args.reseed_after,
            reseed_min_kps=args.reseed_min_kps,
        )

    print(
        f"[DONE] frames={summary['frames_processed']} poses={summary['poses_recovered']} "
        f"reseed={summary['reseed_count']} map_pts={summary['map_points']} "
        f"avg={summary['avg_total_ms']:.2f} ms ({summary['avg_fps']:.2f} FPS)"
    )
    if args.out_json:
        os.makedirs(os.path.dirname(os.path.abspath(args.out_json)), exist_ok=True)
        with open(args.out_json, "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2)
        print(f"[SAVED] {args.out_json}")
    for tag, p in (("traj", args.out_traj), ("ply", args.out_ply), ("video", args.out_video)):
        if p:
            print(f"[SAVED:{tag}] {p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
