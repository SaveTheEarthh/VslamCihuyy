#!/usr/bin/env python3
"""Evaluate TUM-format VSLAM trajectory accuracy (Sim(3)/SE(3) ATE & RPE) + KR260 stats.

Usage:
  python3 sw/host/src/eval_tum_ate.py \\
    --gt  local_assets/rgbd_dataset_freiburg1_xyz/groundtruth.txt \\
    --est sw/host/results/tum_fr1_xyz_traj.txt \\
    --run-json sw/host/results/tum_fr1_xyz_run.json \\
    --out-plot sw/host/results/tum_fr1_xyz_ate.png
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import os
import statistics
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np


def _quat_xyzw_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 0.0:
        return np.eye(3, dtype=np.float64)
    x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def _load_tum_trajectory(path: Path) -> List[Tuple[float, np.ndarray, np.ndarray]]:
    poses: List[Tuple[float, np.ndarray, np.ndarray]] = []
    with open(path, encoding="utf-8") as fh:
        for raw in fh:
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            if len(parts) < 8:
                continue
            ts = float(parts[0])
            tx, ty, tz = float(parts[1]), float(parts[2]), float(parts[3])
            qx, qy, qz, qw = float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])
            poses.append((ts, np.array([tx, ty, tz], dtype=np.float64), _quat_xyzw_to_rot(qx, qy, qz, qw)))
    poses.sort(key=lambda item: item[0])
    return poses


def associate_trajectories(
    gt_poses: List[Tuple[float, np.ndarray, np.ndarray]],
    est_poses: List[Tuple[float, np.ndarray, np.ndarray]],
    max_diff: float = 0.02,
) -> List[Tuple[float, np.ndarray, np.ndarray, np.ndarray, np.ndarray]]:
    """Associate each estimated pose to the closest ground-truth pose within `max_diff` s."""
    if not gt_poses or not est_poses:
        return []
    gt_ts = [p[0] for p in gt_poses]
    matches: List[Tuple[float, np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = []
    for ts, p_est, r_est in est_poses:
        idx = bisect.bisect_left(gt_ts, ts)
        cand: List[int] = []
        if idx < len(gt_ts):
            cand.append(idx)
        if idx > 0:
            cand.append(idx - 1)
        if not cand:
            continue
        best_i = min(cand, key=lambda j: abs(gt_ts[j] - ts))
        if abs(gt_ts[best_i] - ts) <= max_diff:
            matches.append((ts, gt_poses[best_i][1], gt_poses[best_i][2], p_est, r_est))
    return matches


def align_umeyama(
    gt_xyz: np.ndarray,
    est_xyz: np.ndarray,
    se3_only: bool = False,
) -> Tuple[float, np.ndarray, np.ndarray, np.ndarray]:
    """Solve `gt ≈ s * R @ est + t` via Umeyama (1991), guaranteeing `det(R) = +1`."""
    n = gt_xyz.shape[0]
    if n < 3:
        raise ValueError(f"Need >= 3 matched poses for alignment, got {n}")
    mu_gt = gt_xyz.mean(axis=0)
    mu_est = est_xyz.mean(axis=0)
    gt_c = gt_xyz - mu_gt
    est_c = est_xyz - mu_est

    cov = (gt_c.T @ est_c) / float(n)
    u, s_vals, vt = np.linalg.svd(cov)
    d = np.array([1.0, 1.0, -1.0 if np.linalg.det(u @ vt) < 0.0 else 1.0], dtype=np.float64)
    rot = u @ np.diag(d) @ vt

    if se3_only:
        scale = 1.0
    else:
        var_est = float(np.sum(est_c * est_c) / float(n))
        scale = float(np.sum(s_vals * d) / var_est) if var_est > 1e-15 else 1.0

    trans = mu_gt - scale * (rot @ mu_est)
    est_aligned = (scale * (rot @ est_xyz.T)).T + trans
    return scale, rot, trans, est_aligned


def _rot_angle_deg(r_a: np.ndarray, r_b: np.ndarray) -> float:
    d_r = r_a.T @ r_b
    v = 0.5 * np.array(
        [d_r[2, 1] - d_r[1, 2], d_r[0, 2] - d_r[2, 0], d_r[1, 0] - d_r[0, 1]],
        dtype=np.float64,
    )
    sin_theta = float(np.linalg.norm(v))
    cos_theta = float((np.trace(d_r) - 1.0) * 0.5)
    return float(math.degrees(math.atan2(sin_theta, cos_theta)))


def _make_se3(rot: np.ndarray, trans: np.ndarray) -> np.ndarray:
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = rot
    mat[:3, 3] = trans
    return mat


def _inv_se3(mat: np.ndarray) -> np.ndarray:
    inv = np.eye(4, dtype=np.float64)
    rt = mat[:3, :3].T
    inv[:3, :3] = rt
    inv[:3, 3] = -rt @ mat[:3, 3]
    return inv


def compute_metrics(
    matches: List[Tuple[float, np.ndarray, np.ndarray, np.ndarray, np.ndarray]],
    se3_only: bool = False,
    rpe_delta: int = 1,
) -> Dict[str, Any]:
    """Compute Sim(3)/SE(3) ATE and RPE metrics for associated poses."""
    ts = np.array([m[0] for m in matches], dtype=np.float64)
    gt_xyz = np.vstack([m[1] for m in matches])
    gt_rots = [m[2] for m in matches]
    est_xyz = np.vstack([m[3] for m in matches])
    est_rots = [m[4] for m in matches]

    scale, rot, trans, est_aligned = align_umeyama(gt_xyz, est_xyz, se3_only=se3_only)
    ate_err = np.linalg.norm(gt_xyz - est_aligned, axis=1)
    gt_path_m = float(np.sum(np.linalg.norm(np.diff(gt_xyz, axis=0), axis=1))) if len(gt_xyz) > 1 else 0.0
    ate_rmse = float(np.sqrt(np.mean(ate_err ** 2)))

    t_gt = [_make_se3(gt_rots[k], gt_xyz[k]) for k in range(len(matches))]
    t_est = [_make_se3(rot @ est_rots[k], est_aligned[k]) for k in range(len(matches))]

    rpe_trans_err: List[float] = []
    rpe_rot_err_deg: List[float] = []
    step = max(1, int(rpe_delta))
    for i in range(0, len(matches) - step):
        j = i + step
        q_ij = _inv_se3(t_gt[i]) @ t_gt[j]
        p_ij = _inv_se3(t_est[i]) @ t_est[j]
        e_ij = _inv_se3(q_ij) @ p_ij
        rpe_trans_err.append(float(np.linalg.norm(e_ij[:3, 3])))
        rpe_rot_err_deg.append(_rot_angle_deg(q_ij[:3, :3], p_ij[:3, :3]))

    rpe_t_arr = np.asarray(rpe_trans_err, dtype=np.float64)
    rpe_r_arr = np.asarray(rpe_rot_err_deg, dtype=np.float64)

    return {
        "alignment": "SE(3)" if se3_only else "Sim(3)",
        "matched_poses": int(len(matches)),
        "duration_s": float(ts[-1] - ts[0]) if len(ts) > 1 else 0.0,
        "gt_path_m": gt_path_m,
        "scale": float(scale),
        "ate_rmse_m": ate_rmse,
        "ate_pct_of_path": float(100.0 * ate_rmse / gt_path_m) if gt_path_m > 0.0 else float("nan"),
        "ate_mean_m": float(np.mean(ate_err)),
        "ate_median_m": float(np.median(ate_err)),
        "ate_std_m": float(np.std(ate_err)),
        "ate_min_m": float(np.min(ate_err)),
        "ate_max_m": float(np.max(ate_err)),
        "rpe_delta": step,
        "rpe_trans_rmse_m": float(np.sqrt(np.mean(rpe_t_arr ** 2))) if len(rpe_t_arr) else float("nan"),
        "rpe_trans_median_m": float(np.median(rpe_t_arr)) if len(rpe_t_arr) else float("nan"),
        "rpe_rot_rmse_deg": float(np.sqrt(np.mean(rpe_r_arr ** 2))) if len(rpe_r_arr) else float("nan"),
        "rpe_rot_median_deg": float(np.median(rpe_r_arr)) if len(rpe_r_arr) else float("nan"),
        "_ts_rel": ts - ts[0],
        "_gt_xyz": gt_xyz,
        "_est_aligned": est_aligned,
        "_ate_err": ate_err,
        "_R": rot,
        "_t": trans,
    }


def _save_plot(path: Path, metrics: Dict[str, Any], title_prefix: str = "TUM RGB-D Evaluation") -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ts_rel = metrics["_ts_rel"]
    gt_xyz = metrics["_gt_xyz"]
    est_aligned = metrics["_est_aligned"]
    ate_err = metrics["_ate_err"]

    os.makedirs(path.parent.resolve(), exist_ok=True)
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.5))

    axes[0].plot(gt_xyz[:, 0], gt_xyz[:, 1], "k-", linewidth=1.8, label="Groundtruth")
    axes[0].plot(est_aligned[:, 0], est_aligned[:, 1], "r--", linewidth=1.5, label=f"KR260 ({metrics['alignment']})")
    axes[0].scatter([gt_xyz[0, 0]], [gt_xyz[0, 1]], c="green", s=35, zorder=5, label="Start")
    axes[0].set_title("Trajectory X-Y (Top View)")
    axes[0].set_xlabel("X [m]")
    axes[0].set_ylabel("Y [m]")
    axes[0].axis("equal")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(fontsize=8)

    axes[1].plot(gt_xyz[:, 0], gt_xyz[:, 2], "k-", linewidth=1.8, label="Groundtruth")
    axes[1].plot(est_aligned[:, 0], est_aligned[:, 2], "r--", linewidth=1.5, label="KR260")
    axes[1].set_title("Trajectory X-Z (Side View)")
    axes[1].set_xlabel("X [m]")
    axes[1].set_ylabel("Z [m]")
    axes[1].axis("equal")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(fontsize=8)

    axes[2].plot(ts_rel, ate_err, "b-", linewidth=1.2, label="ATE [m]")
    axes[2].axhline(metrics["ate_rmse_m"], color="red", linestyle="--", label=f"RMSE={metrics['ate_rmse_m']:.4f} m")
    axes[2].set_title(f"{title_prefix}\nATE RMSE={metrics['ate_rmse_m']:.4f} m (s={metrics['scale']:.3f})")
    axes[2].set_xlabel("Time [s]")
    axes[2].set_ylabel("Position Error [m]")
    axes[2].grid(True, alpha=0.3)
    axes[2].legend(fontsize=8)

    plt.tight_layout()
    plt.savefig(path, dpi=150)
    plt.close(fig)


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Evaluate TUM-format VSLAM trajectory against groundtruth.txt")
    ap.add_argument("--gt", required=True, help="Path to TUM groundtruth.txt")
    ap.add_argument("--est", required=True, help="Path to estimated trajectory .txt (TUM format)")
    ap.add_argument("--max-diff", type=float, default=0.02, help="Max timestamp association gap in s (default 0.02)")
    ap.add_argument("--se3", action="store_true", help="Align with rigid SE(3) (s=1.0) instead of Sim(3)")
    ap.add_argument("--rpe-delta", type=int, default=1, help="Frame step delta for RPE (default 1)")
    ap.add_argument("--run-json", default=None, help="Optional KR260 *_run.json to print hardware timing card")
    ap.add_argument("--out-plot", default=None, help="Optional output PNG trajectory & ATE plot")
    ap.add_argument("--out-json", default=None, help="Optional output metrics JSON")
    args = ap.parse_args(argv)

    gt_poses = _load_tum_trajectory(Path(args.gt))
    est_poses = _load_tum_trajectory(Path(args.est))
    matches = associate_trajectories(gt_poses, est_poses, max_diff=args.max_diff)
    if len(matches) < 3:
        raise RuntimeError(
            f"Too few timestamp-matched poses ({len(matches)}) between GT ({len(gt_poses)}) and EST ({len(est_poses)}) "
            f"within max_diff={args.max_diff}s"
        )

    m = compute_metrics(matches, se3_only=args.se3, rpe_delta=args.rpe_delta)
    print(f"=== TUM TRAJECTORY EVALUATION ({m['alignment']}) ===")
    print(f"GT poses : {len(gt_poses)} | EST poses: {len(est_poses)} | Matched: {m['matched_poses']} (max_diff={args.max_diff:.3f}s)")
    print(f"Duration : {m['duration_s']:.2f} s | GT path: {m['gt_path_m']:.3f} m | {m['alignment']} scale: {m['scale']:.6f}")
    print(
        f"ATE [m]  : RMSE={m['ate_rmse_m']:.4f} ({m['ate_pct_of_path']:.2f}% of path) | "
        f"Mean={m['ate_mean_m']:.4f} | Median={m['ate_median_m']:.4f} | Std={m['ate_std_m']:.4f} | "
        f"Min={m['ate_min_m']:.4f} | Max={m['ate_max_m']:.4f}"
    )
    print(
        f"RPE (d={m['rpe_delta']}): Trans RMSE={m['rpe_trans_rmse_m']:.4f} m (Med={m['rpe_trans_median_m']:.4f} m) | "
        f"Rot RMSE={m['rpe_rot_rmse_deg']:.3f} deg (Med={m['rpe_rot_median_deg']:.3f} deg)"
    )

    hw_summary: Optional[Dict[str, Any]] = None
    if args.run_json:
        with open(args.run_json, encoding="utf-8") as fh:
            rj = json.load(fh)
        fr = rj.get("frames", [])
        if fr:
            ext_med = statistics.median(float(f["extract_ms"]) for f in fr)
            prep_med = statistics.median(float(f["ps_prep_ms"]) for f in fr)
            mat_vals = [float(f["match_ms"]) for f in fr[1:]]
            mat_med = statistics.median(mat_vals) if mat_vals else 0.0
            pose_vals = [float(f["pose_ms"]) for f in fr if f.get("pose_ok")]
            pose_med = statistics.median(pose_vals) if pose_vals else 0.0
            hw_summary = {
                "frames_processed": rj.get("frames_processed", len(fr)),
                "poses_recovered": rj.get("poses_recovered"),
                "reseed_count": rj.get("reseed_count"),
                "status_counts": rj.get("status_counts"),
                "avg_total_ms": rj.get("avg_total_ms"),
                "avg_fps": rj.get("avg_fps"),
                "med_extract_ms": round(ext_med, 3),
                "med_ps_prep_ms": round(prep_med, 3),
                "med_match_ms": round(mat_med, 3),
                "med_pose_ms": round(pose_med, 3),
            }
            print(
                f"KR260 HW : frames={hw_summary['frames_processed']} poses={hw_summary['poses_recovered']} "
                f"reseed={hw_summary['reseed_count']} | avg={hw_summary['avg_total_ms']:.2f} ms ({hw_summary['avg_fps']:.2f} FPS)"
            )
            print(
                f"Stage med: PL_extract={ext_med:.2f}ms | PS_prep={prep_med:.2f}ms | "
                f"PL_match={mat_med:.2f}ms | PS_pose={pose_med:.2f}ms | status={hw_summary['status_counts']}"
            )

    if args.out_plot:
        _save_plot(Path(args.out_plot), m)
        print(f"[SAVED:plot] {args.out_plot}")

    if args.out_json:
        out_path = Path(args.out_json)
        os.makedirs(out_path.parent.resolve(), exist_ok=True)
        payload = {k: v for k, v in m.items() if not k.startswith("_")}
        if hw_summary is not None:
            payload["kr260_hw"] = hw_summary
        with open(out_path, "w", encoding="utf-8") as fh:
            json.dump(payload, fh, indent=2)
        print(f"[SAVED:json] {args.out_json}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
