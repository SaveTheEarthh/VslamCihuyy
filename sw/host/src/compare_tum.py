#!/usr/bin/env python3
"""Compare one or more VSLAM TUM trajectories against groundtruth.txt.

Produces:
  1. Overall accuracy & KR260 hardware speed comparison table
  2. Per-axis (X, Y, Z) Pearson correlation & RMSE vs ground truth
  3. Top-5 peak-ATE timestamps per run
  4. Optional 4-panel timeline plot (`tum_compare_axes.png`) & zero-CDN
     interactive 3D HTML5 Canvas viewer (`tum_compare_3d.html`) via `--out-dir`.
"""

from __future__ import annotations

import argparse
import json
import os
import statistics
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

_SRC_DIR = os.path.dirname(os.path.abspath(__file__))
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from eval_tum_ate import _load_tum_trajectory, associate_trajectories, compute_metrics

_RUN_COLORS = ["#f97316", "#38bdf8", "#a855f7", "#eab308", "#ec4899"]


def _parse_run_spec(spec: str) -> Tuple[str, Path, Optional[Path]]:
    parts = spec.split(":", 2)
    if len(parts) < 2 or not parts[0].strip() or not parts[1].strip():
        raise ValueError(f"Invalid --run '{spec}'; expected 'LABEL:TRAJ_TXT[:RUN_JSON]'")
    label = parts[0].strip()
    traj_path = Path(parts[1].strip())
    json_path = Path(parts[2].strip()) if len(parts) == 3 and parts[2].strip() else None
    return label, traj_path, json_path


def _pearson_r(a: np.ndarray, b: np.ndarray) -> float:
    if len(a) < 2:
        return float("nan")
    sa = float(np.std(a))
    sb = float(np.std(b))
    if sa < 1e-12 or sb < 1e-12:
        return float("nan")
    return float(np.corrcoef(a, b)[0, 1])


def _load_hw_stats(json_path: Optional[Path]) -> Optional[Dict[str, float]]:
    if json_path is None:
        return None
    with open(json_path, encoding="utf-8") as fh:
        rj = json.load(fh)
    fr = rj.get("frames", [])
    if not fr:
        return None
    ext_med = statistics.median(float(f["extract_ms"]) for f in fr)
    prep_med = statistics.median(float(f["ps_prep_ms"]) for f in fr)
    mat_vals = [float(f["match_ms"]) for f in fr[1:]]
    mat_med = statistics.median(mat_vals) if mat_vals else 0.0
    pose_vals = [float(f["pose_ms"]) for f in fr if f.get("pose_ok")]
    pose_med = statistics.median(pose_vals) if pose_vals else 0.0
    avg_ms = float(rj.get("avg_total_ms") or statistics.mean(float(f["total_ms"]) for f in fr))
    avg_fps = float(rj.get("avg_fps") or (1000.0 / avg_ms if avg_ms > 0.0 else 0.0))
    return {
        "fps": avg_fps,
        "avg_ms": avg_ms,
        "ext_ms": ext_med,
        "prep_ms": prep_med,
        "mat_ms": mat_med,
        "pose_ms": pose_med,
    }


def _evaluate_run(
    label: str,
    traj_path: Path,
    json_path: Optional[Path],
    gt_poses: List[Tuple[float, np.ndarray, np.ndarray]],
    max_diff: float,
    se3_only: bool,
    rpe_delta: int,
) -> Dict[str, Any]:
    est_poses = _load_tum_trajectory(traj_path)
    matches = associate_trajectories(gt_poses, est_poses, max_diff=max_diff)
    if len(matches) < 3:
        raise RuntimeError(
            f"Run '{label}' matched only {len(matches)} poses within max_diff={max_diff}s "
            f"(GT={len(gt_poses)}, EST={len(est_poses)})"
        )
    m = compute_metrics(matches, se3_only=se3_only, rpe_delta=rpe_delta)
    gt_xyz = m["_gt_xyz"]
    est_al = m["_est_aligned"]
    axis_stats: Dict[str, Dict[str, float]] = {}
    for idx, axis in enumerate(("X", "Y", "Z")):
        err = gt_xyz[:, idx] - est_al[:, idx]
        axis_stats[axis] = {
            "r": _pearson_r(gt_xyz[:, idx], est_al[:, idx]),
            "rmse_m": float(np.sqrt(np.mean(err * err))),
        }
    return {
        "label": label,
        "traj_path": str(traj_path),
        "est_count": len(est_poses),
        "metrics": m,
        "matches_ts": np.array([x[0] for x in matches], dtype=np.float64),
        "axis_stats": axis_stats,
        "hw": _load_hw_stats(json_path),
    }


def _print_report(
    gt_path: Path,
    gt_poses: List[Tuple[float, np.ndarray, np.ndarray]],
    runs: List[Dict[str, Any]],
) -> None:
    print("=== TUM GROUNDTRUTH COMPARISON ===")
    print(f"Groundtruth: {gt_path} (poses={len(gt_poses)})")
    print()

    hdr = (
        f"{'Run':<16} | {'Match':>5} | {'Scale':>8} | {'ATE RMSE':>8} | {'ATE Med':>7} | "
        f"{'ATE Max':>7} | {'ATE%':>5} | {'RPE mm':>6} | {'RPE deg':>7} | {'FPS':>5} | {'Stage med (ext/prep/mat/pose ms)'}"
    )
    print(hdr)
    print("-" * len(hdr))
    for r in runs:
        m = r["metrics"]
        hw = r["hw"]
        fps_s = f"{hw['fps']:5.2f}" if hw else "  n/a"
        stg_s = (
            f"{hw['ext_ms']:.1f} / {hw['prep_ms']:.1f} / {hw['mat_ms']:.1f} / {hw['pose_ms']:.1f}"
            if hw
            else "n/a"
        )
        print(
            f"{r['label']:<16} | {m['matched_poses']:5d} | {m['scale']:8.5f} | "
            f"{m['ate_rmse_m']:7.4f}m | {m['ate_median_m']:6.4f}m | {m['ate_max_m']:6.4f}m | "
            f"{m['ate_pct_of_path']:4.2f}% | {1000.0 * m['rpe_trans_rmse_m']:6.2f} | "
            f"{m['rpe_rot_rmse_deg']:7.3f} | {fps_s} | {stg_s}"
        )

    print()
    print("--- PER-AXIS ACCURACY VS GROUNDTRUTH (Pearson r / RMSE) ---")
    for r in runs:
        ax = r["axis_stats"]
        parts = [
            f"{a}: r={ax[a]['r']:+.3f} RMSE={ax[a]['rmse_m']:.4f}m"
            for a in ("X", "Y", "Z")
        ]
        print(f"  {r['label']:<16}: " + " | ".join(parts))

    print()
    print("--- TOP 5 PEAK-ATE MOMENTS PER RUN ---")
    for r in runs:
        m = r["metrics"]
        ate_err = m["_ate_err"]
        ts_abs = r["matches_ts"]
        ts_rel = m["_ts_rel"]
        gt_xyz = m["_gt_xyz"]
        est_al = m["_est_aligned"]
        top_idx = np.argsort(ate_err)[::-1][:5]
        print(f"  [{r['label']}]")
        for idx in top_idx:
            g = gt_xyz[idx]
            e = est_al[idx]
            print(
                f"    t={ts_rel[idx]:5.2f}s (ts={ts_abs[idx]:.3f}) ATE={ate_err[idx]:.4f}m | "
                f"GT=({g[0]:+.3f},{g[1]:+.3f},{g[2]:+.3f}) vs Est=({e[0]:+.3f},{e[1]:+.3f},{e[2]:+.3f})"
            )


def _save_axes_png(
    out_png: Path,
    gt_poses: List[Tuple[float, np.ndarray, np.ndarray]],
    runs: List[Dict[str, Any]],
) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t0 = runs[0]["matches_ts"][0]
    gt_t = np.array([p[0] - t0 for p in gt_poses], dtype=np.float64)
    gt_xyz = np.vstack([p[1] for p in gt_poses])

    os.makedirs(out_png.parent.resolve(), exist_ok=True)
    fig, axes = plt.subplots(4, 1, figsize=(12, 10), sharex=True)

    for ax_i, ax_name in enumerate(("X [m]", "Y [m]", "Z [m]")):
        axes[ax_i].plot(gt_t, gt_xyz[:, ax_i], color="#111827", linewidth=1.8, label="Groundtruth")
        for r_i, r in enumerate(runs):
            m = r["metrics"]
            t_r = r["matches_ts"] - t0
            col = _RUN_COLORS[r_i % len(_RUN_COLORS)]
            ax_key = ax_name[0]
            r_corr = r["axis_stats"][ax_key]["r"]
            lbl = f"{r['label']} (r={r_corr:+.2f}, RMSE={r['axis_stats'][ax_key]['rmse_m']:.3f}m)"
            axes[ax_i].plot(t_r, m["_est_aligned"][:, ax_i], color=col, linewidth=1.3, alpha=0.9, label=lbl)
        axes[ax_i].set_ylabel(ax_name)
        axes[ax_i].grid(True, alpha=0.3)
        axes[ax_i].legend(loc="upper right", fontsize=8)
    axes[0].set_title("Per-Axis Trajectory & Error vs TUM Groundtruth (Sim(3)-Aligned)")

    for r_i, r in enumerate(runs):
        m = r["metrics"]
        t_r = r["matches_ts"] - t0
        col = _RUN_COLORS[r_i % len(_RUN_COLORS)]
        axes[3].plot(t_r, m["_ate_err"], color=col, linewidth=1.3, label=f"{r['label']} ATE RMSE={m['ate_rmse_m']:.4f}m")
        axes[3].axhline(m["ate_rmse_m"], color=col, linestyle="--", linewidth=0.9, alpha=0.7)
    axes[3].set_ylabel("ATE [m]")
    axes[3].set_xlabel("Time since first matched frame [s]")
    axes[3].grid(True, alpha=0.3)
    axes[3].legend(loc="upper right", fontsize=8)

    plt.tight_layout()
    plt.savefig(out_png, dpi=150)
    plt.close(fig)


def _save_3d_html(
    out_html: Path,
    gt_poses: List[Tuple[float, np.ndarray, np.ndarray]],
    runs: List[Dict[str, Any]],
) -> None:
    t0 = runs[0]["matches_ts"][0]
    gt_step = max(1, len(gt_poses) // 1000)
    gt_pts = [
        [round(float(p[1][0]), 4), round(float(p[1][1]), 4), round(float(p[1][2]), 4), round(float(p[0] - t0), 3)]
        for p in gt_poses[::gt_step]
    ]

    all_xyz = [np.vstack([p[1] for p in gt_poses])]
    runs_payload: List[Dict[str, Any]] = []
    for r_i, r in enumerate(runs):
        m = r["metrics"]
        est_al = m["_est_aligned"]
        gt_matched = m["_gt_xyz"]
        ts_rel = r["matches_ts"] - t0
        ate_err = m["_ate_err"]
        all_xyz.append(est_al)
        pts = [
            [
                round(float(est_al[i, 0]), 4),
                round(float(est_al[i, 1]), 4),
                round(float(est_al[i, 2]), 4),
                round(float(gt_matched[i, 0]), 4),
                round(float(gt_matched[i, 1]), 4),
                round(float(gt_matched[i, 2]), 4),
                round(float(ts_rel[i]), 3),
                round(float(ate_err[i]), 4),
            ]
            for i in range(len(est_al))
        ]
        runs_payload.append(
            {
                "label": r["label"],
                "color": _RUN_COLORS[r_i % len(_RUN_COLORS)],
                "ate_rmse_m": round(float(m["ate_rmse_m"]), 4),
                "scale": round(float(m["scale"]), 6),
                "pts": pts,
            }
        )

    stacked = np.vstack(all_xyz)
    center = [round(float(v), 4) for v in np.mean(stacked, axis=0)]
    span = max(0.2, float(np.max(np.ptp(stacked, axis=0))))
    max_t = round(float(max(r["pts"][-1][6] for r in runs_payload)), 2)

    data_json = json.dumps({"gt": gt_pts, "runs": runs_payload, "center": center, "span": round(span, 4), "max_t": max_t})

    html = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>TUM 3D Trajectory Comparison</title>
<style>
  html, body {{ margin: 0; padding: 0; width: 100%; height: 100%; overflow: hidden; background: #0d1117; color: #e6edf3; font-family: ui-sans-serif, system-ui, sans-serif; }}
  canvas {{ display: block; width: 100%; height: 100%; cursor: grab; }}
  canvas:active {{ cursor: grabbing; }}
  #hud {{ position: fixed; top: 12px; left: 12px; background: rgba(13,17,23,0.88); border: 1px solid #30363d; border-radius: 8px; padding: 10px 14px; font-size: 12px; line-height: 1.5; max-width: 360px; user-select: none; }}
  #hud h1 {{ margin: 0 0 6px; font-size: 13px; color: #58a6ff; }}
  .row {{ display: flex; flex-wrap: wrap; gap: 6px; align-items: center; margin-top: 6px; }}
  button {{ background: #21262d; color: #e6edf3; border: 1px solid #30363d; border-radius: 5px; padding: 3px 8px; font-size: 12px; cursor: pointer; }}
  button:hover {{ background: #30363d; border-color: #8b949e; }}
  label {{ display: inline-flex; align-items: center; gap: 4px; cursor: pointer; }}
  input[type=range] {{ width: 180px; accent-color: #58a6ff; }}
  .swatch {{ display: inline-block; width: 10px; height: 10px; border-radius: 2px; margin-right: 4px; }}
  .muted {{ color: #8b949e; font-size: 11px; margin-top: 4px; }}
</style>
</head>
<body>
<canvas id="cv"></canvas>
<div id="hud">
  <h1>TUM Groundtruth 3D Comparison</h1>
  <div id="legend"></div>
  <div class="row">
    <button onclick="setView('3d')">3D</button>
    <button onclick="setView('top')">Top (X-Y)</button>
    <button onclick="setView('side')">Side (X-Z)</button>
    <button onclick="setView('front')">Front (Y-Z)</button>
  </div>
  <div class="row">
    <label><input type="checkbox" id="showGt" checked>Groundtruth</label>
    <label><input type="checkbox" id="showErr" checked>Error links</label>
  </div>
  <div class="row">
    <span>Time:</span>
    <input type="range" id="timeSlider" min="0" max="{max_t}" step="0.05" value="{max_t}">
    <span id="timeLabel">{max_t:.2f}s</span>
  </div>
  <div id="scrubInfo" class="muted">Drag to orbit &bull; Scroll to zoom</div>
</div>
<script>
const DATA = {data_json};
const cv = document.getElementById('cv');
const ctx = cv.getContext('2d');
let yaw = 0.65, pitch = 0.45, zoom = 1.0, drag = false, lx = 0, ly = 0;
let curT = DATA.max_t;

const legendDiv = document.getElementById('legend');
let legHtml = '<div><span class="swatch" style="background:#22c55e"></span>Groundtruth</div>';
DATA.runs.forEach((r, idx) => {{
  legHtml += `<div><label><input type="checkbox" class="runToggle" data-idx="${{idx}}" checked><span class="swatch" style="background:${{r.color}}"></span>${{r.label}} (RMSE=${{r.ate_rmse_m}}m)</label></div>`;
}});
legendDiv.innerHTML = legHtml;

function setView(v) {{
  if (v === 'top') {{ yaw = 0.0; pitch = 1.5707; }}
  else if (v === 'side') {{ yaw = 0.0; pitch = 0.0; }}
  else if (v === 'front') {{ yaw = 1.5707; pitch = 0.0; }}
  else {{ yaw = 0.65; pitch = 0.45; }}
  draw();
}}

function project(x, y, z) {{
  const cx = x - DATA.center[0], cy = y - DATA.center[1], cz = z - DATA.center[2];
  const cyaw = Math.cos(yaw), syaw = Math.sin(yaw);
  const x1 = cyaw * cx - syaw * cy;
  const y1 = syaw * cx + cyaw * cy;
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const y2 = cp * cz - sp * y1;
  const depth = sp * cz + cp * y1;
  const s = (Math.min(cv.width, cv.height) * 0.7 / DATA.span) * zoom;
  return [cv.width * 0.5 + x1 * s, cv.height * 0.5 - y2 * s, depth];
}}

function nearestIdx(pts, t) {{
  let best = 0;
  for (let i = 0; i < pts.length; i++) {{
    if (pts[i][6] <= t) best = i;
    else break;
  }}
  return best;
}}

function draw() {{
  cv.width = window.innerWidth;
  cv.height = window.innerHeight;
  ctx.clearRect(0, 0, cv.width, cv.height);

  const toggles = [...document.querySelectorAll('.runToggle')].map(el => el.checked);
  const showGt = document.getElementById('showGt').checked;
  const showErr = document.getElementById('showErr').checked;

  // Draw GT curve
  if (showGt && DATA.gt.length > 1) {{
    ctx.strokeStyle = '#22c55e';
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    let started = false;
    for (const p of DATA.gt) {{
      if (p[3] > curT) break;
      const [sx, sy] = project(p[0], p[1], p[2]);
      if (!started) {{ ctx.moveTo(sx, sy); started = true; }}
      else ctx.lineTo(sx, sy);
    }}
    ctx.stroke();
  }}

  let infoParts = [];
  DATA.runs.forEach((r, idx) => {{
    if (!toggles[idx] || r.pts.length < 2) return;
    const endI = nearestIdx(r.pts, curT);
    if (showErr) {{
      ctx.strokeStyle = 'rgba(248, 81, 73, 0.25)';
      ctx.lineWidth = 1.0;
      const step = Math.max(1, Math.floor(r.pts.length / 120));
      ctx.beginPath();
      for (let i = 0; i <= endI; i += step) {{
        const p = r.pts[i];
        const [ex, ey] = project(p[0], p[1], p[2]);
        const [gx, gy] = project(p[3], p[4], p[5]);
        ctx.moveTo(ex, ey);
        ctx.lineTo(gx, gy);
      }}
      ctx.stroke();
    }}
    ctx.strokeStyle = r.color;
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    for (let i = 0; i <= endI; i++) {{
      const p = r.pts[i];
      const [sx, sy] = project(p[0], p[1], p[2]);
      if (i === 0) ctx.moveTo(sx, sy);
      else ctx.lineTo(sx, sy);
    }}
    ctx.stroke();

    const cur = r.pts[endI];
    const [cx, cy] = project(cur[0], cur[1], cur[2]);
    const [gx, gy] = project(cur[3], cur[4], cur[5]);
    ctx.fillStyle = r.color;
    ctx.beginPath(); ctx.arc(cx, cy, 5, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = '#22c55e';
    ctx.beginPath(); ctx.arc(gx, gy, 4, 0, Math.PI * 2); ctx.fill();
    infoParts.push(`${{r.label}}: ATE=${{cur[7].toFixed(3)}}m`);
  }});

  document.getElementById('scrubInfo').textContent = infoParts.length ? infoParts.join(' | ') : 'Drag to orbit • Scroll to zoom';
}}

cv.addEventListener('mousedown', e => {{ drag = true; lx = e.clientX; ly = e.clientY; }});
window.addEventListener('mouseup', () => {{ drag = false; }});
window.addEventListener('mousemove', e => {{
  if (!drag) return;
  yaw += (e.clientX - lx) * 0.008;
  pitch = Math.max(-1.57, Math.min(1.57, pitch + (e.clientY - ly) * 0.008));
  lx = e.clientX; ly = e.clientY;
  draw();
}});
cv.addEventListener('wheel', e => {{
  e.preventDefault();
  zoom = Math.max(0.2, Math.min(10.0, zoom * (e.deltaY < 0 ? 1.12 : 0.89)));
  draw();
}}, {{ passive: false }});
document.getElementById('timeSlider').addEventListener('input', e => {{
  curT = parseFloat(e.target.value);
  document.getElementById('timeLabel').textContent = curT.toFixed(2) + 's';
  draw();
}});
document.querySelectorAll('input[type=checkbox]').forEach(el => el.addEventListener('change', draw));
window.addEventListener('resize', draw);
draw();
</script>
</body>
</html>
"""
    os.makedirs(out_html.parent.resolve(), exist_ok=True)
    with open(out_html, "w", encoding="utf-8") as fh:
        fh.write(html)


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Compare TUM trajectories vs groundtruth.txt with plots & 3D HTML")
    ap.add_argument("--gt", required=True, help="Path to TUM groundtruth.txt")
    ap.add_argument(
        "--run",
        action="append",
        required=True,
        help="Run spec 'LABEL:TRAJ_TXT[:RUN_JSON]' (repeatable for multi-run comparison)",
    )
    ap.add_argument("--max-diff", type=float, default=0.02, help="Max timestamp association gap in s (default 0.02)")
    ap.add_argument("--se3", action="store_true", help="Align with rigid SE(3) (s=1.0) instead of Sim(3)")
    ap.add_argument("--rpe-delta", type=int, default=1, help="Frame delta for RPE (default 1)")
    ap.add_argument("--out-dir", default=None, help="Optional directory to write tum_compare_axes.png & tum_compare_3d.html")
    args = ap.parse_args(argv)

    gt_path = Path(args.gt)
    gt_poses = _load_tum_trajectory(gt_path)
    if not gt_poses:
        raise RuntimeError(f"No poses loaded from groundtruth '{gt_path}'")

    runs: List[Dict[str, Any]] = []
    for spec in args.run:
        label, traj_path, json_path = _parse_run_spec(spec)
        runs.append(_evaluate_run(label, traj_path, json_path, gt_poses, args.max_diff, args.se3, args.rpe_delta))

    _print_report(gt_path, gt_poses, runs)

    if args.out_dir:
        out_dir = Path(args.out_dir)
        out_png = out_dir / "tum_compare_axes.png"
        out_html = out_dir / "tum_compare_3d.html"
        _save_axes_png(out_png, gt_poses, runs)
        _save_3d_html(out_html, gt_poses, runs)
        print()
        print(f"[SAVED:axes] {out_png}")
        print(f"[SAVED:3d]   {out_html}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
