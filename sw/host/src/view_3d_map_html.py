#!/usr/bin/env python3
"""Generate a self-contained, offline interactive 3D Point-Cloud + Trajectory HTML viewer.

Reads an ASCII .ply (x y z [r g b]) and optional TUM-format camera / keyframe trajectories.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np


def _to_world_cv(pts: np.ndarray, cv_axes: bool) -> np.ndarray:
    """OpenCV camera coords (x_right, y_down, z_fwd) -> intuitive world (X=x, Y=z_fwd, Z=-y_down)."""
    if not cv_axes or len(pts) == 0:
        return pts
    return np.column_stack([pts[:, 0], pts[:, 2], -pts[:, 1]])


def _load_ply(path: Path) -> Tuple[np.ndarray, np.ndarray]:
    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    props: List[str] = []
    n_verts = 0
    hdr_end = -1
    for idx, line in enumerate(lines):
        s = line.strip()
        if s.startswith("element vertex"):
            n_verts = int(s.split()[-1])
        elif s.startswith("property"):
            props.append(s.split()[-1])
        elif s == "end_header":
            hdr_end = idx + 1
            break
    if hdr_end < 0:
        raise ValueError(f"Invalid PLY header in {path}")

    has_rgb = all(c in props for c in ("red", "green", "blue"))
    ix, iy, iz = props.index("x"), props.index("y"), props.index("z")
    ir = props.index("red") if has_rgb else -1
    ig = props.index("green") if has_rgb else -1
    ib = props.index("blue") if has_rgb else -1

    xyz: List[List[float]] = []
    rgb: List[List[int]] = []
    end = min(len(lines), hdr_end + n_verts) if n_verts > 0 else len(lines)
    for line in lines[hdr_end:end]:
        parts = line.split()
        if len(parts) < 3:
            continue
        x, y, z = float(parts[ix]), float(parts[iy]), float(parts[iz])
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            continue
        xyz.append([x, y, z])
        if has_rgb and len(parts) > max(ir, ig, ib):
            rgb.append([int(float(parts[ir])), int(float(parts[ig])), int(float(parts[ib]))])
        else:
            rgb.append([120, 200, 255])

    if not xyz:
        return np.zeros((0, 3), dtype=np.float64), np.zeros((0, 3), dtype=np.uint8)
    return np.array(xyz, dtype=np.float64), np.clip(np.array(rgb, dtype=np.int32), 0, 255).astype(np.uint8)


def _quat_to_forward_up(qx: float, qy: float, qz: float, qw: float, cv_axes: bool) -> Tuple[np.ndarray, np.ndarray]:
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 0.0:
        fwd = np.array([0.0, 0.0, 1.0])
        up = np.array([0.0, -1.0, 0.0])
    else:
        x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm
        R = np.array([
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ])
        fwd = R @ np.array([0.0, 0.0, 1.0])
        up = R @ np.array([0.0, -1.0, 0.0])
    if cv_axes:
        fwd = np.array([fwd[0], fwd[2], -fwd[1]])
        up = np.array([up[0], up[2], -up[1]])
    return fwd, up


def _load_tum_traj(path: Optional[Path], cv_axes: bool) -> Tuple[List[List[float]], float]:
    if path is None or not path.exists():
        return [], 0.0
    rows: List[List[float]] = []
    t0: Optional[float] = None
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        p = s.split()
        if len(p) < 8:
            continue
        vals = [float(v) for v in p[:8]]
        if not all(math.isfinite(v) for v in vals):
            continue
        if t0 is None:
            t0 = vals[0]
        pos = _to_world_cv(np.array([[vals[1], vals[2], vals[3]]]), cv_axes)[0]
        fwd, up = _quat_to_forward_up(vals[4], vals[5], vals[6], vals[7], cv_axes)
        rows.append([
            round(float(pos[0]), 4), round(float(pos[1]), 4), round(float(pos[2]), 4),
            round(vals[0] - t0, 3),
            round(float(fwd[0]), 4), round(float(fwd[1]), 4), round(float(fwd[2]), 4),
            round(float(up[0]), 4), round(float(up[1]), 4), round(float(up[2]), 4),
        ])
    dist = 0.0
    for i in range(1, len(rows)):
        dx = rows[i][0] - rows[i - 1][0]
        dy = rows[i][1] - rows[i - 1][1]
        dz = rows[i][2] - rows[i - 1][2]
        dist += math.sqrt(dx * dx + dy * dy + dz * dz)
    return rows, dist


def build_html(
    ply_path: Path,
    traj_path: Optional[Path],
    kf_traj_path: Optional[Path],
    out_html: Path,
    title: str,
    max_points: int,
    clip_pct: float,
    cv_axes: bool,
) -> Dict[str, Any]:
    raw_xyz, raw_rgb = _load_ply(ply_path)
    pts_w = _to_world_cv(raw_xyz, cv_axes)
    traj_rows, path_len = _load_tum_traj(traj_path, cv_axes)
    kf_rows, _ = _load_tum_traj(kf_traj_path, cv_axes)

    total_loaded = len(pts_w)
    if len(pts_w) > 10 and clip_pct > 0.0:
        lo = np.percentile(pts_w, clip_pct, axis=0)
        hi = np.percentile(pts_w, 100.0 - clip_pct, axis=0)
        pad = 0.25 * np.maximum(1e-3, hi - lo)
        mask = np.all((pts_w >= lo - pad) & (pts_w <= hi + pad), axis=1)
        if np.sum(mask) >= 5:
            pts_w = pts_w[mask]
            raw_rgb = raw_rgb[mask]

    if max_points > 0 and len(pts_w) > max_points:
        step = max(1, len(pts_w) // max_points)
        pts_w = pts_w[::step][:max_points]
        raw_rgb = raw_rgb[::step][:max_points]

    frame_srcs: List[np.ndarray] = []
    if len(pts_w) > 0:
        frame_srcs.append(pts_w)
    if traj_rows:
        frame_srcs.append(np.array([[r[0], r[1], r[2]] for r in traj_rows]))
    if kf_rows:
        frame_srcs.append(np.array([[r[0], r[1], r[2]] for r in kf_rows]))
    if not frame_srcs:
        raise RuntimeError("No valid 3D points or trajectory poses to render.")

    stacked = np.vstack(frame_srcs)
    center = [round(float(v), 4) for v in np.median(stacked, axis=0)]
    q_lo = np.percentile(stacked, 2.0, axis=0)
    q_hi = np.percentile(stacked, 98.0, axis=0)
    span = max(0.5, float(np.max(q_hi - q_lo)))
    z_min = float(np.min(pts_w[:, 2])) if len(pts_w) > 0 else 0.0
    z_max = float(np.max(pts_w[:, 2])) if len(pts_w) > 0 else 1.0

    pts_payload = [
        [
            round(float(pts_w[i, 0]), 4),
            round(float(pts_w[i, 1]), 4),
            round(float(pts_w[i, 2]), 4),
            int(raw_rgb[i, 0]),
            int(raw_rgb[i, 1]),
            int(raw_rgb[i, 2]),
        ]
        for i in range(len(pts_w))
    ]

    payload = {
        "pts": pts_payload,
        "traj": traj_rows,
        "kf": kf_rows,
        "center": center,
        "span": round(span, 4),
        "zMin": round(z_min, 4),
        "zMax": round(max(z_min + 1e-3, z_max), 4),
    }

    html = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>{title}</title>
<style>
  html, body {{ margin: 0; padding: 0; width: 100%; height: 100%; overflow: hidden; background: #0b0f17; color: #e6edf3; font-family: ui-sans-serif, system-ui, sans-serif; }}
  canvas {{ display: block; width: 100%; height: 100%; cursor: grab; }}
  canvas:active {{ cursor: grabbing; }}
  #hud {{ position: fixed; top: 12px; left: 12px; background: rgba(13,17,23,0.9); border: 1px solid #30363d; border-radius: 8px; padding: 10px 14px; font-size: 12px; line-height: 1.5; max-width: 370px; user-select: none; }}
  #hud h1 {{ margin: 0 0 4px; font-size: 13px; color: #58a6ff; }}
  .row {{ display: flex; flex-wrap: wrap; gap: 6px; align-items: center; margin-top: 6px; }}
  button, select {{ background: #21262d; color: #e6edf3; border: 1px solid #30363d; border-radius: 5px; padding: 3px 8px; font-size: 12px; cursor: pointer; }}
  button:hover, select:hover {{ background: #30363d; border-color: #8b949e; }}
  label {{ display: inline-flex; align-items: center; gap: 4px; cursor: pointer; }}
  input[type=range] {{ width: 140px; accent-color: #58a6ff; }}
  .muted {{ color: #8b949e; font-size: 11px; margin-top: 4px; }}
</style>
</head>
<body>
<canvas id="cv"></canvas>
<div id="hud">
  <h1>{title}</h1>
  <div id="stats" class="muted">Points: {len(pts_payload)} (of {total_loaded}) | Poses: {len(traj_rows)} | KFs: {len(kf_rows)} | Path: {path_len:.2f} m</div>
  <div class="row">
    <button onclick="setView('3d')">3D</button>
    <button onclick="setView('top')">Top (X-Y)</button>
    <button onclick="setView('front')">Front (X-Z)</button>
    <button onclick="setView('side')">Side (Y-Z)</button>
    <button onclick="setView('reset')">Reset</button>
  </div>
  <div class="row">
    Color:
    <select id="colorMode">
      <option value="rgb">RGB (True Color)</option>
      <option value="z">Height (Z)</option>
      <option value="dist">Distance</option>
    </select>
    Size: <input type="range" id="ptSize" min="1" max="6" step="0.5" value="2.5" style="width:75px;">
  </div>
  <div class="row">
    <label><input type="checkbox" id="showPts" checked>Points</label>
    <label><input type="checkbox" id="showPath" checked>Path</label>
    <label><input type="checkbox" id="showKf" checked>KFs</label>
    <label><input type="checkbox" id="showCam" checked>Frustum</label>
    <label><input type="checkbox" id="showGrid" checked>Grid</label>
  </div>
  <div class="row" id="timeRow">
    <button id="playBtn">Play</button>
    <input type="range" id="timeSlider" min="0" max="1" step="1" value="0">
    <span id="timeLabel">0.0s</span>
  </div>
  <div class="muted">Left-drag: orbit | Right/Shift-drag: pan | Scroll: zoom</div>
</div>
<script>
const DATA = {json.dumps(payload)};
const cv = document.getElementById('cv');
const ctx = cv.getContext('2d');
let W = 0, H = 0, DPR = Math.min(2, window.devicePixelRatio || 1);
function resize() {{
  W = window.innerWidth; H = window.innerHeight;
  cv.width = W * DPR; cv.height = H * DPR;
  ctx.setTransform(DPR, 0, 0, DPR, 0, 0);
}}
window.addEventListener('resize', () => {{ resize(); draw(); }});
resize();

const cam = {{ cx: DATA.center[0], cy: DATA.center[1], cz: DATA.center[2], yaw: -0.7, pitch: 0.45, dist: DATA.span * 1.45 }};
function setView(v) {{
  if (v === '3d') {{ cam.yaw = -0.7; cam.pitch = 0.45; }}
  else if (v === 'top') {{ cam.yaw = 0.0; cam.pitch = 1.56; }}
  else if (v === 'front') {{ cam.yaw = 0.0; cam.pitch = 0.0; }}
  else if (v === 'side') {{ cam.yaw = 1.5708; cam.pitch = 0.0; }}
  else if (v === 'reset') {{ cam.cx = DATA.center[0]; cam.cy = DATA.center[1]; cam.cz = DATA.center[2]; cam.yaw = -0.7; cam.pitch = 0.45; cam.dist = DATA.span * 1.45; }}
  draw();
}}

function project(x, y, z) {{
  const dx = x - cam.cx, dy = y - cam.cy, dz = z - cam.cz;
  const cy = Math.cos(cam.yaw), sy = Math.sin(cam.yaw);
  const cp = Math.cos(cam.pitch), sp = Math.sin(cam.pitch);
  const rx = cy * dx - sy * dy;
  const ry0 = sy * dx + cy * dy;
  const rz = cp * ry0 - sp * dz;
  const ry = sp * ry0 + cp * dz;
  const zc = rz + cam.dist;
  if (zc <= 0.02 * DATA.span) return null;
  const f = (Math.min(W, H) * 0.9) / zc;
  return [W * 0.5 + rx * f, H * 0.5 - ry * f, zc];
}}

function rainbow(t) {{
  const u = Math.max(0, Math.min(1, t));
  const r = Math.round(255 * Math.min(1, Math.max(0, 1.5 - Math.abs(4 * u - 3))));
  const g = Math.round(255 * Math.min(1, Math.max(0, 1.5 - Math.abs(4 * u - 2))));
  const b = Math.round(255 * Math.min(1, Math.max(0, 1.5 - Math.abs(4 * u - 1))));
  return `rgb(${{r}},${{g}},${{b}})`;
}}

const timeSlider = document.getElementById('timeSlider');
const timeLabel = document.getElementById('timeLabel');
if (DATA.traj.length > 0) {{
  timeSlider.max = String(DATA.traj.length - 1);
  timeSlider.value = String(DATA.traj.length - 1);
  timeLabel.textContent = DATA.traj[DATA.traj.length - 1][3].toFixed(1) + 's';
}} else {{
  document.getElementById('timeRow').style.display = 'none';
}}

let playing = false, rafId = null;
const playBtn = document.getElementById('playBtn');
playBtn.onclick = () => {{
  playing = !playing;
  playBtn.textContent = playing ? 'Pause' : 'Play';
  if (playing) {{
    if (Number(timeSlider.value) >= DATA.traj.length - 1) timeSlider.value = '0';
    const step = () => {{
      if (!playing) return;
      let v = Number(timeSlider.value) + 1;
      if (v >= DATA.traj.length) {{ playing = false; playBtn.textContent = 'Play'; draw(); return; }}
      timeSlider.value = String(v);
      timeLabel.textContent = DATA.traj[v][3].toFixed(1) + 's';
      draw();
      rafId = requestAnimationFrame(step);
    }};
    rafId = requestAnimationFrame(step);
  }} else if (rafId) cancelAnimationFrame(rafId);
}};
timeSlider.oninput = () => {{
  const v = Number(timeSlider.value);
  if (DATA.traj[v]) timeLabel.textContent = DATA.traj[v][3].toFixed(1) + 's';
  draw();
}};
['colorMode','ptSize','showPts','showPath','showKf','showCam','showGrid'].forEach(id => {{
  document.getElementById(id).onchange = draw;
  document.getElementById(id).oninput = draw;
}});

function drawFrustum(r) {{
  const s = DATA.span * 0.05;
  const px = r[0], py = r[1], pz = r[2];
  const fx = r[4], fy = r[5], fz = r[6];
  const ux = r[7], uy = r[8], uz = r[9];
  const rx = fy * uz - fz * uy, ry = fz * ux - fx * uz, rz = fx * uy - fy * ux;
  const cx = px + fx * s * 1.4, cy = py + fy * s * 1.4, cz = pz + fz * s * 1.4;
  const corners = [
    [cx + rx * s + ux * s * 0.75, cy + ry * s + uy * s * 0.75, cz + rz * s + uz * s * 0.75],
    [cx - rx * s + ux * s * 0.75, cy - ry * s + uy * s * 0.75, cz - rz * s + uz * s * 0.75],
    [cx - rx * s - ux * s * 0.75, cy - ry * s - uy * s * 0.75, cz - rz * s - uz * s * 0.75],
    [cx + rx * s - ux * s * 0.75, cy + ry * s - uy * s * 0.75, cz + rz * s - uz * s * 0.75],
  ];
  const p0 = project(px, py, pz);
  const pc = corners.map(c => project(c[0], c[1], c[2]));
  if (!p0 || pc.some(c => !c)) return;
  ctx.strokeStyle = '#ff7b72'; ctx.lineWidth = 1.8;
  ctx.beginPath();
  for (let i = 0; i < 4; i++) {{
    ctx.moveTo(p0[0], p0[1]); ctx.lineTo(pc[i][0], pc[i][1]);
    const j = (i + 1) % 4;
    ctx.moveTo(pc[i][0], pc[i][1]); ctx.lineTo(pc[j][0], pc[j][1]);
  }}
  ctx.stroke();
}}

function draw() {{
  ctx.fillStyle = '#0b0f17';
  ctx.fillRect(0, 0, W, H);

  if (document.getElementById('showGrid').checked) {{
    const gStep = Math.pow(10, Math.floor(Math.log10(DATA.span * 0.25)));
    const half = gStep * 5;
    const z0 = DATA.center[2] - DATA.span * 0.2;
    ctx.strokeStyle = '#1b2230'; ctx.lineWidth = 1;
    ctx.beginPath();
    for (let v = -half; v <= half + 1e-6; v += gStep) {{
      const a = project(DATA.center[0] + v, DATA.center[1] - half, z0);
      const b = project(DATA.center[0] + v, DATA.center[1] + half, z0);
      if (a && b) {{ ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); }}
      const c = project(DATA.center[0] - half, DATA.center[1] + v, z0);
      const d = project(DATA.center[0] + half, DATA.center[1] + v, z0);
      if (c && d) {{ ctx.moveTo(c[0], c[1]); ctx.lineTo(d[0], d[1]); }}
    }}
    ctx.stroke();
    const axLen = DATA.span * 0.2;
    const o = project(DATA.center[0], DATA.center[1], DATA.center[2]);
    const ax = [[axLen,0,0,'#f85149'],[0,axLen,0,'#3fb950'],[0,0,axLen,'#58a6ff']];
    if (o) ax.forEach(a => {{
      const e = project(DATA.center[0]+a[0], DATA.center[1]+a[1], DATA.center[2]+a[2]);
      if (e) {{ ctx.strokeStyle = a[3]; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(o[0],o[1]); ctx.lineTo(e[0],e[1]); ctx.stroke(); }}
    }});
  }}

  if (document.getElementById('showPts').checked && DATA.pts.length > 0) {{
    const mode = document.getElementById('colorMode').value;
    const sz = Number(document.getElementById('ptSize').value);
    const half = sz * 0.5;
    const proj = [];
    for (let i = 0; i < DATA.pts.length; i++) {{
      const p = DATA.pts[i];
      const pr = project(p[0], p[1], p[2]);
      if (pr) proj.push([pr[2], pr[0], pr[1], p]);
    }}
    proj.sort((a, b) => b[0] - a[0]);
    for (let i = 0; i < proj.length; i++) {{
      const item = proj[i], p = item[3];
      if (mode === 'rgb') ctx.fillStyle = `rgb(${{p[3]}},${{p[4]}},${{p[5]}})`;
      else if (mode === 'z') ctx.fillStyle = rainbow((p[2] - DATA.zMin) / (DATA.zMax - DATA.zMin));
      else {{
        const dd = Math.hypot(p[0]-DATA.center[0], p[1]-DATA.center[1], p[2]-DATA.center[2]);
        ctx.fillStyle = rainbow(dd / (DATA.span * 0.9));
      }}
      ctx.fillRect(item[1] - half, item[2] - half, sz, sz);
    }}
  }}

  const curIdx = DATA.traj.length > 0 ? Number(timeSlider.value) : -1;
  if (document.getElementById('showPath').checked && DATA.traj.length > 1) {{
    ctx.strokeStyle = '#58a6ff'; ctx.lineWidth = 2.2;
    ctx.beginPath();
    let started = false;
    for (let i = 0; i <= curIdx; i++) {{
      const r = DATA.traj[i];
      const pr = project(r[0], r[1], r[2]);
      if (!pr) {{ started = false; continue; }}
      if (!started) {{ ctx.moveTo(pr[0], pr[1]); started = true; }}
      else ctx.lineTo(pr[0], pr[1]);
    }}
    ctx.stroke();
  }}

  if (document.getElementById('showKf').checked && DATA.kf.length > 0) {{
    ctx.fillStyle = '#f0c674';
    for (let i = 0; i < DATA.kf.length; i++) {{
      const pr = project(DATA.kf[i][0], DATA.kf[i][1], DATA.kf[i][2]);
      if (pr) ctx.fillRect(pr[0] - 2.5, pr[1] - 2.5, 5, 5);
    }}
  }}

  if (document.getElementById('showCam').checked && curIdx >= 0 && DATA.traj[curIdx]) {{
    drawFrustum(DATA.traj[curIdx]);
  }}
}}

let drag = null;
cv.oncontextmenu = e => e.preventDefault();
cv.onmousedown = e => {{ drag = {{ x: e.clientX, y: e.clientY, pan: e.button === 2 || e.shiftKey }}; }};
window.onmouseup = () => {{ drag = null; }};
window.onmousemove = e => {{
  if (!drag) return;
  const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
  drag.x = e.clientX; drag.y = e.clientY;
  if (drag.pan) {{
    const s = cam.dist / Math.max(200, Math.min(W, H));
    const cy = Math.cos(cam.yaw), sy = Math.sin(cam.yaw);
    cam.cx -= (cy * dx - sy * dy) * s;
    cam.cy += (sy * dx + cy * dy) * s;
  }} else {{
    cam.yaw -= dx * 0.007;
    cam.pitch = Math.max(-1.56, Math.min(1.56, cam.pitch + dy * 0.007));
  }}
  draw();
}};
cv.onwheel = e => {{
  e.preventDefault();
  cam.dist = Math.max(0.05 * DATA.span, cam.dist * Math.exp(e.deltaY * 0.001));
  draw();
}};

draw();
</script>
</body>
</html>
"""
    out_html.parent.mkdir(parents=True, exist_ok=True)
    out_html.write_text(html, encoding="utf-8")
    return {"points_rendered": len(pts_payload), "points_total": total_loaded, "poses": len(traj_rows), "kfs": len(kf_rows)}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--ply", required=True, type=Path, help="Input ASCII .ply point cloud")
    ap.add_argument("--traj", type=Path, default=None, help="Optional TUM CameraTrajectory.txt")
    ap.add_argument("--kf-traj", type=Path, default=None, help="Optional TUM KeyFrameTrajectory.txt")
    ap.add_argument("--out", required=True, type=Path, help="Output self-contained .html")
    ap.add_argument("--title", default="KR260 VSLAM 3D Point Cloud & Trajectory")
    ap.add_argument("--max-points", type=int, default=30000)
    ap.add_argument("--clip-pct", type=float, default=2.0, help="Percentile outlier trim per axis (0 to disable)")
    ap.add_argument("--no-clip", action="store_true", help="Disable outlier percentile clipping")
    ap.add_argument("--no-cv-axes", action="store_true", help="Keep raw PLY axes without OpenCV->world remap")
    args = ap.parse_args()

    stats = build_html(
        ply_path=args.ply,
        traj_path=args.traj,
        kf_traj_path=args.kf_traj,
        out_html=args.out,
        title=args.title,
        max_points=args.max_points,
        clip_pct=0.0 if args.no_clip else args.clip_pct,
        cv_axes=not args.no_cv_axes,
    )
    print(f"[SAVED:3d_map] {args.out} points={stats['points_rendered']}/{stats['points_total']} poses={stats['poses']} kfs={stats['kfs']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
