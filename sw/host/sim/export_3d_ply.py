#!/usr/bin/env python3
"""Offline 3D PLY exporter from saved PL RTL extractor + matcher simulation outputs."""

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
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HOST_DIR, "src"))
sys.path.insert(0, os.path.join(ROOT, "common/model"))

from vslam_cfg import CFG
from orb_records import pack_matcher_job_stream, parse_frame_bin, unpack_matcher_output
from orb_backend import distribute_oct_tree, estimate_pose_and_triangulate, scale_to_level0, undistort_points
from run_full_system_video import _apply_loop_closure


def _to_cc(pts: np.ndarray, raw_cv_axes: bool) -> np.ndarray:
    """Convert OpenCV camera-world (X, Y-down, Z-fwd) to CloudCompare Z-up (X, Z, -Y)."""
    if raw_cv_axes or len(pts) == 0:
        return pts
    return np.column_stack([pts[:, 0], pts[:, 2], -pts[:, 1]])


def _write_ply_xyzrgb(path: str, xyz: np.ndarray, rgb: np.ndarray) -> None:
    """Write ASCII PLY point cloud with XYZ floats and uint8 RGB colors."""
    n = len(xyz)
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(
            "ply\n"
            "format ascii 1.0\n"
            f"element vertex {n}\n"
            "property float x\n"
            "property float y\n"
            "property float z\n"
            "property uchar red\n"
            "property uchar green\n"
            "property uchar blue\n"
            "end_header\n"
        )
        for (x, y, z), (r, g, b) in zip(xyz, rgb):
            fh.write(f"{x:.6f} {y:.6f} {z:.6f} {int(r)} {int(g)} {int(b)}\n")


def _read_ply_xyzrgb(path: str) -> Tuple[np.ndarray, np.ndarray]:
    """Read ASCII PLY point cloud with x/y/z and optional red/green/blue."""
    xyz_rows: List[List[float]] = []
    rgb_rows: List[List[int]] = []
    in_data = False
    with open(path, encoding="utf-8") as fh:
        for raw in fh:
            line = raw.strip()
            if not line:
                continue
            if not in_data:
                if line == "end_header":
                    in_data = True
                continue
            parts = line.split()
            xyz_rows.append([float(parts[0]), float(parts[1]), float(parts[2])])
            if len(parts) >= 6:
                rgb_rows.append([int(float(parts[3])), int(float(parts[4])), int(float(parts[5]))])
            else:
                rgb_rows.append([120, 200, 255])
    xyz = np.array(xyz_rows, dtype=np.float64) if xyz_rows else np.zeros((0, 3), dtype=np.float64)
    rgb = np.array(rgb_rows, dtype=np.uint8) if rgb_rows else np.zeros((0, 3), dtype=np.uint8)
    return xyz, rgb


_HTML_TEMPLATE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>__TITLE__</title>
<style>
  html, body { margin: 0; padding: 0; width: 100%; height: 100%; overflow: hidden; background: #0d1117; color: #e6edf3; font-family: ui-sans-serif, system-ui, -apple-system, Segoe UI, sans-serif; }
  canvas { display: block; width: 100%; height: 100%; cursor: grab; }
  canvas:active { cursor: grabbing; }
  #hud { position: fixed; top: 12px; left: 12px; background: rgba(13, 17, 23, 0.86); border: 1px solid #30363d; border-radius: 8px; padding: 10px 12px; font-size: 12px; line-height: 1.5; backdrop-filter: blur(6px); max-width: 330px; user-select: none; }
  #hud h1 { margin: 0 0 6px; font-size: 13px; color: #58a6ff; font-weight: 600; }
  .row { display: flex; flex-wrap: wrap; gap: 6px; align-items: center; margin-top: 6px; }
  button, select { background: #21262d; color: #e6edf3; border: 1px solid #30363d; border-radius: 5px; padding: 3px 8px; font-size: 12px; cursor: pointer; }
  button:hover { background: #30363d; border-color: #8b949e; }
  label { display: inline-flex; align-items: center; gap: 4px; cursor: pointer; }
  input[type=range] { width: 90px; accent-color: #58a6ff; }
  .muted { color: #8b949e; font-size: 11px; margin-top: 6px; }
  #legend { position: fixed; bottom: 12px; left: 12px; background: rgba(13, 17, 23, 0.82); border: 1px solid #30363d; border-radius: 6px; padding: 6px 10px; font-size: 11px; color: #c9d1d9; }
</style>
</head>
<body>
<canvas id="cv"></canvas>
<div id="hud">
  <h1>__TITLE__</h1>
  <div id="stats">__STATS__</div>
  <div class="row">
    <button onclick="setView('3d')">3D</button>
    <button onclick="setView('top')">Top</button>
    <button onclick="setView('front')">Front</button>
    <button onclick="setView('side')">Side</button>
    <button onclick="resetCam()">Reset</button>
  </div>
  <div class="row">
    <label><input type="checkbox" id="showMap" checked>Map</label>
    <label><input type="checkbox" id="showTraj" checked>Trajectory</label>
    <label><input type="checkbox" id="showGrid" checked>Grid</label>
    <label><input type="checkbox" id="showAxes" checked>Axes</label>
  </div>
  <div class="row">
    Color:
    <select id="colorMode">
      <option value="rgb" selected>Video RGB</option>
      <option value="z">Height (Z)</option>
      <option value="cyan">Cyan</option>
    </select>
    Size: <input type="range" id="ptSize" min="1" max="8" step="0.5" value="3"><span id="ptVal">3</span>
  </div>
  <div class="muted">Left-drag: Orbit &bull; Right/Shift-drag: Pan &bull; Wheel: Zoom</div>
</div>
<div id="legend">Axes: <span style="color:#ff5555">X</span> <span style="color:#55ff77">Y</span> <span style="color:#5599ff">Z</span> &nbsp;|&nbsp; Traj: <span style="color:#28ff6e">START</span> &rarr; <span style="color:#ffdc28">MID</span> &rarr; <span style="color:#ff4646">END</span></div>
<script>
const MAP_PTS = __MAP_PTS__;
const MAP_RGB = __MAP_RGB__;
const TRAJ_PTS = __TRAJ_PTS__;
const TRAJ_RGB = __TRAJ_RGB__;
const DEF_CENTER = __CENTER__;
const DEF_RAD = __RADIUS__;
const Z_MIN = __Z_MIN__;
const Z_MAX = __Z_MAX__;

const cv = document.getElementById('cv');
const ctx = cv.getContext('2d');
const elMap = document.getElementById('showMap');
const elTraj = document.getElementById('showTraj');
const elGrid = document.getElementById('showGrid');
const elAxes = document.getElementById('showAxes');
const elColor = document.getElementById('colorMode');
const elSize = document.getElementById('ptSize');
const elVal = document.getElementById('ptVal');

let yaw = -0.65, pitch = 0.55, dist = DEF_RAD * 2.4;
let cx = DEF_CENTER[0], cy = DEF_CENTER[1], cz = DEF_CENTER[2];
let dirty = true;

function resetCam() {
  cx = DEF_CENTER[0]; cy = DEF_CENTER[1]; cz = DEF_CENTER[2];
  yaw = -0.65; pitch = 0.55; dist = DEF_RAD * 2.4;
  dirty = true;
}
function setView(v) {
  if (v === '3d') { yaw = -0.65; pitch = 0.55; }
  else if (v === 'top') { yaw = 0.0; pitch = Math.PI * 0.499; }
  else if (v === 'front') { yaw = 0.0; pitch = 0.0; }
  else if (v === 'side') { yaw = -Math.PI * 0.5; pitch = 0.0; }
  dirty = true;
}

function zHeat(z) {
  const t = Math.max(0, Math.min(1, (z - Z_MIN) / Math.max(1e-6, Z_MAX - Z_MIN)));
  const r = Math.round(255 * Math.max(0, Math.min(1, 1.5 - Math.abs(4 * t - 3))));
  const g = Math.round(255 * Math.max(0, Math.min(1, 1.5 - Math.abs(4 * t - 2))));
  const b = Math.round(255 * Math.max(0, Math.min(1, 1.5 - Math.abs(4 * t - 1))));
  return 'rgb(' + r + ',' + g + ',' + b + ')';
}

function makeProj(w, h) {
  const cyw = Math.cos(yaw), syw = Math.sin(yaw);
  const cpt = Math.cos(pitch), spt = Math.sin(pitch);
  const rx = cyw, ry = syw, rz = 0;
  const fx = -cpt * syw, fy = cpt * cyw, fz = -spt;
  const ux = spt * syw, uy = -spt * cyw, uz = cpt;
  const focal = Math.min(w, h) * 0.88;
  const hw = w * 0.5, hh = h * 0.5;
  return function(p) {
    const dx = p[0] - cx, dy = p[1] - cy, dz = p[2] - cz;
    const xc = rx * dx + ry * dy + rz * dz;
    const yc = ux * dx + uy * dy + uz * dz;
    const zc = fx * dx + fy * dy + fz * dz + dist;
    if (zc <= 0.02) return null;
    const inv = focal / zc;
    return [hw + xc * inv, hh - yc * inv, zc];
  };
}

function draw() {
  dirty = false;
  const dpr = window.devicePixelRatio || 1;
  const w = Math.max(1, Math.floor(window.innerWidth * dpr));
  const h = Math.max(1, Math.floor(window.innerHeight * dpr));
  if (cv.width !== w || cv.height !== h) { cv.width = w; cv.height = h; }
  ctx.fillStyle = '#0d1117';
  ctx.fillRect(0, 0, w, h);

  const proj = makeProj(w, h);
  const ptSz = parseFloat(elSize.value) * dpr;

  if (elGrid.checked) {
    const step = Math.pow(10, Math.floor(Math.log10(Math.max(1, DEF_RAD)))) * 0.5;
    const extent = step * 10;
    ctx.strokeStyle = 'rgba(139,148,158,0.18)';
    ctx.lineWidth = dpr;
    ctx.beginPath();
    for (let i = -10; i <= 10; i++) {
      const k = i * step;
      let a = proj([cx + k, cy - extent, cz]), b = proj([cx + k, cy + extent, cz]);
      if (a && b) { ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); }
      a = proj([cx - extent, cy + k, cz]); b = proj([cx + extent, cy + k, cz]);
      if (a && b) { ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); }
    }
    ctx.stroke();
  }

  if (elAxes.checked) {
    const axLen = Math.max(0.5, DEF_RAD * 0.35);
    const o = proj([0, 0, 0]);
    const axes = [
      [[axLen, 0, 0], '#ff5555', 'X'],
      [[0, axLen, 0], '#55ff77', 'Y'],
      [[0, 0, axLen], '#5599ff', 'Z']
    ];
    if (o) {
      ctx.lineWidth = 2 * dpr;
      ctx.font = Math.round(11 * dpr) + 'px sans-serif';
      for (const [tip, col, lbl] of axes) {
        const t = proj(tip);
        if (!t) continue;
        ctx.strokeStyle = col;
        ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(t[0], t[1]); ctx.stroke();
        ctx.fillStyle = col;
        ctx.fillText(lbl, t[0] + 4, t[1] - 4);
      }
    }
  }

  if (elMap.checked && MAP_PTS.length > 0) {
    const mode = elColor.value;
    const drawList = [];
    for (let i = 0; i < MAP_PTS.length; i++) {
      const sp = proj(MAP_PTS[i]);
      if (!sp) continue;
      if (sp[0] < -20 || sp[0] > w + 20 || sp[1] < -20 || sp[1] > h + 20) continue;
      drawList.push([sp[2], sp[0], sp[1], i]);
    }
    drawList.sort((a, b) => b[0] - a[0]);
    const half = ptSz * 0.5;
    for (let k = 0; k < drawList.length; k++) {
      const item = drawList[k];
      const idx = item[3];
      if (mode === 'rgb') {
        const c = MAP_RGB[idx];
        ctx.fillStyle = 'rgb(' + c[0] + ',' + c[1] + ',' + c[2] + ')';
      } else if (mode === 'z') {
        ctx.fillStyle = zHeat(MAP_PTS[idx][2]);
      } else {
        ctx.fillStyle = '#58d5ff';
      }
      ctx.fillRect(item[1] - half, item[2] - half, ptSz, ptSz);
    }
  }

  if (elTraj.checked && TRAJ_PTS.length > 0) {
    ctx.lineWidth = Math.max(2, 2.2 * dpr);
    let prev = null;
    for (let i = 0; i < TRAJ_PTS.length; i++) {
      const sp = proj(TRAJ_PTS[i]);
      if (sp && prev) {
        const c = TRAJ_RGB[i];
        ctx.strokeStyle = 'rgb(' + c[0] + ',' + c[1] + ',' + c[2] + ')';
        ctx.beginPath(); ctx.moveTo(prev[0], prev[1]); ctx.lineTo(sp[0], sp[1]); ctx.stroke();
      }
      prev = sp;
    }
    const pStart = proj(TRAJ_PTS[0]);
    const pEnd = proj(TRAJ_PTS[TRAJ_PTS.length - 1]);
    ctx.font = 'bold ' + Math.round(11 * dpr) + 'px sans-serif';
    if (pStart) {
      ctx.fillStyle = '#28ff6e';
      ctx.beginPath(); ctx.arc(pStart[0], pStart[1], 5 * dpr, 0, Math.PI * 2); ctx.fill();
      ctx.fillText('START', pStart[0] + 7 * dpr, pStart[1] - 6 * dpr);
    }
    if (pEnd) {
      ctx.fillStyle = '#ff4646';
      ctx.beginPath(); ctx.arc(pEnd[0], pEnd[1], 5 * dpr, 0, Math.PI * 2); ctx.fill();
      ctx.fillText('END', pEnd[0] + 7 * dpr, pEnd[1] + 12 * dpr);
    }
  }
}

let dragMode = null, lastX = 0, lastY = 0;
cv.addEventListener('contextmenu', e => e.preventDefault());
cv.addEventListener('mousedown', e => {
  dragMode = (e.button === 2 || e.shiftKey) ? 'pan' : 'orbit';
  lastX = e.clientX; lastY = e.clientY;
});
window.addEventListener('mouseup', () => { dragMode = null; });
window.addEventListener('mousemove', e => {
  if (!dragMode) return;
  const dx = e.clientX - lastX, dy = e.clientY - lastY;
  lastX = e.clientX; lastY = e.clientY;
  if (dragMode === 'orbit') {
    yaw -= dx * 0.006;
    pitch = Math.max(-1.55, Math.min(1.55, pitch + dy * 0.006));
  } else {
    const scale = dist * 0.0014;
    const cyw = Math.cos(yaw), syw = Math.sin(yaw);
    const cpt = Math.cos(pitch), spt = Math.sin(pitch);
    cx += (-cyw * dx + spt * syw * dy) * scale;
    cy += (-syw * dx - spt * cyw * dy) * scale;
    cz += (cpt * dy) * scale;
  }
  dirty = true;
});
cv.addEventListener('wheel', e => {
  e.preventDefault();
  dist = Math.max(0.2, Math.min(DEF_RAD * 30, dist * Math.exp(e.deltaY * 0.001)));
  dirty = true;
}, { passive: false });
window.addEventListener('resize', () => { dirty = true; });
for (const el of [elMap, elTraj, elGrid, elAxes, elColor]) {
  el.addEventListener('change', () => { dirty = true; });
}
elSize.addEventListener('input', () => { elVal.textContent = elSize.value; dirty = true; });

(function loop() {
  if (dirty) draw();
  requestAnimationFrame(loop);
})();
</script>
</body>
</html>
"""


def _write_html_viewer(
    path: str,
    map_xyz: np.ndarray,
    map_rgb: np.ndarray,
    traj_xyz: np.ndarray,
    traj_rgb: np.ndarray,
    title: str,
) -> None:
    """Write standalone zero-dependency interactive HTML5 Canvas 3D point-cloud + trajectory viewer."""
    import html as _html

    focus = traj_xyz if len(traj_xyz) > 0 else map_xyz
    if len(focus) > 0:
        center = np.median(focus, axis=0)
        all_pts = np.vstack([map_xyz, traj_xyz]) if len(map_xyz) and len(traj_xyz) else focus
        dists = np.linalg.norm(all_pts - center, axis=1)
        radius = float(np.percentile(dists, 90)) if len(dists) > 0 else 10.0
        radius = max(radius, 1.0)
        z_arr = all_pts[:, 2]
        z_min, z_max = float(np.percentile(z_arr, 5)), float(np.percentile(z_arr, 95))
    else:
        center = np.zeros(3, dtype=np.float64)
        radius, z_min, z_max = 10.0, -5.0, 5.0

    map_pts_js = np.round(np.nan_to_num(map_xyz, nan=0.0, posinf=0.0, neginf=0.0), 4).tolist()
    traj_pts_js = np.round(np.nan_to_num(traj_xyz, nan=0.0, posinf=0.0, neginf=0.0), 4).tolist()
    center_js = [round(float(v), 4) for v in np.nan_to_num(center, nan=0.0)]

    stats = f"Map pts: {len(map_xyz)} &bull; Traj verts: {len(traj_xyz)}"
    out_html = (
        _HTML_TEMPLATE
        .replace("__TITLE__", _html.escape(title))
        .replace("__STATS__", stats)
        .replace("__MAP_PTS__", json.dumps(map_pts_js, separators=(",", ":")))
        .replace("__MAP_RGB__", json.dumps(map_rgb.astype(int).tolist(), separators=(",", ":")))
        .replace("__TRAJ_PTS__", json.dumps(traj_pts_js, separators=(",", ":")))
        .replace("__TRAJ_RGB__", json.dumps(traj_rgb.astype(int).tolist(), separators=(",", ":")))
        .replace("__CENTER__", json.dumps(center_js, separators=(",", ":")))
        .replace("__RADIUS__", f"{radius:.4f}")
        .replace("__Z_MIN__", f"{z_min:.4f}")
        .replace("__Z_MAX__", f"{z_max:.4f}")
    )
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(out_html)


def _sample_video_bgr(video_path: Optional[str], stride: int, n_frames: int, w: int, h: int) -> List[Optional[np.ndarray]]:
    """Sample resized BGR frames for landmark RGB coloring; returns None entries if unavailable."""
    if not video_path or not os.path.exists(video_path):
        return [None] * n_frames
    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        return [None] * n_frames
    frames: List[Optional[np.ndarray]] = []
    src_idx = 0
    while len(frames) < n_frames:
        ok, bgr = cap.read()
        if not ok:
            break
        if src_idx % stride == 0:
            frames.append(cv2.resize(bgr, (w, h), interpolation=cv2.INTER_AREA))
        src_idx += 1
    cap.release()
    while len(frames) < n_frames:
        frames.append(None)
    return frames


def main() -> None:
    ap = argparse.ArgumentParser(description="Export CloudCompare .ply and HTML 3D map from saved RTL simulation outputs.")
    ap.add_argument("--workdir", default="build/testVid_full_v2")
    ap.add_argument("--video", default=None)
    ap.add_argument("--out-dir", default=None)
    ap.add_argument("--raw-cv-axes", action="store_true", help="Keep OpenCV axes instead of CloudCompare Z-up")
    ap.add_argument("--from-ply", action="store_true", help="Build vslam_3d_viewer.html directly from existing map_points.ply and camera_traj.ply")
    args = ap.parse_args()

    workdir = args.workdir if os.path.isabs(args.workdir) else os.path.join(ROOT, args.workdir)
    out_dir = workdir if args.out_dir is None else (args.out_dir if os.path.isabs(args.out_dir) else os.path.join(ROOT, args.out_dir))
    os.makedirs(out_dir, exist_ok=True)

    if args.from_ply:
        map_xyz, map_rgb = _read_ply_xyzrgb(os.path.join(workdir, "map_points.ply"))
        traj_xyz, traj_rgb = _read_ply_xyzrgb(os.path.join(workdir, "camera_traj.ply"))
        p_html = os.path.join(out_dir, "vslam_3d_viewer.html")
        _write_html_viewer(p_html, map_xyz, map_rgb, traj_xyz, traj_rgb, f"VslamCihuyy 3D Map ({os.path.basename(workdir)})")
        print(f"EXPORT_3D_HTML: PASS map={len(map_xyz)} traj={len(traj_xyz)} -> {p_html}")
        return

    with open(os.path.join(workdir, "summary.json"), encoding="utf-8") as fs:
        summary = json.load(fs)

    w, h = [int(v) for v in summary["rtl_dims"]]
    stride = int(summary["stride"])
    n_frames = int(summary["sampled_frames"])
    mcfg = summary["matcher_cfg"]
    kcfg = summary["provisional_K"]
    K = np.array([[float(kcfg["fx"]), 0.0, float(kcfg["cx"])],
                  [0.0, float(kcfg["fy"]), float(kcfg["cy"])],
                  [0.0, 0.0, 1.0]], dtype=np.float64)
    use_lc = int(summary.get("rtl_mat_lc_pairs", 0)) > 0

    vid_arg = args.video if args.video is not None else summary.get("video")
    vid_path = vid_arg if (not vid_arg or os.path.isabs(vid_arg)) else os.path.join(ROOT, vid_arg)
    imgs_bgr = _sample_video_bgr(vid_path, stride, n_frames, w, h)

    parsed_frames: List[Dict] = []
    for f_idx in range(n_frames):
        pkt = parse_frame_bin(os.path.join(workdir, f"frame_{f_idx:04d}_rtl.bin"))
        kps, descs = distribute_oct_tree(pkt.keypoints, pkt.descriptors, w, h, CFG.BACKEND_MAX_FEATURES)
        kps = scale_to_level0(kps, scale_factor=CFG.PYR_SCALE_FACTOR)
        pts = np.array([[kp["x_l0"], kp["y_l0"]] for kp in kps], dtype=np.float64) if kps else np.zeros((0, 2))
        und = undistort_points(pts, K, dist_coeffs=None)
        for kp, uv in zip(kps, und):
            kp["x_u"], kp["y_u"] = float(uv[0]), float(uv[1])
        parsed_frames.append({"kps": kps, "descs": descs})

    n_odom = max(0, n_frames - 1)
    pair_specs: List[Tuple[str, int, int, Dict]] = []
    for p_idx in range(n_odom):
        fa, fb = parsed_frames[p_idx], parsed_frames[p_idx + 1]
        job = pack_matcher_job_stream(
            fa["kps"], fa["descs"], fb["kps"], fb["descs"], w, h,
            ratio=float(mcfg["ratio"]), win_r=CFG.MATCH_WIN_R, th_dist=int(mcfg["th_dist"]),
            one_to_one=True, check_orient=True, use_window=True,
            same_level_only=bool(mcfg["same_level_only"]),
        )
        pair_specs.append(("odom", p_idx, p_idx + 1, job))

    if use_lc and n_frames >= 12:
        for b in range(max(4, n_frames - 6), n_frames):
            for a in range(0, min(4, n_frames - 8)):
                fa, fb = parsed_frames[a], parsed_frames[b]
                job = pack_matcher_job_stream(
                    fa["kps"], fa["descs"], fb["kps"], fb["descs"], w, h,
                    ratio=float(mcfg["ratio"]), win_r=CFG.MATCH_WIN_R, th_dist=int(mcfg["th_dist"]),
                    one_to_one=True, check_orient=True, use_window=False,
                    same_level_only=bool(mcfg["same_level_only"]),
                )
                pair_specs.append(("lc", a, b, job))

    R_wc, C_w = np.eye(3, dtype=np.float64), np.zeros(3, dtype=np.float64)
    R_poses, C_poses, dt_steps = [R_wc.copy()], [C_w.copy()], [np.zeros(3, dtype=np.float64)]
    local_clouds: List[Tuple[int, np.ndarray]] = []
    local_colors: List[np.ndarray] = []
    prev_kp3d_world: Dict[int, np.ndarray] = {}
    best_lc: Optional[Dict] = None

    for p_idx, (kind, idx_a, idx_b, job) in enumerate(pair_specs):
        f0, f1 = parsed_frames[idx_a], parsed_frames[idx_b]
        with open(os.path.join(workdir, f"pair_{p_idx:04d}_rtl_match.hex"), encoding="utf-8") as fr:
            raw_words = [int(line.strip(), 16) for line in fr if line.strip()]
        rtl_decoded = unpack_matcher_output(raw_words)
        sorted_map = job["sorted_train_indices"]
        matches = [(sorted_map[tr], q_i, dist) for q_i, (tr, dist) in enumerate(rtl_decoded) if tr >= 0]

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

                        d_c0 = np.linalg.norm(pts3d_cam0, axis=1)
                        keep_c = (pts3d_cam0[:, 2] > 0.05) & (d_c0 < 25.0)
                        if np.any(keep_c):
                            local_clouds.append((idx_a, step_scale * pts3d_cam0[keep_c]))
                            bgr_im = imgs_bgr[idx_a]
                            cols = []
                            for m_rec, keep in zip(inl_m, keep_c):
                                if keep:
                                    if bgr_im is None:
                                        cols.append([120, 200, 255])
                                    else:
                                        kp = f0["kps"][m_rec[0]]
                                        px = int(np.clip(round(kp["x_l0"]), 0, w - 1))
                                        py = int(np.clip(round(kp["y_l0"]), 0, h - 1))
                                        b, g, r = bgr_im[py, px]
                                        cols.append([int(r), int(g), int(b)])
                            local_colors.append(np.array(cols, dtype=np.uint8))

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
        R_poses.append(R_wc.copy())
        C_poses.append(C_w.copy())
        dt_steps.append(dt_step)

    if best_lc is not None:
        traj_closed, cloud_arr, _ = _apply_loop_closure(R_poses, C_poses, dt_steps, local_clouds, best_lc)
    else:
        traj_closed = np.vstack(C_poses) if C_poses else np.zeros((0, 3))
        raw_pts = [(R_poses[pidx] @ pts.T).T + C_poses[pidx] for pidx, pts in local_clouds if len(pts) > 0]
        cloud_arr = np.vstack(raw_pts) if raw_pts else np.zeros((0, 3))

    cloud_rgb = np.vstack(local_colors) if local_colors else np.zeros((0, 3), dtype=np.uint8)
    assert len(cloud_arr) == len(cloud_rgb), f"point/color mismatch: {len(cloud_arr)} vs {len(cloud_rgb)}"

    traj_pts_list, traj_rgb_list = [], []
    n_seg = max(1, len(traj_closed) - 1)
    for k in range(len(traj_closed) - 1):
        for s in range(12):
            u = (k + s / 12.0) / n_seg
            p = (1.0 - s / 12.0) * traj_closed[k] + (s / 12.0) * traj_closed[k + 1]
            c = np.array([40 + 215 * min(1.0, 2.0 * u), 255 - 185 * max(0.0, 2.0 * u - 1.0) - 35 * min(1.0, 2.0 * u), 110 * max(0.0, 1.0 - 2.0 * u) + 40])
            traj_pts_list.append(p)
            traj_rgb_list.append(np.clip(c, 0, 255).astype(np.uint8))
    if len(traj_closed) > 0:
        traj_pts_list.append(traj_closed[-1])
        traj_rgb_list.append(np.array([255, 70, 70], dtype=np.uint8))
    traj_pts = np.vstack(traj_pts_list) if traj_pts_list else np.zeros((0, 3))
    traj_rgb = np.vstack(traj_rgb_list) if traj_rgb_list else np.zeros((0, 3), dtype=np.uint8)

    cloud_out = _to_cc(cloud_arr, args.raw_cv_axes)
    traj_out = _to_cc(traj_pts, args.raw_cv_axes)
    scene_out = np.vstack([cloud_out, traj_out]) if len(cloud_out) or len(traj_out) else np.zeros((0, 3))
    scene_rgb = np.vstack([cloud_rgb, traj_rgb]) if len(cloud_rgb) or len(traj_rgb) else np.zeros((0, 3), dtype=np.uint8)

    p_map = os.path.join(out_dir, "map_points.ply")
    p_traj = os.path.join(out_dir, "camera_traj.ply")
    p_scene = os.path.join(out_dir, "vslam_3d_scene.ply")
    p_html = os.path.join(out_dir, "vslam_3d_viewer.html")
    _write_ply_xyzrgb(p_map, cloud_out, cloud_rgb)
    _write_ply_xyzrgb(p_traj, traj_out, traj_rgb)
    _write_ply_xyzrgb(p_scene, scene_out, scene_rgb)
    _write_html_viewer(p_html, cloud_out, cloud_rgb, traj_out, traj_rgb, f"VslamCihuyy 3D Map ({os.path.basename(workdir)})")

    mode = "raw-CV" if args.raw_cv_axes else "Z-up"
    print(f"EXPORT_3D_PLY: PASS pts={len(cloud_out)} poses={len(traj_closed)} traj_pts={len(traj_out)} axes={mode}")
    print(f"  {p_scene}")
    print(f"  {p_map}")
    print(f"  {p_traj}")
    print(f"  {p_html}")


if __name__ == "__main__":
    main()
