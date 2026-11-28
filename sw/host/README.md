# sw/host — PS Driver, Backend & 3D Visualization Tools

Standalone Python PS backend (`numpy`, `opencv-python`, `matplotlib`) interfacing bit-exact with PL Buffer-A / Buffer-B formats (`common/model/vslam_cfg.py`).

## Files
| File | Role |
|---|---|
| `orb_records.py` | Parses PL Buffer-A `.bin` (`"ORBK"` header + 40B records), packs signed **Q11.8** Buffer-B `orb_match_top` jobs (`pack_matcher_job_stream`), and unpacks 32-bit `{dist, idx}` matches. |
| `orb_backend.py` | Oct-tree keypoint distribution, level-0 scaling, undistortion, software matcher helper, 8-pt rank-2 + cheirality LO-RANSAC pose & DLT triangulation (`estimate_pose_and_triangulate`). |
| `test_backend.py` | Self-checking PS backend suite (Tests A–F: RTL `.bin` parse, real shift tracking, synthetic 3D pose accuracy, and exports `hw/matcher/sim/ps_bufb_*.hex` for RTL matcher co-sim). |
| `run_full_system_video.py` | End-to-end closed-loop runner: feeds video frames into Vivado `xsim` (`vslam_pl_top` extractor + matcher), verifies bit-exactness, solves 3D odometry + loop closure, saves `summary.json` & summary PNG. |
| `run_video_backend.py` | Fast Python-only video backend runner (skips RTL simulation, useful for quick tuning on real video). |
| `export_3d_ply.py` | Exports saved sim results (or `--from-ply`) into CloudCompare `.ply` files (`vslam_3d_scene.ply`, `map_points.ply`, `camera_traj.ply`) + offline interactive `vslam_3d_viewer.html`. |
| `render_overlay_video.py` | Renders synced 3-panel 3D-reprojection overlay + camera frustum + top-down comparison MP4 (`vslam_overlay_comparison.mp4`) and 4-frame `vslam_overlay_preview.png`. |

## Essential Commands (PowerShell)
```powershell
# 1. Verify PS backend (Tests A-F, expects BACKEND_TEST: PASS)
python sw\host\test_backend.py

# 2. Full closed-loop PL RTL (xsim) + PS backend on a video
python sw\host\run_full_system_video.py --video testVid.mp4 --stride 10 --max-frames 80 --th-dist 64 --ratio 0.9 --min-disp 0.8 --workdir build\my_run --plot sw\host\my_run_result.png

# 3. Export CloudCompare .ply + offline interactive 3D HTML from saved run
python sw\host\export_3d_ply.py --workdir build\testVid_full_v2

# 4. Render synced video + 3D map overlay comparison MP4 (caches poses_3d.npz)
python sw\host\render_overlay_video.py --workdir build\testVid_full_v2
```
