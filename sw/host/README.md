# sw/host — PS Driver, Video Simulation & 3D Visualization

Standalone Python PS backend (`numpy`, `opencv-python`, `matplotlib`, `scipy`) interfacing bit-exact with PL Buffer-A / Buffer-B formats (`common/model/vslam_cfg.py`).

## Folder Structure
| Folder | Role |
|---|---|
| `src/` | **Essential core modules**: `orb_records.py` (Buffer-A `.bin`/bytes codec + signed **Q11.8** Buffer-B `orb_match_top` packer), `orb_backend.py` (OctTree culling, L0 scaling, undistort, matcher, 8-pt rank-2 + cheirality LO-RANSAC pose & DLT triangulation), `vslam_fpga_driver.py` (Layer-1 pluggable `PynqVslamDriver` / `UioVslamDriver` / `MockVslamDriver`), `run_kr260_vslam.py` (live/offline KR260 VSLAM runner). |
| `sim/` | **Video simulation & visualization runners**: `run_full_system_video.py` (PL RTL `xsim` `vslam_pl_top` + PS backend), `run_video_backend.py` (Python-only fast tuning), `export_3d_ply.py` (CloudCompare `.ply` + offline `vslam_3d_viewer.html`), `render_overlay_video.py` (synced 3D-overlay + frustum + top-down MP4). |
| `test/` | **Backend & PS driver tests**: `test_backend.py` (Tests A–F + exports `hw/matcher/sim/ps_bufb_*.hex`), `test_ps_driver.py` (Layer-1 driver protocol proof & KR260 on-board bring-up tests). |
| `data/` | RTL & synthetic Buffer-A binary test fixtures (`frame0_rtl.bin`, `frame1_real_shift.bin`, `syn3d_frame0.bin`, `syn3d_frame1.bin`). |
| `results/` | Generated visual plots (`backend_visual.png`, `testVid*_result.png`). |

## Kria KR260 Hardware Bring-Up (Track 1: Python + PYNQ / UIO)

```bash
# 1. On your dev PC (mock FPGA backend — no hardware needed):
python3 sw/host/test/test_ps_driver.py
python3 sw/host/src/run_kr260_vslam.py --backend mock --video local_assets/testVid.mp4 --max-frames 5

# 2. On Kria KR260 Ubuntu 22.04 with Kria-PYNQ installed (`install.sh -b KR260`):
sudo python3 sw/host/test/test_ps_driver.py --backend pynq --bit vslam_bd_wrapper.bit
sudo python3 sw/host/src/run_kr260_vslam.py --backend pynq --bit vslam_bd_wrapper.bit --camera 0 --max-frames 200 --out-json build/kr260_traj.json

# 3. On Kria KR260 without PYNQ (`xmutil loadapp vslam_cihuyy` + `/dev/uio*` + `/dev/udmabuf0`):
sudo python3 sw/host/test/test_ps_driver.py --backend uio
```

## Essential Commands (PowerShell, run from repo root)

### 1. PS Backend Unit Tests
```powershell
python sw\host\test\test_backend.py   # Tests A-F, expects BACKEND_TEST: PASS
```

### 2. Full Pipeline on a New Video (PL RTL `xsim` -> HTML 3D Map -> Overlay Video)
Match `--width` / `--height` to the video aspect ratio:
- **Landscape (`1280x720`, e.g. `testVid2.mp4`):** `--width 184 --height 104`
- **Portrait (`720x1280`, e.g. `testVid.mp4`):** `--width 104 --height 184`

```powershell
# Step 1: Run PL RTL (Vivado xsim vslam_pl_top) + PS backend (~15-25 min)
#         Add --skip-compile ONLY if RTL and --width/--height are unchanged.
python sw\host\sim\run_full_system_video.py --video testVid2.mp4 --width 184 --height 104 --stride 10 --max-frames 80 --th-dist 64 --ratio 0.9 --min-disp 0.8 --workdir build\my_run --plot sw\host\results\my_run_result.png

# Step 2: Export CloudCompare .ply + offline interactive 3D HTML map (~2-3 min)
python sw\host\sim\export_3d_ply.py --workdir build\my_run

# Step 3: Render synced 3D-reprojection overlay comparison MP4 + preview PNG (~2-3 min first run, ~4 s cached)
python sw\host\sim\render_overlay_video.py --workdir build\my_run

# Step 4: Open HTML 3D map in browser & play comparison video
Start-Process "build\my_run\vslam_3d_viewer.html"
Start-Process "build\my_run\vslam_overlay_comparison.mp4"
```

### 3. Re-run Only HTML Map or Overlay Video on an Already-Simulated Folder (No `xsim`)
Works on any saved workdir (e.g., `build\testVid_full_v2`, `build\testVid2_full`, `build\testVid_half_system`):
```powershell
# Rebuild interactive HTML 3D map only (<1 s if .ply already exists)
python sw\host\sim\export_3d_ply.py --workdir build\testVid2_full --from-ply

# Re-render overlay MP4 (~4 s using cached poses_3d.npz; add --video-step 1 for full 30 fps)
python sw\host\sim\render_overlay_video.py --workdir build\testVid2_full
```
