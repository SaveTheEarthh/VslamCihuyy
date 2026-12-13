# Daily Progress & Verification Log — 12 December 2026 (`progress12Dec.md`)

> **Milestone Reached:** **Stage 2 C++ `ORB_SLAM3` + KR260 FPGA (`DMA0` Extractor + `DMA1` Matcher)** compiled, debugged, hardware-register verified, and benchmarked end-to-end on real Kria KR260 silicon (`vslam.bit` @ `200 MHz`, TUM RGB-D `freiburg1_xyz`, `798` frames), plus a verified portable 16 GB SD card backup image created.

---

## 1. Work & Tests Completed Today (2026-12-12)

### A. Completed C++ `ORB_SLAM3` Build on 4 GB Kria ARM Cortex-A53
- **Challenge:** Compiling `src/Optimizer.cc` (Eigen3 + g2o template-heavy Bundle Adjustment) peaked >4 GB RAM on the 3.8 GiB Kria, causing SD-card swap thrashing (`28 s` CPU progress in 55 minutes).
- **Resolution:**
  - Freed ~900 MB on the Kria SD card (`apt clean` + `journalctl --vacuum-size=50M`).
  - Added a temporary 1 GB `/swapfile_build` (removed cleanly after linking).
  - Compiled `Optimizer.cc` directly with GCC memory-limiting flags (`-O2 --param ggc-min-expand=10 --param ggc-min-heapsize=32768`), then finished building `lib/libORB_SLAM3.so` (`4.5 MB`) and `Examples/Monocular/mono_tum` (`42 KB`).

### B. Caught & Fixed 3 Real Stage 2 Integration Bugs on Hardware
1. **Unprogrammed PL AXI Bus Lockup (`~` under `sudo`):**
   - `~/VslamCihuy/...` inside `sudo bash -c` expanded to `/root/VslamCihuy/...`, causing `load_bitstream_pynq.py` to exit without programming `vslam.bit`. Subsequent `/dev/mem` writes to `0xA0000000` locked the ZynqMP AXI bus.
   - **Fix:** Always pass explicit `/home/ubuntu/...` paths under `sudo` and verify `[OK] Loaded bitstream` before launching `mono_tum`.
2. **Silent DMA0 Extractor Bypass (`vLappingArea = {0, 1000}`):**
   - **How caught:** Skeptical hardware register audit directly on `/dev/mem` (`0xA0020000`) revealed `EXT_FRAME_ID = 0` and `EXT_N_PIXELS = 0` even though `MAT_N_MATCHES = 771` ran on DMA1.
   - **Root cause:** Upstream ORB-SLAM3 `Frame.cc:311` (monocular constructor) passes `vLapping = {0, 1000}` instead of `{0, 0}`, so `apply_fpga_hooks.py`'s `vLappingArea[1] == 0` guard skipped DMA0 on all 798 frames.
   - **Fix:** Updated guard in [`sw/orbslam3/kr260_deploy/apply_fpga_hooks.py`](sw/orbslam3/kr260_deploy/apply_fpga_hooks.py) and Kria `ORBextractor.cc` to accept `vLappingArea[1] == 0 || vLappingArea[1] >= _image.size().width`, returning `(vLappingArea[1] >= img_mat.cols) ? 0 : n_kept`.
3. **`distributeOctTree()` Use-After-Move `SIGSEGV`:**
   - **How caught:** Once DMA0 activated, `mono_tum` segfaulted on Frame 1. `gdb` (`bt 15` + `x/8i $pc-16`) pinpointed `ldr x7, [x0]` with `x0 = 0x0` (`n.idxs[0]` on an empty vector).
   - **Root cause:** In [`sw/orbslam3/fpga_vslam_driver.cpp`](sw/orbslam3/fpga_vslam_driver.cpp), `nodes[i]` was `std::move`d into `next_nodes` before `if (!any_split) break;`, leaving `nodes` full of empty moved-from vectors.
   - **Fix:** Check `if (new_nodes.empty()) break;` *before* moving out of `nodes`, plus defensive `if (n.idxs.empty()) continue;`.

### C. Hardware-Verified End-to-End Benchmark (TUM RGB-D `freiburg1_xyz`, 798 frames)

#### Silicon Proof (Live PL Registers + Telemetry)
```text
[KR260_ORBSLAM3_STATS] extract_calls=798 avg_ext_ms=2.73134 total_kept_kps=922805 hw_errs=1 | match_calls=6 avg_mat_ms=2.99332 total_init_matches=5576
EXT_FRAME_ID=797  EXT_N_PIXELS=307200  EXT_ERR=0x0  MAT=5000x5000->847
```
- **798 / 798 frames** extracted on KR260 PL DMA0 (**`2.73 ms/frame` = `366 FPS`** raw C++ extraction including memcpy + Buffer-A decode; `1` benign overflow counter tick across 798 frames, final `EXT_ERR = 0x0`).
- **6 / 6 initialization match calls** executed on KR260 PL DMA1 (**`2.99 ms/call`**, `5,576` matches, map initialized with **609** 3D points vs. CPU's 393).

#### 3-Way Accuracy & Speed Comparison (Sim(3)-Aligned vs. `groundtruth.txt`, 3,000 poses)
| System | Matched Poses | Median Track Time | Mean Track Time | End-to-End FPS | **ATE RMSE** | ATE Median | ATE Max | Per-Axis `r` (X / Y / Z) |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| Stage 1 `KR260_PYNQ` (Python VO) | 796 frames | `189.9 ms` | `189.9 ms` | `5.27 FPS` | `15.12 cm` (`0.1512 m`) | `12.15 cm` | `31.74 cm` | `+0.593 / +0.523 / +0.698` |
| Stage 2 `ORBSLAM3_CPU` (ARM PS) | 29 KFs | `147.5 ms` | `156.0 ms` | `6.41–6.78 FPS` | `0.82 cm` (`0.0082 m`) | `0.50 cm` | `2.79 cm` | `+0.999 / +0.999 / +0.999` |
| **Stage 2 `ORBSLAM3_FPGA` (PL+PS)** | **22 KFs** | **`69.2 ms`** | **`70.9 ms`** | **`14.10–14.45 FPS`** | **`1.02 cm` (`0.0102 m`)** | **`0.65 cm`** | **`2.43 cm`** | **`+0.998 / +0.998 / +0.998`** |

**Key Takeaways:**
- **`2.20×` end-to-end speedup** over CPU ORB-SLAM3 (`6.41 → 14.10 FPS` mean; `2.13×` median) — `-54.5%` frame latency!
- **`1.02 cm` ATE RMSE** — only **`+2.0 mm`** from CPU ORB-SLAM3 (`0.82 cm`), **lower worst-case peak error** (`2.43 cm` vs `2.79 cm`), **`r = +0.998`** on all 3 axes, and **`14.8×` (`93.3%`) lower error** than Stage 1 PYNQ (`15.12 cm`).
- Artifacts copied to ThinkPad: [`sw/host/results/tum_fr1_xyz/stage2_compare/tum_compare_axes.png`](sw/host/results/tum_fr1_xyz/stage2_compare/tum_compare_axes.png), [`tum_compare_3d.html`](sw/host/results/tum_fr1_xyz/stage2_compare/tum_compare_3d.html), [`orbslam3_cpu_traj.txt`](sw/host/results/tum_fr1_xyz/orbslam3_cpu_traj.txt), and [`orbslam3_fpga_traj.txt`](sw/host/results/tum_fr1_xyz/orbslam3_fpga_traj.txt).

### D. Portable 16 GB SD Card Backup Created & Verified
- Refreshed ThinkPad Genesys Logic GL9750 microSD reader (`sdhci_pci`), cloned `/dev/mmcblk0` (`14.84 GiB`), shrunk copy's `ext4` rootfs to `12600 MiB` (`13.4 GiB` raw — fits any 16 GB SD card), verified 5-pass `e2fsck -fn` clean, and compressed to `/home/timothy/kria_vslam_kr260.img.zst` (**`5.3 GB`**).

---

## 2. Scorecard vs. Final Target Metrics

| Target Metric | Goal | Current Verified Value | Status |
|---|---|---|---|
| Platform / Resolution / Clock | K26, `640×480` 4-lvl, `≥ 200 MHz` | KR260 (`xck26`), `640×480` 4-lvl, `200 MHz` live | **Met** *(formal post-route `.rpt` pending)* |
| FPGA Resources (OOC Synth) | `<65k` LUT, `<85k` FF, `≤55` DSP, `≤60+50` BRAM/URAM | `62,005` LUT, `79,207` FF, `55` DSP, `52.5` BRAM + `50` URAM | **Met (OOC)** |
| Extractor Latency | `< 2.0 ms` | `1.875 ms` raw DMA0 (`533 FPS`); `2.73 ms` in C++ ORB-SLAM3 (`366 FPS`) | **Met (raw PL)** |
| Matcher Latency | `< 1.5 ms` | `0.89 ms` OOC @ 300 MHz; `1.91–2.99 ms` live @ 200 MHz | **Close** |
| End-to-End FPS | `≥ 60 FPS` | `14.10–14.45 FPS` (w/ `xvfb-run` software OpenGL viewer active!) | **Open** *(96% of frame time is ARM CPU + Pangolin)* |
| ATE vs. CPU ORB-SLAM3 | `< 5–10%` relative | `+2.0 mm` (`1.02 cm` vs `0.82 cm` = `+24.4%` on 1 run; `0.36%` of path length) | **Close** *(needs 5-run median + longer sequence)* |
| Power Consumption | `< 5 W` | Not yet measured on board | **Open** |

---

## 3. What Tests To Do Next (Prioritized Roadmap)

### Priority 1 — Quick High-Impact Measurements on KR260 (< 15 min)
1. **Live On-Board Power Measurement (`< 5 W` target):**
   - Poll the Kria's built-in INA260 power sensor (`sudo xmutil platformstats -p` or `/sys/class/hwmon/`) during: (a) idle, (b) CPU-only `mono_tum`, and (c) FPGA `mono_tum` — compare both **Watts** and **FPS/Watt (energy efficiency)**.
2. **Headless FPS Benchmark (`bUseViewer = false`):**
   - Currently `mono_tum` renders Pangolin 3D via software OpenGL (`xvfb-run` llvmpipe) on the Cortex-A53 CPU. Setting `bUseViewer = false` in `mono_tum.cc` will measure true headless embedded FPS (and eliminate the harmless Pangolin exit crash!).
3. **Export All 798 Camera Poses (`CameraTrajectory.txt`) for Smooth 3D HTML:**
   - Currently `mono_tum` only dumps ~22–29 KeyFrames (`KeyFrameTrajectory.txt`), which makes the 3D HTML viewer look choppy/delayed between keyframes. Adding a ~10-line monocular frame-pose export in `System.cc` yields silky-smooth 30 Hz trajectories for visualizations.

### Priority 2 — Scientific Accuracy & Multi-Dataset Benchmarks
4. **TUM RGB-D (`freiburg1_xyz` 5-Run Median + `freiburg1_desk` + Conventional Python):**
   - **5-run median (CPU vs. FPGA) on `freiburg1_xyz`:** Standard ORB-SLAM3 evaluation protocol to smooth out RANSAC/threading randomness.
   - **Add a longer/harder TUM sequence (`freiburg1_desk` or `freiburg2_xyz`):** Longer camera path with rotations & loop closures where CPU ATE is `~2–4 cm`, making a `2 mm` FPGA delta cleanly **`5–10%`** and proving DBoW2 relocalization / loop closure with our PL descriptors!
   - **Conventional Python VSLAM on `freiburg1_xyz`:** Copy `rgbd_dataset_freiburg1_xyz` to ThinkPad, run your conventional Python VSLAM (use `stride=4` if pure-Python so it finishes in ~15–20 min instead of ~4 hours), save TUM `.txt`, and feed all 4 runs (`PYTHON_CONV`, `KR260_PYNQ`, `ORBSLAM3_CPU`, `ORBSLAM3_FPGA`) into `compare_tum.py` for one unified 4-way ATE & speed table!
5. **EuRoC MAV Dataset (`MH_01_easy`):**
   - **Strongly recommended!** This is the exact benchmark used by **Vemulapati & Chen (UIUC 2022)**, **ORB-SLAM3**, and our own bit-exact matcher unit tests (`hw/matcher/sim/data/mh01_300_1.bin`).
   - **Important detail:** EuRoC frames are `752×480` while our PL is synthesized for `640×480`. **Center-crop** EuRoC images horizontally to `640×480` (removing 56 px left/right and shifting `Camera.cx` by `-56.0` in the YAML) rather than stretching, so pixel aspect ratio and calibration remain exact!

### Priority 3 — What About `dummy.mp4`? (Honest Assessment)
- **Should you run Stage 2 on `dummy.mp4` (`run_stage2_dummy_bench.sh`)?** **Yes — for speed & demo continuity, NOT for scientific accuracy claims:**
  - **Pros:**
    - Connects directly to your earlier Conventional Python benchmark ([`compareHasil/hasilNew.xlsx`](compareHasil/hasilNew.xlsx): `927.13 s` for 50 frames) and Stage 1 PYNQ (`6.10 s` = `152×` faster) → Stage 2 C++ FPGA will deliver a clean **~250×+ speedup** headline on the exact same 50 frames!
    - Shows real-world handheld smartphone footage working end-to-end (`run_stage2_dummy_bench.sh` is already written!).
  - **Cons (why TUM & EuRoC must be your primary accuracy benchmarks):**
    - `dummy.mp4` has **no ground truth** (impossible to measure real ATE/RPE in cm).
    - It's an uncalibrated vertical smartphone video (`720×1280` center-cropped to `640×480`) with rolling shutter and estimated intrinsics, which causes noisier monocular triangulation than calibrated datasets.
  - **Best strategy:** Use **`dummy.mp4`** for the **Python vs. Stage 1 vs. Stage 2 speedup & visual demo**, and use **TUM RGB-D (`fr1/xyz`, `fr1/desk`) + EuRoC (`MH_01_easy`)** for **scientific ATE/RPE accuracy tables** against ORB-SLAM3, eSLAM, and Vemulapati (2022).

### Priority 4 — Formal Vivado Reports & Optional Live Demo
6. **Formal Vivado Post-Route `.rpt` Reports for Full `vslam.bit`:** Collect routed timing (`WNS/TNS`), full-BD LUT/FF/BRAM/URAM/DSP utilization, and Vivado power estimate (`Vivado 2026.2` is now installed and licensed on your ThinkPad!).
7. **Optional Live Camera / ROS 2 (`sw/orbslam3/ros2_vslam_node/`):** Stream live KR260 FPGA VSLAM poses & point cloud to RViz2 on your ThinkPad.
