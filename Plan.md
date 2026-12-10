# VslamCihuyy — PYNQ-First FPGA ORB-SLAM Bring-Up Plan (Kria KR260)

> **Purpose:** End-to-end roadmap to get the complete FPGA-accelerated VSLAM pipeline working **first in Python / PYNQ (`sw/host/`)** on the AMD/Xilinx Kria KR260, and **only after Stage 1 is fully working**, migrate to **real-time C++ / full ORB-SLAM3 (`sw/orbslam3/`)**.
> **Target Board:** Kria KR260 Robotics Starter Kit (`xck26-sfvc784-2LV-c`, K26 SOM, 4 GB DDR4, Ubuntu 22.04 ARM64)
> **Parallel PL/PS Isolation Rule:** All PS work stays strictly under `sw/host/` and `sw/orbslam3/`. Do **not** modify `hw/`, `common/`, or `impl/` while the PL teammate edits Verilog/Vivado in parallel.
> **Updated:** 2026-12-10

---

## 0. Current Baseline (Verified Status)

| Layer | Current Status | Measured Evidence / Path |
|---|---|---|
| **PL RTL & Regression (`vslam_pl_top.sv`)** | Passing in simulation | `common/model/vslam_cfg.py --check` (`VSLAM_CFG_SYNC: PASS`); `scripts/run_all.sh` (`12/13` + `tb_patch` `8/8`) |
| **KR260 Bitstream (`vslam.bit` + `vslam.hwh`)** | **Verified on KR260 silicon** (`200 MHz`, `640×480`) | Loaded on `ubuntu@kria`; `IMG_DIM=640x480` (`ext_ctrl=0x0`, `mat_ctrl=0x0`). Post-route Vivado timing/util reports still pending from PL teammate |
| **Stage 1: Track 1 PYNQ Driver (`vslam_fpga_driver.py`)** | **DMA0 & DMA1 verified on silicon** | `SILICON_DMA0_DMA1_CHECK: PASS` (`1.875 ms` / `533.4 FPS` raw DMA0; DMA1 `69/69` in `1.910 ms` & `265/265` in `2.845 ms`, `0` mismatches, `0` overflows) |
| **Stage 1: Python VSLAM Pipeline (`sw/host/`)** | Passes offline/mock (`6/6` + `5/5`); needs speedups & silicon closed-loop | `test_backend.py` (`BACKEND_TEST: PASS`), `test_ps_driver.py` (`PS_DRIVER_TEST: PASS`). Currently bottlenecked on ARM by per-record `desc_hex` formatting (~254 ms) and SciPy pose (~18–23 s/frame) |
| **Stage 2: Track 2 C++17 PL Driver (`sw/orbslam3/`)** | **Pre-verified on silicon** *(ready & parked for Stage 2)* | `CPP_DRIVER_TEST: PASS` (`5/5`); `kr260_hw_smoke --devmem` (`XrtDmaBuf` `0x37a00000`): DMA0+parse `4.270 ms` (`234.2 FPS`), DMA1 EuRoC `3.823 ms` (`261.6 FPS`, `310/310` bit-exact), `abortAll()` PASS; `OPENCV_POLARITY_CHECK: PASS` (`23/256` median Hamming) |
| **Stage 2: Full C++ `ORB_SLAM3` + ROS 2 Node** | Deferred until Stage 1 PYNQ works | Pangolin v0.6 build paused at 47% in `~/vslam_ws/Pangolin/build`; `ros2_vslam_node/` scaffolded in `sw/orbslam3/ros2_vslam_node/` |

---

## 1. Verified KR260 Hardware Memory & Register Map

Derived directly from `local_assets/vslam.hwh`, `impl/VSLAM/VSLAM.srcs/sources_1/bd/vslam_bd/vslam_bd.bd`, `orb_extractor_ip.sv`, and `orb_match_top.sv`:

| Peripheral | Base Address | Range | Notes |
|---|---:|---:|---|
| `axi_dma_0` (Extractor DMA) | `0xA0000000` | `64 KB` | Simple DMA (`c_include_sg=0`, `c_addr_width=32`): MM2S `32b` pixels -> `s_axis_pix`; S2MM `64b` Buffer A <- `m_axis_rec` |
| `axi_dma_1` (Matcher DMA) | `0xA0010000` | `64 KB` | Simple DMA (`c_include_sg=0`, `c_addr_width=32`): MM2S `64b` Buffer B -> `s_axis_match`; S2MM `32b` matches <- `m_axis_match` |
| `vslam_pl_top_bd_0` (Extractor) | `0xA0020000` | `4 KB` (`+0x000..0x020`) | `0x00 CTRL` (`W[0]=start, W[1]=abort`), `0x04 THR`, `0x08 FRAME_ID`, `0x0C TS_LO`, `0x10 TS_HI`, `0x14 STATUS`, `0x18 N_PIXELS`, `0x1C IMG_DIM`, `0x20 ERR_STAT` |
| `vslam_pl_top_bd_0` (Matcher) | `0xA0020100` | (`+0x100..0x114`) | `0x100 CTRL` (`W[0]=start, W[1]=abort`), `0x104 N_TRAIN`, `0x108 N_QUERY`, `0x10C TH_DIST`, `0x110 FLAGS`, `0x114 N_MATCHES` |

### Critical KR260 Runtime Invariants
- **32-bit DDR_LOW limit:** Both DMAs have `c_addr_width = 32` (`< 2 GB`, `0x0000_0000..0x7FFF_FFFF` only) and non-coherent HP0/HP1 ports -> always allocate **uncached CMA `< 2 GB`** (`pynq.allocate(..., cacheable=False)` in Stage 1; `XrtDmaBuf` / `u-dma-buf` in Stage 2).
- **Handshake order:** Always arm `S2MM` **before** `CTRL.start`, and launch `MM2S` **after** `CTRL.start`.
- **Worst-case transfers (`640×480`, `8192` cap):** DMA0 MM2S `307,200 B`, DMA0 S2MM `327,744 B`, DMA1 MM2S up to `722,952 B`, DMA1 S2MM up to `32,768 B`.
- **PYNQ `sudo` environment on KR260:** Always source XRT + PYNQ env before running `pynq-venv` under `sudo`:
  ```bash
  source /opt/xilinx/xrt/setup.sh 2>/dev/null || true
  source /etc/profile.d/pynq_venv.sh 2>/dev/null || true
  export XILINX_XRT="${XILINX_XRT:-/usr}"
  ```

---

## 2. Two-Stage Roadmap (PYNQ First -> C++ Migration)

```mermaid
flowchart TD
    S1A["Stage 1A: Full PYNQ Silicon Check & Fast Python Parse/Pose"] --> S1B["Stage 1B: PYNQ Video/Dataset VSLAM, 3D Outputs & Jupyter"]
    S1B --> S1C["Stage 1C: Live USB 3.0 Camera VSLAM in PYNQ"]
    S1C --> GATE{"Exit Gate 1: Full PYNQ System Working End-to-End?"}
    GATE -->|Yes| S2A["Stage 2A: C++ Driver & Polarity Ready (Done)"]
    S2A --> S2B["Stage 2B: Build ORB-SLAM3 (JOBS=1) & CPU Baseline"]
    S2B --> S2C["Stage 2C: Wire C++ FPGA Hooks Into ORB-SLAM3"]
    S2C --> S2D["Stage 2D: Live Camera + Optional ROS 2 / RViz2"]
    S2D --> S3["Stage 3: Final Benchmarks (PYNQ vs CPU vs FPGA) & Docs"]
```

---

## 3. STAGE 1 (ACTIVE NOW): Complete End-to-End VSLAM in PYNQ (`sw/host/`)

### Phase 1A — Real-Silicon PYNQ Full Verification & Python Bottleneck Removal

**Goal:** Eliminate the Python CPU bottlenecks (~254 ms Buffer-A hex formatting and ~18–23 s/frame SciPy pose) so the full PYNQ closed loop runs interactively on KR260 silicon at multi-FPS speed.

- [x] **1A.1 Verify raw PYNQ DMA0 & DMA1 silicon parity** (`SILICON_DMA0_DMA1_CHECK: PASS`: DMA0 `1.875 ms` / `533.4 FPS`, DMA1 `69/69` + `265/265`, `0` mismatches).
- [ ] **1A.2 Run full PYNQ driver regression on KR260 silicon:**
  ```bash
  cd ~/VslamCihuy
  sudo bash -c '
    source /opt/xilinx/xrt/setup.sh 2>/dev/null || true
    source /etc/profile.d/pynq_venv.sh 2>/dev/null || true
    export XILINX_XRT="${XILINX_XRT:-/usr}"
    /usr/local/share/pynq-venv/bin/python3 sw/host/test/test_ps_driver.py \
      --backend pynq --bit local_assets/vslam.bit
  '
  ```
- [ ] **1A.3 Fast Buffer-A parsing in `orb_records.py` / `vslam_fpga_driver.py`:**
  - Add `include_desc_hex: bool = False` option in `PynqVslamDriver.extract_frame()` / `parse_frame_bytes()` so the real-time loop skips generating 7,700+ unused 64-char hex strings per frame (drops parse overhead from ~254 ms to single-digit ms while keeping `include_desc_hex=True` for `.txt`/debug parity tests).
- [ ] **1A.4 Fast OpenCV Pose Backend (`--pose-mode cv2`) in `orb_backend.py` & `run_kr260_vslam.py`:**
  - Add `--pose-mode cv2|scipy` (default `cv2` for live/video runners, keeping `scipy` intact for `test_backend.py` bit-exact / reference checks):
    - `cv2.findEssentialMat(pts0, pts1, K, method=cv2.RANSAC, prob=0.999, threshold=1.5)`
    - `cv2.recoverPose(E, pts0, pts1, K, mask=...)`
    - `cv2.triangulatePoints(P0, P1, pts0_inl, pts1_inl)`
  - Verify `test_backend.py` (`BACKEND_TEST: PASS`) and `test_ps_driver.py` (`PS_DRIVER_TEST: PASS`) on both PC mock and KR260 PYNQ silicon.

**Exit Gate 1A:** Full closed-loop `test_ps_driver.py --backend pynq` passes with `include_desc_hex=False` + `--pose-mode cv2`, achieving interactive per-frame time (tens of ms/frame instead of >20 s/frame).

---

### Phase 1B — End-to-End Video / Dataset VSLAM, 3D Outputs & PYNQ Jupyter Demo

**Goal:** Produce complete trajectories, 3D point clouds, overlay videos, and an interactive `<kria-ip>:9090` Jupyter demo purely from PYNQ on real KR260 hardware.

- [ ] **1B.1 Add Trajectory, 3D PLY & Overlay Video Exports to `run_kr260_vslam.py`:**
  - Export TUM-format `trajectory.txt`, triangulated 3D point cloud `.ply` (reusing `sw/host/sim/export_3d_ply.py`), and annotated match/trajectory overlay video (keypoints, inlier tracks, live XZ trajectory inset, FPS/latency HUD).
- [ ] **1B.2 Run PYNQ VSLAM End-to-End on Video & Standard `640×480` Dataset:**
  - Run `run_kr260_vslam.py --backend pynq --bit local_assets/vslam.bit --pose-mode cv2` on:
    - `local_assets/testVid.mp4` / `local_assets/testVid2.mp4`
    - A native `640×480` benchmark sequence (e.g., TUM RGB-D `rgbd_dataset_freiburg1_xyz`).
  - Record per-stage PYNQ timings (`extract_ms`, `prep_ms`, `match_ms`, `pose_ms`, `total_ms`, FPS) and verify 3D trajectory + point cloud look geometrically sound.
- [ ] **1B.3 Interactive PYNQ Jupyter Notebook (`sw/host/notebooks/kr260_vslam_demo.ipynb`):**
  - Provide a clean notebook accessible at `http://<kria-ip>:9090` that loads `local_assets/vslam.bit`, runs frames/video/camera via `PynqVslamDriver`, and plots live keypoints, PL match pairs, latency bars, and 2D/3D camera trajectory inline.

**Exit Gate 1B:** Recorded video and dataset sequences run end-to-end on real KR260 PYNQ hardware, exporting valid trajectory, 3D `.ply`, overlay `.mp4`, and live Jupyter notebook plots.

---

### Phase 1C — Live USB 3.0 Camera End-to-End Demo in PYNQ

**Goal:** Close the loop with a real physical camera on the KR260 in PYNQ before touching C++ ORB-SLAM3.

- [ ] **1C.1 Attach & Calibrate USB 3.0 UVC Camera (`640×480`):**
  - Connect USB camera to KR260, verify `/dev/video0` captures `640×480`, and add `sw/host/src/calibrate_camera.py` (OpenCV chessboard capture/calibration saving `K` + Brown-Conrady distortion JSON/YAML).
- [ ] **1C.2 Run Live Camera PYNQ VSLAM (`>= 200` frames):**
  - Run `run_kr260_vslam.py --backend pynq --bit local_assets/vslam.bit --camera 0 --pose-mode cv2` (with calibrated `K`/distortion).
  - Verify continuous live tracking, trajectory/3D map output, and `0` PL overflows (`kp_ovf=0`, `arb_ovf=0`, `tlast_err=False`) or DMA timeouts.

**Exit Gate 1C (Full Stage-1 Sign-Off):** Complete FPGA VSLAM system (PL DMA0 extractor + PS OctTree/undistort/grid-sort + PL DMA1 matcher + pose/triangulation + live USB camera + Jupyter/3D output) works reliably end-to-end in PYNQ.

---

## 4. STAGE 2 (AFTER STAGE 1 PASSES): Migrate to Real-Time C++ & Full ORB-SLAM3 (`sw/orbslam3/`)

Why migrate after Stage 1 works? PYNQ proves the full hardware+algorithm loop end-to-end cleanly, while **C++ ORB-SLAM3** removes Python overhead (`4.27 ms` extract + `3.82 ms` match on ARM) and adds full Keyframe management, Local Bundle Adjustment, DBoW2 relocalization, and Loop Closing.

- [x] **2A C++17 PL Driver & DBoW2 Compatibility *(Already Verified & Ready)*:**
  - `gen_cfg_header.py` (`VSLAM_CPP_CFG_SYNC: PASS`), `FpgaVslamDriver` + native `XrtDmaBuf` (`libxrt_core.so.2`, zero `u-dma-buf.ko` or `.dtbo` needed), `kr260_hw_smoke --devmem` (`4.270 ms` extract, `3.823 ms` EuRoC match `310/310` bit-exact, `abortAll()` PASS), and `check_opencv_polarity.py` (`23/256` median Hamming -> `ORBvoc.txt` compatible).
- [ ] **2B Build `ORB_SLAM3` on KR260 (`JOBS=1`) & Record CPU-Only Baseline:**
  - Run `JOBS=1 bash sw/orbslam3/kr260_deploy/build_orbslam3_kr260.sh` (completes Pangolin v0.6 from 47% into `~/vslam_ws/local`, compiles `ORB_SLAM3` safely within `3.8 GiB` RAM / `0B` swap).
  - Run CPU-only `mono_tum` with `sw/orbslam3/kr260_mono_orbslam3.yaml` (`ORBextractor.nLevels: 4`) on the same `640×480` sequence from Stage 1B and record CPU baseline FPS, extraction/matching ms, and ATE RMSE.
- [ ] **2C Wire C++ FPGA Hooks Into `ORB_SLAM3`:**
  - Load `local_assets/vslam.bit` once via `load_bitstream_pynq.py`, then wire `vslam_ps::fpgaExtractToOrbSlam3()` into `ORB_SLAM3/src/ORBextractor.cc` (DMA0) and `vslam_ps::fpgaMatchSearchForInit()` into `ORB_SLAM3/src/ORBmatcher.cc` (DMA1) using `FpgaVslamDriver` (`use_devmem=true`, `cma_backend="xrt"`).
  - Run FPGA-accelerated `ORB_SLAM3` on the exact same `640×480` sequence & live calibrated USB camera (`Stage 1C` calibration); verify full tracking, local BA, relocalization, and loop closures.
- [ ] **2D Optional ROS 2 Humble Node & RViz2 Visualization (`sw/orbslam3/ros2_vslam_node/`):**
  - Build with `colcon build` (`-DENABLE_ORBSLAM3=ON`) and launch `kr260_vslam.launch.py` to publish `/vslam/pose`, `/vslam/path`, and `/vslam/debug_image` to RViz2.

**Exit Gate 2:** C++ FPGA-accelerated `ORB_SLAM3` tracks complete `640×480` datasets and live camera streams faster than ARM CPU ORB-SLAM3 with verified loop closure and measured ATE/FPS gains.

---

## 5. Parallel PL Deliverables & Stage 3 Final Docs

- **Owned by PL Teammate (do not edit `hw/`, `common/`, `impl/` from PS side):**
  - Deliver Vivado post-route summary reports (`util_post_route.rpt`, `timing_post_route.rpt`, `power_post_route.rpt`) for `vslam.bit` into `docs/results/`.
  - Commit reproducible BD Tcl (`impl/scripts/recreate_bd.tcl`) and optionally export `.xsa` + `.dtbo` (plus 4-way DMA IRQ / 40-bit DMA addressing if needed).
- **Stage 3 Final Benchmarks & Documentation (`docs/results/`, `Context.md`, `HumanExp.md`, `docs/integration.md`):**
  - Publish measured comparison table (**PYNQ VSLAM** vs **ARM CPU ORB-SLAM3** vs **KR260 FPGA ORB-SLAM3**): FPS, per-stage latencies, ATE/RPE, K26 LUT/FF/BRAM/URAM/DSP, routed WNS, and KR260 power.

---

## 6. Active Open Risks & Mitigations

| Risk | Severity | Mitigation |
|---|---|---|
| **Python parse/pose overhead in Stage 1 limits PYNQ FPS** | High (Stage 1) | Add `include_desc_hex=False` + OpenCV `cv2.findEssentialMat`/`recoverPose` (`Phase 1A`) before Stage 1B/1C demos; Stage 2 C++ removes remaining Python overhead. |
| **Synthetic checkerboard hit `8,192` record cap (`dropped=16980` in C++ smoke)** | Low–Med | Natural `640×480` images (`input_custom.jpg`) stayed at `7,726` features (`dropped=0`); expose/adjust `FAST_THR` (`0x004`) dynamically if ultra-dense scenes saturate. |
| **KR260 `3.8 GiB` RAM / `0B` swap during Stage 2 `ORB_SLAM3` compile** | Medium (Stage 2) | Always run `JOBS=1 bash sw/orbslam3/kr260_deploy/build_orbslam3_kr260.sh` (or add a temporary swapfile before compiling Eigen/g2o). |
| **DMA buffer `>= 2 GB` (`DDR_HIGH`) with 32-bit DMA IP** | Mitigated | Driver `0x80000000` guard catches invalid physical addresses; XRT `xclAllocBO` allocated `0x37a00000` (`< 2 GB`). Long-term fix: enable 40-bit DMA in PL BD if needed. |
| **Post-route Vivado timing & utilization reports for `vslam.bit` missing** | Low–Med | PL runs clean at `200 MHz` on silicon so far; obtain formal post-route `.rpt` files from PL teammate for Stage 3 docs. |
| **`4` pyramid levels (`nLevels: 4`) vs ORB-SLAM3 default `8` levels** | Low–Med | Match `.yaml` (`nLevels: 4`, `scaleFactor: 1.2`) to RTL; measure any scale-range ATE trade-off honestly in Stage 2/3 benchmarks. |
