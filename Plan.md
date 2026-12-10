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
| **Stage 1: Python VSLAM Pipeline (`sw/host/`)** | **Complete & Verified on KR260 Silicon** | `test_backend.py` (`6/6`), `test_ps_driver.py --backend pynq` (`5/5`, `~195 ms`), `dummy.mp4` `reseed_kf` (`227/245` = `92.7%`, `10.19 FPS`, `152.0×` vs Python `hasilNew.xlsx`), TUM `freiburg1_xyz` (`798` frames: `0` lost, `ATE RMSE=0.1512 m`, `RPE=9.79 mm / 0.721°`, `5.27 FPS`) |
| **Stage 2: Track 2 C++17 PL Driver (`sw/orbslam3/`)** | **Pre-verified on silicon** *(next active step)* | `CPP_DRIVER_TEST: PASS` (`5/5`); `kr260_hw_smoke --devmem` (`XrtDmaBuf` `0x37a00000`): DMA0+parse `4.270 ms` (`234.2 FPS`), DMA1 EuRoC `3.823 ms` (`261.6 FPS`, `310/310` bit-exact), `abortAll()` PASS; `OPENCV_POLARITY_CHECK: PASS` (`23/256` median Hamming) |
| **Stage 2: Full C++ `ORB_SLAM3` + ROS 2 Node** | **ACTIVE NEXT** (Stage 1 signed off) | Pangolin v0.6 build paused at 47% in `~/vslam_ws/Pangolin/build`; `ros2_vslam_node/` scaffolded in `sw/orbslam3/ros2_vslam_node/` |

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

## 3. STAGE 1 (COMPLETE ON KR260 SILICON): Complete End-to-End VSLAM in PYNQ (`sw/host/`)

### Phase 1A — Real-Silicon PYNQ Full Verification & Python Bottleneck Removal

**Goal:** Eliminate the Python CPU bottlenecks (~254 ms Buffer-A hex formatting and ~18–23 s/frame SciPy pose) so the full PYNQ closed loop runs interactively on KR260 silicon at multi-FPS speed.

- [x] **1A.1 Verify raw PYNQ DMA0 & DMA1 silicon parity** (`SILICON_DMA0_DMA1_CHECK: PASS`: DMA0 `1.875 ms` / `533.4 FPS`, DMA1 `69/69` + `265/265`, `0` mismatches).
- [x] **1A.2 Run full PYNQ driver regression on KR260 silicon:** `test_ps_driver.py --backend pynq --bit local_assets/vslam.bit` -> `PS_DRIVER_TEST: PASS` (`5/5`, `poses=2/2`, `tot=195–197 ms`).
- [x] **1A.3 Fast Buffer-A parsing in `orb_records.py` / `vslam_fpga_driver.py`:** `include_desc_hex=False` + zero-copy `memoryview`, `@lru_cache` ratio LUT, and vectorized `pack_matcher_job_stream()`.
- [x] **1A.4 Fast OpenCV Pose Backend (`--pose-mode cv2`) in `orb_backend.py` & `run_kr260_vslam.py`:** `cv2.findEssentialMat` + `cv2.decomposeEssentialMat` + vectorized `cv2.triangulatePoints`, plus `reseed_kf` recovery on consecutive lost frames.

**Exit Gate 1A:** Passed on KR260 silicon (`PS_DRIVER_TEST: PASS` 5/5).

---

### Phase 1B — End-to-End Video / Dataset VSLAM, 3D Outputs & PYNQ Jupyter Demo

**Goal:** Produce complete trajectories, 3D point clouds, overlay videos, and an interactive `<kria-ip>:9090` Jupyter demo purely from PYNQ on real KR260 hardware.

- [x] **1B.1 Add Trajectory, 3D PLY & Overlay Video Exports to `run_kr260_vslam.py`:** Exports TUM `trajectory.txt` (integer ns->us timestamps), colored ASCII `.ply`, JSON run stats, and side-by-side overlay `.mp4`.
- [x] **1B.2 Run PYNQ VSLAM End-to-End on Video & Standard `640×480` Dataset:**
  - `dummy.mp4` (`stride=2`, `246` frames): `227/245` poses (`92.7%`, `reseed=4`, `26,467` pts, `10.19 FPS`) — **`152.0×` faster** on 50 paired frames vs Python `hasilNew.xlsx`.
  - TUM RGB-D `rgbd_dataset_freiburg1_xyz` (`640×480`, `798` frames, `tum_fr1_calib.json`): **`794/797` accepted + `3` `low_disp` (`0` lost)**, `Sim(3) ATE RMSE = 0.1512 m`, `RPE = 9.79 mm / 0.721°`, `5.27 FPS` (`eval_tum_ate.py` + `compare_tum.py`).
- [x] **1B.3 Interactive PYNQ Jupyter Notebooks:** `sw/host/notebooks/kr260_vslam_demo.ipynb` and `kr260_live_camera.ipynb` verified at `http://<kria-ip>:9090` (`8.5 FPS` on `dummy.mp4`).

**Exit Gate 1B:** Passed on KR260 silicon (`dummy.mp4` & TUM `freiburg1_xyz`).

---

### Phase 1C — Live USB 3.0 Camera End-to-End Demo in PYNQ

**Goal:** Close the loop with a real physical camera on the KR260 in PYNQ before touching C++ ORB-SLAM3.

- [ ] **1C.1 Attach & *(Optionally)* Calibrate USB 3.0 UVC Camera (`640×480`):**
  - `/dev/video0` verified capturing live; `sw/host/src/calibrate_camera.py` implemented (optional chessboard calibration to generate `usb_cam_640x480.json`).
- [x] **1C.2 Run Live Camera PYNQ VSLAM:** Verified live USB webcam tracking via `kr260_live_camera.ipynb` (`/dev/video0`).

**Exit Gate 1C (Full Stage-1 Sign-Off):** Passed — ready to migrate to Stage 2 C++ `ORB_SLAM3`.

---

## 4. STAGE 2 (ACTIVE NEXT): Migrate to Real-Time C++ & Full ORB-SLAM3 (`sw/orbslam3/`)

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
