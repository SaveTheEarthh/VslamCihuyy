# VslamCihuyy Master Fix & Upgrade Plan (3 Parallel AI Agent Tracks)

This document trims the audit down to **13 strictly necessary fixes** (verified deadlocks, race conditions, crashes/UB, silent data/metric corruption, real-silicon keypoint drops & EuRoC `V2_02_medium` tracking loss, broken ROS 2 integration, and KR260 Vivado bitstream/report packaging), split into **3 zero-conflict, copy-pasteable AI Agent tracks**.

---

## 1. Orchestration Overview & Zero-Overlap Ownership Matrix

| Track | Agent Focus | Exclusive Owned Directories (Read/Write) | Read-Only / Forbidden |
|---|---|---|---|
| **Agent 1** | PL RTL, Golden Models, & Vivado Packaging | `hw/`, `common/`, `constraints/`, `impl/`, `scripts/` | Do NOT edit `sw/orbslam3/` or `sw/host/` |
| **Agent 2** | Stage 2 Native C++17 Driver, ORB-SLAM3 Bridge, & ROS 2 | `sw/orbslam3/` | Do NOT edit `hw/`, `common/`, or `sw/host/` |
| **Agent 3** | Stage 1 Python/PYNQ Driver, ctypes C++, & Evaluation | `sw/host/` | Do NOT edit `hw/`, `common/`, or `sw/orbslam3/` |

### Dispatch & Merge Order
1. **Run Agent 1, Agent 2, and Agent 3 in parallel** (either in separate git worktrees/branches or directly in the same working tree since their directory ownership is strictly disjoint).
2. **Post-Merge Config Sync Gate:** After all 3 agents finish (especially if Agent 1 updated `common/rtl/vslam_cfg_pkg.sv` or `common/model/vslam_cfg.py`), run:
   ```bash
   python3 common/model/vslam_cfg.py --check
   python3 sw/orbslam3/gen_cfg_header.py --check
   ```
   If `gen_cfg_header.py --check` reports drift, regenerate `sw/orbslam3/vslam_cfg_gen.hpp` (`python3 sw/orbslam3/gen_cfg_header.py`) before building on KR260.
3. **Final KR260 Silicon Verification:** Follow Section 6 after generating the new bitstream (`vslam_v2.bit` / `.hwh`).

---

## 2. Shared HW/SW Register Contract (`EXT_REG_TILE_CFG = 0x024`)

Both **Agent 1** (PL RTL) and **Agent 2** (Stage 2 C++ driver) must adhere to this exact register layout so their work integrates cleanly without touching each other's files:

- **Address:** Extractor AXI4-Lite offset `0x024` (`EXT_REG_TILE_CFG`, `vslam_pl_top` routes `addr[8] == 0` to Extractor).
- **Reset Default:** `32'h0000_0000` (`en = 0`), preserving 100% bit-exact parity with existing RTL testbenches and `vslam.bit` legacy software.
- **Bitfields:**
  - `[7:0]` `thr_lo` (unsigned 8-bit): Secondary low FAST threshold for texture-starved tiles (e.g. `7` for EuRoC dark/low-contrast rooms).
  - `[11:8]` `max_lo` (unsigned 4-bit): Max fallback low-threshold keypoints admitted per `32×32` tile (e.g. `2`).
  - `[15:12]` `max_hi` (unsigned 4-bit): Max primary high-threshold keypoints admitted per `32×32` tile (e.g. `12`).
  - `[16]` `en` (1-bit): `1` = enable per-tile dual-threshold gating; `0` = bypass (`orb_tile_gate` passes primary FAST+NMS stream untouched).
  - `[31:17]` Reserved (`0` on write, `0` on read).

---

## 3. Master Checklist (13 Necessary Fixes)

| ID | Sev | Track | Summary | Status |
|---|---|---|---|---|
| `PL-1` | High | Agent 1 | Switch `orient_tan_table.svh` + 4 Python golden models from `paper` (`N_CMP=16`) to `nearest` (`N_CMP=15`), guard `orient_quantizer.sv` `initial` | [ ] |
| `PL-2` | High | Agent 1 | Deepen `orb_frontend_top.sv` `hold_v`, rebalance `kp_fifo`, add `32×32` dual-threshold tile gate (`EXT_REG_TILE_CFG=0x024`), keep `REC_AW=13` | [ ] |
| `PL-3` | Med | Agent 1 | Wait `!flush_extra` before `done_sticky` / `ST_IDLE` in `orb_extractor_ip.sv`; flag upper-bit overflow via `cfg_clamp` in `orb_match_top.sv` | [ ] |
| `PL-4` | Deploy | Agent 1 | Switch `impl/VSLAM/VSLAM.xpr` to KR260 preset (keep `c_addr_width=32`), capture routed `.rpt`, export `vslam_v2.bit`/`.hwh` | [ ] |
| `SW2-1` | Crit | Agent 2 | Fix `abortAll()` & catch-block abort deadlock in `fpga_vslam_driver.cpp` + add active-busy test in `test_cpp_driver.cpp` | [ ] |
| `SW2-2` | High | Agent 2 | Fix DMA polling race (`DMA_SR_IOC_IRQ` instead of `IDLE \|\| IOC_IRQ`) + update mock DMA in `test_cpp_driver.cpp` | [ ] |
| `SW2-3` | High | Agent 2 | Fix `_mask` fallback, `allow_resize` intrinsics bug, `packSignedQ11_8` UB/crash, `octave==0` init filter + `>8192` fallback, `min_cx` clamp | [ ] |
| `SW2-4` | High | Agent 2 | Fix ROS 2 dual-driver contention (`ENABLE_ORBSLAM3`), tracking-state pose gate, path ring-buffer cap, center-crop | [ ] |
| `SW2-5` | Med | Agent 2 | Fix `checkFpgaLoadedIfEnabled`, `initAndPartition` `checkDmaRange`, clean dead runtime WIP + `0x024` opt-in, update bench scripts | [ ] |
| `SW1-1` | Crit | Agent 3 | Fix `abort_all()` deadlock in `vslam_fpga_driver.py` + add active-busy test in `test_ps_driver.py` | [ ] |
| `SW1-2` | High | Agent 3 | Fix DMA polling race in `vslam_fpga_driver.py` (`DMA_SR_IOC_IRQ`) + update mock DMA in `test_ps_driver.py` | [ ] |
| `SW1-3` | High | Agent 3 | Fix `eval_tum_ate.py` RPE translation to standard TUM camera-frame relative pose error (fixes `compare_tum.py` too) | [ ] |
| `SW1-4` | Med | Agent 3 | Fix Stage 1 per-level scaled OctTree, distorted color/overlay space, `_rot_to_rvec` ($\theta \approx \pi$), and `rc == -3` header count | [ ] |

---

## 4. Agent Track Prompts (Copy-Paste Ready)

### Agent 1 Prompt — PL RTL, Golden Models & Vivado Packaging

````markdown
You are **Agent 1 (PL RTL & Vivado)** for the `VslamCihuyy` repository.
Read `/home/timothy/Documents/VslamCihuyy/Context.md` and `/home/timothy/Documents/VslamCihuyy/docs/integration.md` first, and follow all SystemVerilog and verification rules in `/home/timothy/Documents/VslamCihuyy/AGENTS.md`.

### Ownership Boundaries
- **ONLY edit files inside:** `hw/`, `common/`, `constraints/`, `impl/`, `scripts/`.
- **NEVER edit files inside:** `sw/orbslam3/` or `sw/host/`.

### Tasks to Implement (Strictly Necessary Fixes Only)

1. **`PL-1` (High) — Fix Half-Sector Orientation Bias & Synthesis Guard**
   - **Files:** `hw/orientation/rtl/orient_tan_table.svh` (L1-6), `hw/orientation/rtl/orient_quantizer.sv` (L35-41), `hw/orientation/sim/gen_vectors.py` (L76), `hw/orientation/model/orientation_only.py` (L59, L182), `hw/frontend_top/model/orb_system_golden.py` (L73), `hw/frontend_top/model/vslam_pl_golden.py` (L120).
   - **Problem:** `orient_tan_table.svh` uses `rounding="paper"` (`N_CMP=16`), placing thresholds at sector centers `(k + 0.5) * 5.625°` while `trig_decoder.sv` and `orb_record_writer.sv` decode sector `k` as its center `(k + 0.5) * 5.625°`. This introduces a `2.729°` mean error, a `5.29°` seam jump across `0°/180°`, and 4 dead DSP48E2s (`TAN_TABLE[15]=5211`).
   - **Fix:**
     - Switch default rounding from `"paper"` to `"nearest"` (`N_CMP=15`) across `gen_vectors.py`, `orientation_only.py`, `orb_system_golden.py`, and `vslam_pl_golden.py`.
     - Regenerate `orient_tan_table.svh` and orientation/frontend golden vectors with `--rounding nearest`.
     - Wrap the simulation-only `initial begin ... $finish; end` check in `hw/orientation/rtl/orient_quantizer.sv` (L35-41) inside `` `ifndef SYNTHESIS `` ... `` `endif ``.

2. **`PL-2` (High) — Fix Real-Silicon Keypoint Drops & Add `32×32` Dual-Threshold Tile Gate**
   - **Files:** `hw/frontend_top/rtl/orb_frontend_top.sv` (L271-347), `hw/frontend_top/rtl/orb_extractor_level.sv` (L156), `hw/fast/rtl/orb_fast_core.sv`, `hw/fast/rtl/orb_nms3x3.sv`, new `hw/fast/rtl/orb_tile_gate.sv`, `hw/frontend_top/rtl/orb_frontend_level.sv`, `hw/frontend_top/rtl/orb_extractor_ip.sv`.
   - **Fixes:**
     - **Arbiter skid depth:** Deepen `hold_v[0..3]` in `orb_frontend_top.sv` from 1-deep to a 2–4 deep skid/FIFO per level so `2.0 kp/clk` bursts never trigger `h_ovf` (`arb_ovf`).
     - **`kp_fifo` rebalance:** Rebalance FIFO depths in `orb_extractor_level.sv` (`L0 AW=11` [2048], `L1 AW=10` [1024], `L2/L3 AW=9` [512]) so dense L0 textures do not trigger `kp_ovf[0]` without increasing total BRAM.
     - **`32×32` Tile Dual-Threshold Gate (`EXT_REG_TILE_CFG = 0x024`):**
       - Add secondary low threshold `thr_lo` (`0x024[7:0]`) alongside `thr_hi` (`0x010`) in `orb_fast_core`/`orb_nms3x3`/new `orb_tile_gate.sv`.
       - Per `32×32` tile, admit up to `max_hi` (`0x024[15:12]`, e.g., 12) high-threshold keypoints and fall back to up to `max_lo` (`0x024[11:8]`, e.g., 2) low-threshold keypoints only when high-threshold detections are scarce (keeping frames well under `8,192` records while rescuing dark EuRoC rooms like `V2_02_medium`).
       - Reset `EXT_REG_TILE_CFG` (`0x024`) to `32'h0` (`en = 0x024[16] == 0` bypasses tile gating for 100% bit-exact legacy TB parity).
       - **Keep `REC_AW = 13` (`8,192` records)** — do NOT bump to `14` (preserves URAM margin).

3. **`PL-3` (Medium) — Protocol & Register Edge-Case Fixes**
   - **`hw/frontend_top/rtl/orb_extractor_ip.sv` (L264-266, L337-352):** In `ST_DRAIN`/`ST_EMIT`, wait for `!flush_extra` before asserting `done_sticky` and returning to `ST_IDLE`, preventing trailing oversized-frame beats from corrupting the next frame.
   - **`hw/matcher/rtl/orb_match_top.sv` (L50, L119-129):** Check upper bits (`wdata[31:CNT_W] != 0` on `n_train`/`n_query`, and `th_dist` overflow beyond `DIST_W`) and assert `cfg_clamp` instead of silent wrap-around.

4. **`PL-4` (Deployment) — KR260 Vivado Board Preset, Routed Reports & Bitstream**
   - **`impl/VSLAM/VSLAM.xpr` (L46):** Switch `BoardPart` from `xilinx.com:kv260_som:part0:2.0` to the KR260 preset (keep `c_addr_width=32` on `axi_dma_0`/`axi_dma_1`).
   - Run Vivado synthesis/implementation, verify post-route `WNS >= 0 ns` at `200 MHz`, save formal post-route `.rpt` reports, and export `vslam_v2.bit` + `.hwh`.
   - Only fix `-Wall` lint warnings in files you actually touch (do not globally restyle untouched files).

### Verification Requirements
- Run `python3 common/model/vslam_cfg.py --check`
- Run `bash scripts/run_all.sh` (add directed TB checks for `EXT_REG_TILE_CFG=0x024`, `flush_extra` drain wait, and `orb_match_top` `cfg_clamp`).
- Note in your final report: files changed, commands run, pass/fail counts, what was NOT verified on KR260 silicon yet, and open risks.
````

---

### Agent 2 Prompt — Stage 2 Native C++17 Driver, ORB-SLAM3 Bridge & ROS 2

````markdown
You are **Agent 2 (Stage 2 C++ & ROS 2)** for the `VslamCihuyy` repository.
Read `/home/timothy/Documents/VslamCihuyy/Context.md` and `/home/timothy/Documents/VslamCihuyy/AGENTS.md` first.
**CRITICAL:** Everything in `sw/orbslam3/` compiled into `ORB_SLAM3` (`mono_tum_kr260`, `mono_live_kr260`, `libORB_SLAM3.so`) must remain **C++14-compatible**; `test_cpp_driver` uses C++17.

### Ownership Boundaries
- **ONLY edit files inside:** `sw/orbslam3/`.
- **NEVER edit files inside:** `hw/`, `common/`, or `sw/host/`.

### Tasks to Implement (Strictly Necessary Fixes Only)

1. **`SW2-1` (Critical) — Fix `abortAll()` & Error-Path Abort Deadlock**
   - **File:** `sw/orbslam3/fpga_vslam_driver.cpp` (L1101-1105, L1187-1191, L1225-1232).
   - **Problem:** `abortAll()` and the `extractFrame`/`matchJob` catch blocks write `EXT_CTRL_ABORT`/`MAT_CTRL_ABORT` and immediately call `resetDma()` without waiting for `EXT_STAT_BUSY == 0` / `MAT_STAT_BUSY == 0`. When PL is in `ST_EMIT` / `S_WB`, PL enters `ST_ABORT_LAST` / `S_ABORT_LAST` waiting for `m_axis_tready == 1` to emit a closing `tlast=1` beat; resetting the DMA drops `tready=0` and wedges PL in `busy=1` permanently.
   - **Fix:** Ensure S2MM remains armed (or arm a small scratch S2MM receive if needed) while asserting `CTRL_ABORT`, poll `BUSY == 0` with timeout, and only then call `resetDma()`.
   - **Test:** Add an active-busy abort test case to `sw/orbslam3/test_cpp_driver.cpp` verifying `BUSY` drains to `0` before DMA reset.

2. **`SW2-2` (High) — Fix DMA Completion Polling Race**
   - **File:** `sw/orbslam3/fpga_vslam_driver.cpp` (L990-1025).
   - **Problem:** `DMASR.Idle` remains `1` from the previous transfer until AXI DMA starts the new burst, so polling `(sr & DMA_SR_IDLE) || (sr & DMA_SR_IOC_IRQ)` can return before the transfer starts and read stale DDR4 data.
   - **Fix:** Clear `IOC_IRQ` before writing `LENGTH` (already done) and poll `(sr & vslam_pl::DMA_SR_IOC_IRQ)` in `waitMm2s()` and `waitS2mm()` instead of `IDLE || IOC_IRQ`.
   - **Mock Update:** Update the mock DMA in `sw/orbslam3/test_cpp_driver.cpp` (L301-302, L313-314) to set `DMA_SR_IDLE | DMA_SR_IOC_IRQ` on transfer completion so unit tests model real AXI DMA behavior.

3. **`SW2-3` (High) — Fix Bridge Calibration Corruption, UB, & Uncaught Crash Paths**
   - **Files:** `sw/orbslam3/kr260_deploy/apply_fpga_hooks.py` (L121, L140), `sw/orbslam3/orbslam3_bridge.hpp` (L54, L73-78, L212-265), `sw/orbslam3/fpga_vslam_driver.cpp` (L708-719, L785-788, L835-846).
   - **Fixes:**
     - **Mask & Resize safety:** In `apply_fpga_hooks.py` and `orbslam3_bridge.hpp`, fall back to CPU ORB extraction if `_mask` is non-empty (`!_mask.empty()`), and do NOT silently stretch non-640×480 images with `allow_resize=true` without rescaling keypoints back (either set `allow_resize=false` with CPU fallback on size mismatch, or rescale output `kp.pt` back to original image dimensions so `fx, fy, cx, cy` remain valid).
     - **`packSignedQ11_8` UB & crash:** Check `std::isfinite(val)` *before* `std::nearbyint` / integer cast (prevents ARM64 `fcvtzs` converting `NaN` to `0`). When an undistorted edge coordinate exceeds `[-2048, 2048)`, mark that `MatcherFeature` `valid = false` (or skip safely) instead of throwing an uncaught `std::out_of_range`.
     - **`octave == 0` init filter + `>8192` crash guard:** In `fpgaMatchSearchForInit()` (`orbslam3_bridge.hpp`), pre-filter `f1`/`f2` to `octave == 0` (matching `ORBmatcher::SearchForInitialization`, cutting DMA1 load by ~65-80% and preventing `5×` init frames from exceeding `8,192`), and add an explicit `> MATCH_MAX_TRAIN` / `> MATCH_MAX_QUERY` guard with graceful CPU fallback instead of throwing `std::out_of_range`.
     - **`min_cx` border clamp:** In `packMatcherJob()` (`fpga_vslam_driver.cpp:835-846`), when `require_in_grid == false`, clamp `min_cx`/`max_cx` to `[0, gcols - 1]` and `min_cy`/`max_cy` to `[0, grows - 1]` symmetrically with train points so border matches are not dropped.

4. **`SW2-4` (High) — Fix ROS 2 Node Under `ENABLE_ORBSLAM3`**
   - **Files:** `sw/orbslam3/ros2_vslam_node/src/vslam_kr260_node.cpp` (L43-55, L102-172), `sw/orbslam3/ros2_vslam_node/CMakeLists.txt` (L26-29, L49-64).
   - **Fixes:**
     - Under `ENABLE_ORBSLAM3`, remove the node's separate `FpgaVslamDriver` instance (`drv_`) and redundant `fpgaExtractToOrbSlam3` call so `ORB_SLAM3` exclusively owns `getGlobalFpgaDriver()`, and stop recompiling `fpga_vslam_driver.cpp` in `CMakeLists.txt` when linking `libORB_SLAM3.so`.
     - Gate `/vslam/pose`, `/vslam/path`, and TF broadcasting on `slam_->GetTrackingState() == 2 || slam_->GetTrackingState() == 3` (`OK` / `OK_KLT`).
     - Cap `path_msg_.poses` (ring buffer / max length) to prevent unbounded memory growth.
     - Center-crop non-4:3 inputs instead of aspect-stretching `cv::resize`.

5. **`SW2-5` (Medium) — Safety Guards, Memory Check, Cleanup & Scripts**
   - **`mono_tum_kr260.cc` (L60-76) & `mono_live_kr260.cc` (L80-96):** Update `checkFpgaLoadedIfEnabled()` to check `vslam_ps::isFpgaExtractEnabled() || vslam_ps::isFpgaMatchEnabled()` (prevents AXI bus freeze with `VSLAM_USE_FPGA=true` or split flags).
   - **`fpga_vslam_driver.cpp` (`initAndPartition`, L931-939):** Call `checkDmaRange(base_phys, total_need, "initAndPartition")` at init time to fail fast if CMA/XRT allocates `>= 2 GB` (`DDR_LOW_32B_LIMIT`).
   - **`fpga_orbslam3_runtime.hpp` (L187-268):** Clean up dead/unused WIP fields in `AdaptiveFastController`, and add opt-in `EXT_REG_TILE_CFG = 0x024` write behind `VSLAM_TILE_GATE` (default `0`, so `vslam.bit` is unaffected).
   - **Bench scripts:** Update `sw/orbslam3/kr260_deploy/run_stage2_tum_bench.sh` and `run_stage2_dummy_bench.sh` to invoke `mono_tum_kr260` instead of `mono_tum`.

### Verification Requirements
- Build and run C++ unit tests: `make -C sw/orbslam3 clean test`
- Verify config header sync: `python3 sw/orbslam3/gen_cfg_header.py --check`
- Verify C++14 compatibility of `mono_tum_kr260.cc`, `mono_live_kr260.cc`, `orbslam3_bridge.hpp`, and `fpga_orbslam3_runtime.hpp` (`-std=c++14 -Wall -Wextra`).
- Note in your final report: files changed, commands run, pass/fail counts, what was NOT verified on KR260 hardware yet, and open risks.
````

---

### Agent 3 Prompt — Stage 1 Python/PYNQ Driver, ctypes C++ & Evaluation

````markdown
You are **Agent 3 (Stage 1 Python/ctypes & Evaluation)** for the `VslamCihuyy` repository.
Read `/home/timothy/Documents/VslamCihuyy/Context.md` and `/home/timothy/Documents/VslamCihuyy/AGENTS.md` first.

### Ownership Boundaries
- **ONLY edit files inside:** `sw/host/`.
- **NEVER edit files inside:** `hw/`, `common/`, or `sw/orbslam3/`.

### Tasks to Implement (Strictly Necessary Fixes Only)

1. **`SW1-1` (Critical) — Fix `abort_all()` Deadlock in Python Driver**
   - **File:** `sw/host/src/vslam_fpga_driver.py` (L472-480).
   - **Problem:** `abort_all()` writes `EXT_CTRL_ABORT` / `MAT_CTRL_ABORT` and immediately resets `DMA0`/`DMA1` without waiting for `EXT_STAT_BUSY == 0` / `MAT_STAT_BUSY == 0`. When PL is in `ST_EMIT` / `S_WB`, PL enters `ST_ABORT_LAST` / `S_ABORT_LAST` waiting for `m_axis_tready == 1`; resetting the DMA drops `tready=0` and wedges PL in `busy=1` permanently.
   - **Fix:** Ensure S2MM remains armed (or arm a tiny scratch S2MM receive) while asserting `CTRL_ABORT`, poll `BUSY == 0` with timeout, and only then call `reset()`.
   - **Test:** Add an active-busy abort test to `sw/host/test/test_ps_driver.py` verifying `BUSY` drains to `0` before DMA reset.

2. **`SW1-2` (High) — Fix DMA Completion Polling Race in Python Driver**
   - **File:** `sw/host/src/vslam_fpga_driver.py` (L252-272).
   - **Problem:** `DMASR.Idle` stays `1` from the previous transfer until the new burst starts, so polling `(sr & DMA_SR_IDLE) or (sr & DMA_SR_IOC_IRQ)` can return early with stale DDR4 data.
   - **Fix:** Poll `(sr & DMA_SR_IOC_IRQ)` in `wait_mm2s()` and `wait_s2mm()` (since `IOC_IRQ` is cleared before writing `LENGTH`).
   - **Mock Update:** Update the mock DMA in `sw/host/test/test_ps_driver.py` (L239-240, L248-249) to set `DMA_SR_IDLE | DMA_SR_IOC_IRQ` on transfer completion.

3. **`SW1-3` (High) — Fix `eval_tum_ate.py` RPE Translation Metric**
   - **File:** `sw/host/src/eval_tum_ate.py` (L145-153).
   - **Problem:** `compute_metrics()` currently computes world-frame displacement error `||(p_gt[j] - p_gt[i]) - (p_est[j] - p_est[i])||` instead of the standard TUM camera-frame relative pose error, producing false RPE numbers whenever trajectory rotation drifts. (`compare_tum.py` imports `compute_metrics` from `eval_tum_ate.py`, so fixing it here fixes both tools.)
   - **Fix:** Compute standard TUM RPE translation error using `E_ij = (T_gt[i]^-1 @ T_gt[j])^-1 @ (T_est_aligned[i]^-1 @ T_est_aligned[j])` and take `np.linalg.norm(E_ij[:3, 3])`, constructing `T_est_aligned[k]` from `(rot @ est_rots[k], est_aligned[k])`.

4. **`SW1-4` (Medium) — Fix Stage 1 Correctness Bugs (OctTree, Color/Overlay Space, `_rot_to_rvec`, `rc == -3`)**
   - **Mixed-level unscaled OctTree (`sw/host/src/orb_backend.py:540-544`, `sw/host/src/run_kr260_vslam.py:290-292`, `sw/host/c_accel/vslam_ps_fast.cpp:349-358`):** Run `distribute_oct_tree` **per pyramid level** with geometric quotas (`1 / 1.2` per level, matching Stage 2 C++) and per-level bounds `(W / 1.2^lvl, H / 1.2^lvl)`, then scale kept keypoints to L0. Preserve exact Python ↔ `libvslam_ps_fast.so` parity in `sw/host/c_accel/test_ps_fast.py`.
   - **Point-cloud color & overlay space (`sw/host/src/run_kr260_vslam.py:149-155, 296-298, 468-473`):** Preserve distorted pixel coordinates `(x_dist, y_dist)` separately from undistorted `(x_l0, y_l0)` (and keep `prev_bgr` for `prev_kps`) instead of indexing current distorted `bgr` at previous undistorted `prev_kps[qi]["x_l0"]`.
   - **`_rot_to_rvec()` singularity (`sw/host/src/orb_backend.py:303-309`):** Guard against division by zero when rotation angle $\theta \approx \pi$ (e.g., use `cv2.Rodrigues` or diagonal eigenvector extraction when `sin(theta)` is small).
   - **`rc == -3` error diagnostic (`sw/host/c_accel/vslam_ps_fast.cpp:307-318`, `sw/host/c_accel/ps_fast_accel.py:277`):** Populate `out_hdr_u32[2] = n_records` before returning `-3` on byte-length mismatch so Python's error message prints the true expected byte count.

### Verification Requirements
- Rebuild and test ctypes accelerator: `make -C sw/host/c_accel clean test`
- Run Stage 1 unit tests:
  - `python3 sw/host/test/test_ps_driver.py`
  - `python3 sw/host/test/test_backend.py`
- Run a synthetic regression check on `sw/host/src/eval_tum_ate.py` verifying zero RPE on identical SE(3) trajectories and accurate camera-frame RPE under known relative rotation + translation.
- Note in your final report: files changed, commands run, pass/fail counts, what was NOT verified on KR260 hardware yet, and open risks.
````

---

## 5. Explicitly Excluded (Not Necessary)

The following items from the initial audit were intentionally **cut** because they are unnecessary rewrites, risk violating `AGENTS.md` ("do not rewrite or refactor working modules"), or add churn without fixing a real failure:

| Cut Item | Why Excluded |
|---|---|
| `rbrief_fast` `II=4` + mirror symmetry + `orb_match_core` merge rewrite | PL already achieves **533 FPS** (`1.875 ms`) with **+1.138 ns WNS** and **52.94% LUTs**; `II=4` increases `arb_ovf` pressure and rewrites working modules. |
| `REC_AW=14` (`16,384` records / +10 URAMs) | URAM is already at **78.13%** (`50/64`); the `32×32` tile gate bounds normal frames well below `8,192`. |
| Adding `s_axis_match_tlast` port & AXI-Lite unused sub-address decode (`addr[11:9]`/`addr[7:6]`) | High Vivado BD / testbench churn for zero observed failure on silicon or simulation. |
| Global `iverilog -Wall` timescale churn & 40-bit DMA BD rewrite (`c_addr_width=40`) | `AGENTS.md` specifies fixing lint only in touched files; 32-bit `DDR_LOW` works on KR260 and is guarded at runtime. |
| Offloading `SearchByProjection`/`SearchByBoW` to DMA1 & DMA0 double-buffering | Major new architectural features, not fixes; high risk of pose regression and concurrency bugs. |
| Rewriting `XrtDmaBuf` (`xclSyncBO`) & changing `Camera.RGB: 1` in `kr260_tum_fr1.yaml` | Both already verified end-to-end on KR260 silicon across >10,000 frames (`1.02 cm` ATE on `fr1/xyz`). |
| Stage 1 `lo/hi` spatial-grid matcher range optimization (`orb_records.py` / `vslam_ps_fast.cpp`) | Pure Stage 1 speed tweak (`< 2 ms` out of `190 ms`) with identical matching results. |

---

## 6. Post-Merge & KR260 Hardware Verification Checklist

Once all 3 Agent tracks are complete and merged:

1. **Host Config & Simulation Gates:**
   - [ ] `python3 common/model/vslam_cfg.py --check`
   - [ ] `python3 sw/orbslam3/gen_cfg_header.py --check`
   - [ ] `bash scripts/run_all.sh` (all RTL tests `TB_RESULT: PASS`)
   - [ ] `make -C sw/orbslam3 clean test` (all C++ driver tests pass)
   - [ ] `make -C sw/host/c_accel clean test`
   - [ ] `python3 sw/host/test/test_ps_driver.py && python3 sw/host/test/test_backend.py`
2. **Vivado Implementation (KR260):**
   - [ ] Verify post-route WNS $\ge 0\text{ ns}$ at `200 MHz`, LUT/FF/BRAM/URAM/DSP utilization in `.rpt`, and export `vslam_v2.bit` + `.hwh`.
3. **KR260 Silicon Regression:**
   - [ ] Load `vslam_v2.bit` via `load_bitstream_pynq.py` and run `kr260_hw_smoke --abort-test` (both idle and mid-frame abort).
   - [ ] Rebuild `mono_tum_kr260` + `libORB_SLAM3.so` on KR260 (`build_mono_tum_kr260.sh`).
   - [ ] Re-run EuRoC `V1_01_easy`, `V1_02_medium`, `V2_01_easy`, and **`V2_02_medium`** (`VSLAM_TILE_GATE=1` vs `0`), confirming `hw_errs=0`, full-trajectory tracking on `V2_02_medium`, and improved ATE/RPE.
   - [ ] Test ROS 2 `vslam_kr260_node` live under `ENABLE_ORBSLAM3` with `/vslam/pose` and `/vslam/path`.
