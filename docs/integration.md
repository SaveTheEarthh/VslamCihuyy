# Integration Map

> **Last updated:** 2026-12-10 — Restored full `origin/Raegrand` RTL/model baseline on `timothy-snapshot`; Stage 1 PYNQ (`sw/host/`) verified end-to-end on real AMD/Xilinx Kria KR260 silicon (`vslam.bit` `640×480` @ `200 MHz`, `dummy.mp4` `reseed_kf`, live USB webcam, and TUM RGB-D `freiburg1_xyz` Sim(3) ATE), and Stage 2 C++17 `XrtDmaBuf` smoke test (`kr260_hw_smoke`) verified on silicon. Previously verified **Frontend Optimization & Robustness Fixes (#1–#6)** and **Vivado 2026.1 Kria K26 OOC synthesis**.

## 1. Repository layout

| Location | Status | Contents |
|---|---|---|
| `common/` | **Implemented** | `rtl/`: `vslam_cfg_pkg.sv` (single parameter source, compiled first, includes `BRIEF_CMP_LT=1`); `model/`: `vslam_cfg.py` (runtime SV package + `.svh`/C sync checker) |
| `constraints/` | **Provisional OOC** | `vslam_pl_top_ooc.xdc` (provisional `200 MHz` `aclk` constraint; no package pins; OOC synthesis passed `WNS +0.745 ns`, P&R not yet run) |
| `hw/pyramid/` | **Implemented** | `rtl/`: `orb_input_fifo.sv`, `orb_pyr_scaler.sv`, `orb_image_pyramid.sv`, `orb_pyramid_top.sv`; `tb/`: `tb_image_pyramid.sv`, `tb_orb_pyramid_top.sv`; `model/`: `orb_pyramid_golden.py`, `image_pyramid.py` |
| `hw/fast/` | **Implemented** | `rtl/`: `orb_window7.sv`, `orb_fast_core.sv`, `orb_nms3x3.sv` |
| `hw/gaussian/` | **Implemented** | `rtl/`: `orb_gauss7.sv` |
| `hw/orientation/` | **Implemented** | `rtl/`: 9 modules + `orient_tan_table.svh` (`orient_core`/`orient_top` export `lb_col_*`; `kp_fifo` infers BRAM FWFT for `AW>=8`); `tb/`: `tb_orient.sv`, `tb_patch.sv`; `model/`: `orientation_only.py` |
| `hw/rbrief/` | **Implemented** | `rtl/`: `trig_decoder.sv`, `rbrief.sv`, `rbrief_fast.sv`, `rbrief_top.sv`, `rbrief_lut.svh`; `tb/`: `tb_trig_decoder.sv`, `tb_rbrief.sv`, `tb_rbrief_top.sv`; `model/`: `rbrief_python.py` (OpenCV `bit_pattern_31_`, `pix_a < pix_b`, `rbrief_lut.svh` generator), `trig_decoder.py` |
| `hw/frontend_top/` | **Implemented** | `rtl/`: `orb_frontend_level.sv`, `orb_extractor_level.sv`, `orb_frontend_top.sv`, `orb_record_writer.sv`, `orb_extractor_ip.sv`, `vslam_pl_top.sv`; `tb/`: `tb_frontend.sv`, `tb_system_top.sv`, `tb_record_writer.sv`, `tb_vslam_pl_top.sv`, `tb_sec2_bugs.sv`, `tb_frontend_fixes.sv`, `tb_ps_bufb_match.sv`; `model/`: `orb_frontend_golden.py`, `orb_system_golden.py`, `vslam_pl_golden.py` |
| `sw/host/` | **Verified (KR260)** | `src/`: `orb_records.py`, `orb_backend.py`, `vslam_fpga_driver.py` (`PynqVslamDriver`, `UioDevmemVslamDriver`, `MockVslamDriver`), `run_kr260_vslam.py` (`--pose-mode cv2`, `reseed_kf`), `calibrate_camera.py`, `eval_tum_ate.py`, `compare_tum.py`; `notebooks/`: Jupyter demos; `test/`: `test_backend.py` (`6/6`), `test_ps_driver.py` (`5/5` on KR260) |
| `sw/orbslam3/` | **Driver Verified** | Native C++17 PL driver (`fpga_vslam_driver.{hpp,cpp}` with `XrtDmaBuf` + `u-dma-buf`), `kr260_hw_smoke.cpp` (`4.270 ms` extract, `3.823 ms` EuRoC `310/310` bit-exact), `orbslam3_bridge.hpp`, `check_opencv_polarity.py`, `kr260_deploy/`, `ros2_vslam_node/` |
| `hw/matcher/` | **Implemented** | `rtl/`: `orb_match_pkg.sv`, `orb_lane.sv`, `orb_match_core.sv`, `orb_match_top.sv`; `tb/`: `tb_orb_match_sv.sv`, `tb_orb_match.c`; `hls/` & `model/` |
| `scripts/` | **Implemented** | `rtl.f` (`vslam_cfg_pkg` + `+incdir+hw/rbrief/rtl` + 31 RTL `.sv` modules), `run_all.ps1` (vector gen + Icarus + PS backend + `tb_ps_bufb_match`), `synth_k26_ooc.tcl` (Vivado 2026.1 OOC K26 synth/timing/util) |
| `docs/notes/` | Docs | `pyramid_verilog_explanation.md`, `frontend_verilog_explanation.md`, `pyramid_python_explanation.md`, `image_pyramid_workflow_guide.md` |

---

## 2. Module catalog

### 2.0 `vslam_cfg_pkg` & `vslam_cfg.py` *(Single Parameter Source)*
- **Paths:** `common/rtl/vslam_cfg_pkg.sv` (SystemVerilog package, compiled first in `scripts/rtl.f` & `run_modelsim.do`), `common/model/vslam_cfg.py` (stdlib Python parser exporting `CFG` & `load_cfg()`).
- **Purpose:** Single editable file holding production (`IMG_W`, `IMG_H`, `PYR_*`, `FAST_THR`, `ENABLE_EXTRACTOR`, `N_SECT`, `*_FIFO_AW`, `PATTERN_*`), Buffer-A wire (`REC_AW`, `MAGIC_ORBK`, `FMT_VER`, `HEADER_BYTES`, `RECORD_BYTES`), Buffer-B/backend (`BUF_B_*`, `BACKEND_MAX_FEATURES`, `MATCH_*`, `ORIENT_HIST_BINS`, `RANSAC_*`, `UNDISTORT_ITERS`), and fast-sim (`SIM_*`) parameters. Consumed directly by `orb_extractor_level`, `orb_frontend_top`, `orb_record_writer`, `tb_system_top`, `tb_record_writer`, `orb_system_golden.py`, and `sw/host/` (`orb_records.py`, `orb_backend.py`, `test_backend.py`).

### 2.1 `orb_input_fifo`
- **Path:** `hw/pyramid/rtl/orb_input_fifo.sv`
- **Purpose:** AXI-Stream slave FIFO + little-endian byte serializer converting `S_DATA_W`-bit DMA beats into an 8-bit pixel stream.
- **Parameters:** `S_DATA_W = 32`, `DEPTH = 1024` (power of two, 4..32768).
- **Ports:**
  - `clk` (in, 1), `rst` (in, 1, sync active-high)
  - `s_tdata` (in, `S_DATA_W`), `s_tvalid` (in, 1), `s_tready` (out, 1)
  - `pix_valid` (out, 1), `pix_data` (out, 8, unsigned Q8.0)
  - `level` (out, 16, unsigned occupancy in beats)
- **Handshake:** AXI-Stream (`s_tvalid`/`s_tready`) in; `pix_valid` (no back-pressure) out.
- **Latency / Throughput:** FWFT RAM read latency handled internally; 1 pixel/clock out when non-empty.

### 2.2 `orb_pyr_scaler`
- **Path:** `hw/pyramid/rtl/orb_pyr_scaler.sv`
- **Purpose:** Streaming 1.2× (5/6) bilinear downscaler using mod-6 coordinates and a 1-row BRAM line buffer. Divides accumulator by 25 via `(nrm * 5243) >> 17`.
- **Parameters:** `IMG_W = 640`, `IMG_H = 480`, `ROUND = 1`.
- **Ports:** `clk` (in, 1), `rst` (in, 1, sync active-high), `in_valid` (in, 1), `in_pixel` (in, 8, Q8.0 unsigned), `out_valid` (out, 1), `out_pixel` (out, 8, Q8.0 unsigned), `out_acc` (out, 13, Q13.0 unsigned weighted sum 0..6375), `out_eol` (out, 1), `out_eof` (out, 1).
- **Handshake:** `in_valid` → `out_valid` (no back-pressure).
- **Latency / Throughput:** 4 clocks from completing `(x+1, y+1)` pixel; up to 1 pixel/clock (drops every 6th column and row).

### 2.3 `orb_image_pyramid`
- **Path:** `hw/pyramid/rtl/orb_image_pyramid.sv`
- **Purpose:** Cascaded 4-level image pyramid (L0 = input passthrough, L1..L3 = three chained `orb_pyr_scaler` stages).
- **Parameters:** `IMG_W = 640`, `IMG_H = 480`, `ROUND = 1`.
- **Ports:** `clk`, `rst` (sync active-high), `in_valid`, `in_pixel[7:0]`, and per-level `l{1,2,3}_{valid, pixel[7:0], acc[12:0], eol, eof}`.
- **Latency / Throughput:** L1 = 4 clk, L2 = 8 clk, L3 = 12 clk; concurrent streaming across all levels.

### 2.4 `orb_pyramid_top`
- **Path:** `hw/pyramid/rtl/orb_pyramid_top.sv`
- **Purpose:** Wrapper connecting `orb_input_fifo` to `orb_image_pyramid` with AXI-Stream slave input.
- **Parameters:** `S_DATA_W = 32`, `FIFO_DEPTH = 1024`, `IMG_W = 640`, `IMG_H = 480`, `ROUND = 1`.
- **Ports:** `clk`, `rst` (sync active-high), `s_axis_{tdata[S_DATA_W-1:0], tvalid, tready}`, `fifo_level[15:0]`, `l0_{valid, pixel[7:0]}`, `l{1,2,3}_{valid, pixel[7:0], acc[12:0], eol, eof}`.

### 2.5 `orb_window7`
- **Path:** `hw/fast/rtl/orb_window7.sv`
- **Purpose:** Streaming 7×7 pixel window generator (`IMG_W` × 48-bit line buffer) shared by FAST and Gaussian filter.
- **Parameters:** `IMG_W = 640`, `IMG_H = 480`.
- **Ports:** `clk`, `rst` (sync active-high), `in_valid`, `in_pixel[7:0]` (Q8.0), `win_valid`, `win_x[11:0]`, `win_y[11:0]`, `win_data[391:0]` (49×8-bit row-major, center at `(3,3)`).
- **Latency / Throughput:** 2 clocks from completing pixel `(cx, cy)` (`cx >= 6 && cy >= 6`); 1 window/clock.

### 2.6 `orb_fast_core`
- **Path:** `hw/fast/rtl/orb_fast_core.sv`
- **Purpose:** FAST-16 corner detector (9 contiguous brighter/darker pixels on radius-3 Bresenham circle) + 16-pixel SAD score.
- **Parameters:** None.
- **Ports:** `clk`, `rst` (sync active-high), `in_valid`, `win[391:0]`, `thr[7:0]` (Q8.0 unsigned), `out_valid`, `out_score[11:0]` (Q12.0 unsigned, 0..4080; 0 if not a corner).
- **Latency / Throughput:** 3 clocks; 1 window/clock.

### 2.7 `orb_nms3x3`
- **Path:** `hw/fast/rtl/orb_nms3x3.sv`
- **Purpose:** 3×3 non-maximum suppression on the FAST score map (`MAP_W × 24`-bit line buffer), emitting raster-ordered keypoints in level coordinates.
- **Parameters:** `MAP_W = 474`, `MAP_H = 634`, `X_OFF = 3`, `Y_OFF = 3`.
- **Ports:** `clk`, `rst` (sync active-high), `in_valid`, `in_score[11:0]` (Q12.0), `out_valid`, `out_kp[35:0]` (`{score[11:0], y[11:0], x[11:0]}`).
- **Latency / Throughput:** 3 clocks from bottom-right score neighbor; 1 keypoint/clock max.

### 2.8 `orb_gauss7`
- **Path:** `hw/gaussian/rtl/orb_gauss7.sv`
- **Purpose:** Multiplier-free separable 7×7 binomial Gaussian filter (`[1 6 15 20 15 6 1]`, floor `>> 12`).
- **Parameters:** None.
- **Ports:** `clk`, `rst` (sync active-high), `in_valid`, `win[391:0]`, `out_valid`, `out_pixel[7:0]` (Q8.0 unsigned).
- **Latency / Throughput:** 2 clocks; 1 pixel/clock.

### 2.9 `orb_frontend_level`
- **Path:** `hw/frontend_top/rtl/orb_frontend_level.sv`
- **Purpose:** Single-level wrapper combining `orb_window7`, `orb_fast_core`, `orb_nms3x3`, and `orb_gauss7`.
- **Parameters:** `IMG_W = 640`, `IMG_H = 480`.
- **Ports:** `clk`, `rst` (sync active-high), `in_valid`, `in_pixel[7:0]`, `thr[7:0]`, `g_{valid, pixel[7:0]}`, `fs_{valid, score[11:0]}`, `kp_{valid, data[35:0]}`.

### 2.10 `pipelined_adder_tree`
- **Path:** `hw/orientation/rtl/pipelined_adder_tree.sv`
- **Purpose:** Generic pipelined adder tree (`L = $clog2(N)`, `OW = W + L`).
- **Parameters:** `N = 37`, `W = 8`, `SIGNED = 1'b0`, `L = $clog2(N)`, `OW = W + L`.
- **Ports:** `clk` (no reset), `din[N*W-1:0]`, `dout[OW-1:0]` (signed).
- **Latency / Throughput:** `L` clocks; 1 result/clock.

### 2.11 `orient_linebuf`
- **Path:** `hw/orientation/rtl/orient_linebuf.sv`
- **Purpose:** 37-row BRAM line buffer outputting one 37×1 column per valid pixel with sideband tag. Used for both 8-bit orientation and 6-bit rBRIEF window buffering.
- **Parameters:** `PIX_W = 8`, `IMG_W = 640`, `CW = $clog2(IMG_W)`, `TAG_W = 1`.
- **Ports:** `clk`, `rst_n` (sync active-low), `pix_valid`, `pix_data[PIX_W-1:0]`, `pix_col[CW-1:0]`, `tag_in[TAG_W-1:0]`, `col_valid`, `col_data[37*PIX_W-1:0]`, `tag_out[TAG_W-1:0]`.
- **Latency / Throughput:** 2 clocks; 1 column/clock.

### 2.12 `orient_colsum`
- **Path:** `hw/orientation/rtl/orient_colsum.sv`
- **Purpose:** Dual-band 2-Band Octagon column adder trees splitting each 37-row column into Band A (`y = -9..+9`, 19 rows) and Band B (`|y| = 10..15`, 12 rows), computing `s_a_out` (`SWA = PIX_W+5` unsigned), `m01c_a_out` (`MCWA = PIX_W+9` signed), `s_b_out` (`SWB = PIX_W+4` unsigned), and `m01c_b_out` (`MCWB = PIX_W+8` signed) using `pipelined_adder_tree`.
- **Parameters:** `PIX_W = 8`, `TAG_W = 1`, `SWA = PIX_W + 5`, `MCWA = PIX_W + 9`, `SWB = PIX_W + 4`, `MCWB = PIX_W + 8`.
- **Ports:** `clk`, `rst_n`, `valid_in`, `col_data[37*PIX_W-1:0]`, `tag_in`, `valid_out`, `s_a_out[SWA-1:0]`, `m01c_a_out[MCWA-1:0]` (signed), `s_b_out[SWB-1:0]`, `m01c_b_out[MCWB-1:0]` (signed), `tag_out`.
- **Latency / Throughput:** 6 clocks; 1 result/clock.

### 2.13 `orient_moments`
- **Path:** `hw/orientation/rtl/orient_moments.sv`
- **Purpose:** Dual-band 2-Band Octagon sliding delay lines (`PA = 3, DA = 31` for Band A; `PB = 9, DB = 19` for Band B; unreset SRL-friendly shift chains masked by synchronous-reset saturating `col_fill_cnt`) + recursive accumulators combined into `m00` (`M0W = PIX_W+11` unsigned), `m10`, and `m01` (`MW = PIX_W+14` signed, `m10` mirrored).
- **Parameters:** `PIX_W = 8`, `TAG_W = 1`, `SWA`, `MCWA`, `SWB`, `MCWB`, `M0W`, `MW`.
- **Ports:** `clk`, `rst_n`, `valid_in`, `s_a_in[SWA-1:0]`, `m01c_a_in[MCWA-1:0]` (signed), `s_b_in[SWB-1:0]`, `m01c_b_in[MCWB-1:0]` (signed), `tag_in`, `valid_out`, `m00_out[M0W-1:0]`, `m10_out[MW-1:0]`, `m01_out[MW-1:0]`, `tag_out`.
- **Latency / Throughput:** 3 clocks (`U0`/`U1`/`U2`); 1 result/clock.

### 2.14 `orient_quantizer`
- **Path:** `hw/orientation/rtl/orient_quantizer.sv`
- **Purpose:** Angle quantization `(m10, m01)` → `(quadrant[1:0], sector[SEC_W-1:0])` using Q5.8 `TAN_TABLE` (`orient_tan_table.svh`).
- **Parameters:** `MW = 22`, `N_SECT = 64`, `NQ = N_SECT/4`, `SEC_W = $clog2(N_SECT/4)`, `TAG_W = 1`.
- **Ports:** `clk`, `rst_n`, `valid_in`, `m10[MW-1:0]`, `m01[MW-1:0]`, `tag_in`, `valid_out`, `quadrant[1:0]`, `sector[SEC_W-1:0]`, `tag_out`.
- **Latency / Throughput:** 4 clocks; 1 result/clock.

### 2.15 `orient_core`
- **Path:** `hw/orientation/rtl/orient_core.sv`
- **Purpose:** Full streaming 2-Band Octagon orientation pipeline inside the 37×37 border-aligned window (`orient_linebuf` → `orient_colsum` → `orient_moments` → `orient_quantizer`).
- **Parameters:** `PIX_W = 8`, `IMG_W = 640`, `IMG_H = 480`, `N_SECT = 64`, `CW`, `RW`, `SEC_W`, `SWA`, `MCWA`, `SWB`, `MCWB`, `M0W`, `MW`.
- **Ports:** `clk`, `rst_n`, `pix_valid`, `pix_sof`, `pix_data[PIX_W-1:0]`, `res_valid`, `res_x[CW-1:0]`, `res_y[RW-1:0]`, `res_quad[1:0]`, `res_sector[SEC_W-1:0]`, `res_m00[M0W-1:0]`, `res_m10[MW-1:0]`, `res_m01[MW-1:0]`, plus shared linebuffer tap `lb_col_valid_o`, `lb_col_data_o[37*PIX_W-1:0]`.
- **Latency / Throughput:** 15 clocks from completing window pixel; 1 result/clock.

### 2.16 `kp_fifo`
- **Path:** `hw/orientation/rtl/kp_fifo.sv`
- **Purpose:** Synchronous FWFT FIFO (`depth = 2**AW`) with synchronous `flush` and `rst_n`. Uses 2-stage FF-head + SDP BRAM prefetch FWFT (`(* ram_style = "block" *)`) when `AW >= 8` (breaking the `RAMB36E2 → kp_match → RAMB36E2` timing loop; L0 `2 RAMB36`, L1 `1 RAMB36`, L2/L3 `1 RAMB18` each) and distributed RAM when `AW < 8`.
- **Parameters:** `DW = 16`, `AW = vslam_cfg_pkg::KP_FIFO_AW` (`10`).
- **Ports:** `clk`, `rst_n`, `flush`, `wr_en`, `wr_data[DW-1:0]`, `full`, `rd_en`, `rd_data[DW-1:0]`, `empty`.

### 2.17 `kp_match`
- **Path:** `hw/orientation/rtl/kp_match.sv`
- **Purpose:** Matches streaming `orient_core` window coordinates against `kp_fifo` head (popping matches and stale entries).
- **Parameters:** `CW = 7`, `RW = 6`, `SEC_W = 4`.
- **Ports:** `clk`, `rst_n`, `res_{valid, x, y, quad, sector}`, `kp_{valid, x, y, pop}`, `out_{valid, x, y, quad, sector}`.
- **Latency:** 1 clock output register.

### 2.18 `orient_top`
- **Path:** `hw/orientation/rtl/orient_top.sv`
- **Purpose:** Keypoint-gated orientation wrapper (`orient_core` + border filter + `kp_fifo` + `kp_match`).
- **Parameters:** `PIX_W = 8`, `IMG_W = 640`, `IMG_H = 480`, `N_SECT = 64`, `KP_AW = vslam_cfg_pkg::KP_FIFO_AW` (`10`), `CW`, `RW`, `SEC_W`.
- **Ports:** `clk`, `rst_n` (sync active-low), `pix_valid`, `pix_sof`, `pix_data`, `kp_in_{valid, x, y, ready}`, `kp_flush`, `out_{valid, x, y, quad, sector}`, `kp_{push_o, pop_o, drop_o}`, `lb_col_{valid_o, data_o}` (shared 37-row linebuffer tap).
- **Latency / Throughput:** 16 clocks from completing pixel; 1 matched keypoint/clock.

### 2.19 `trig_decoder`
- **Path:** `hw/rbrief/rtl/trig_decoder.sv`
- **Purpose:** Combinational LUT converting `(quadrant[1:0], sector[3:0])` into signed Q1.7 `(cos_val[8:0], sin_val[8:0])` (`-128..+128`).
- **Ports:** `quadrant[1:0]` (in), `sector[3:0]` (in), `cos_val[8:0]` (out, signed Q1.7), `sin_val[8:0]` (out, signed Q1.7).

### 2.20 `rbrief` & `rbrief_fast` *(Pre-Rotated Zero-Multiplier rBRIEF)*
- **Paths:** `hw/rbrief/rtl/rbrief.sv`, `hw/rbrief/rtl/rbrief_fast.sv`, `hw/rbrief/rtl/rbrief_lut.svh`
- **Purpose:** 2-stage pipelined parallel 256-bit rBRIEF descriptor engine (`II = 1`, OpenCV `pix_a < pix_b` when `vslam_cfg_pkg::BRIEF_CMP_LT = 1`). `rbrief_fast` replaces runtime rotation multipliers + 512× `1369:1` variable muxes with `rbrief_lut.svh`: 375 unique rotated coordinates (`RBRIEF_N_UPTS=375`) pre-computed for all 64 `angle_idx` values via direct 64:1 muxes in Stage 1 (`0` DSPs).
- **Parameters:** `PATTERN_FILE = vslam_cfg_pkg::PATTERN_FILE` (kept on `rbrief.sv` / `rbrief_top.sv` for backward compatibility).
- **Ports (`rbrief_fast`):** `clk`, `rst_n` (sync active-low), `start`, `window_flat[8213:0]` (1369×6-bit row-major Q6.0), `angle_idx[5:0]` (`{quadrant, sector}`), `busy`, `done`, `descriptor[255:0]`.
- **Latency / Throughput:** 2 clocks (`II = 1`; 256 pairs/clock).

### 2.21 `rbrief_top`
- **Path:** `hw/rbrief/rtl/rbrief_top.sv`
- **Purpose:** Wraps `rbrief_fast` with `(quadrant[1:0], sector[3:0])` interface.
- **Parameters:** `PATTERN_FILE = vslam_cfg_pkg::PATTERN_FILE`.
- **Ports:** `clk`, `rst_n` (sync active-low), `start`, `window_flat[8213:0]`, `quadrant[1:0]`, `sector[3:0]`, `busy`, `done`, `descriptor[255:0]`.

### 2.22 `orb_extractor_level` *(Integration Wrapper)*
- **Path:** `hw/frontend_top/rtl/orb_extractor_level.sv`
- **Purpose:** Complete single-level ORB feature extractor integrating `orb_frontend_level`, `orient_top`, parallel `u_score_fifo` (structural lockstep via `kp_push_o`/`kp_pop_o` + sticky `kp_ovf`), cycle-aligned 6-bit 37×37 window buffer (reuses `u_orient.lb_col_*` quantized `Q8.0 -> Q6.0` + 13-clk SRL delay + unreset `win37_cols` + combinational transpose, eliminating duplicate `orient_linebuf`), and optional internal `rbrief_top` (`EXTERNAL_RBRIEF=0`) vs `ori_*` + `ori_win_flat` output for shared top-level `rbrief_fast` (`EXTERNAL_RBRIEF=1`).
- **Parameters:** `IMG_W`, `IMG_H`, `N_SECT`, `KP_FIFO_AW`, `PATTERN_FILE`, `EXTERNAL_RBRIEF = 0`.
- **Ports:** `clk`, `rst` (sync active-high), `in_valid`, `in_pixel[7:0]`, `thr[7:0]`, `g_*`, `fs_*`, `kp_*`, `ori_{valid, x, y, score, quad, sector, win_flat[8213:0]}`, `feat_*`, `busy`, `kp_ovf`.

### 2.23 `orb_frontend_top` *(System Top Level — Shared `rbrief_fast`)*
- **Path:** `hw/frontend_top/rtl/orb_frontend_top.sv`
- **Purpose:** Full 4-level ORB front-end top level: `orb_image_pyramid` + 4× `orb_extractor_level` (`EXTERNAL_RBRIEF=1` when `ENABLE_EXTRACTOR=1`) + `L0` direct + `L1..L3` 2-deep skid queues + fixed-priority arbiter + Stage-0 register feeding **1× shared `rbrief_fast`** (`u_rbrief_shared`) + `arb_ovf[3:0]` / `kp_ovf[3:0]`. Eliminates 4× per-level `rbrief` engines and 4× `298`-bit `OUT_FIFO`s.
- **Parameters:** `IMG_W`, `IMG_H`, `ROUND` (`PYR_ROUND`), `ENABLE_EXTRACTOR`, `N_SECT`, `KP_FIFO_AW`, `OUT_FIFO_AW` (kept for compatibility), `PATTERN_FILE`.
- **Ports:** `clk`, `rst` (sync active-high), `in_valid`, `in_pixel[7:0]`, `thr[7:0]`, per-level `l{0..3}_{g_*, fs_*, kp_*, feat_*}`, and unified arbitrated `feat_{valid, level[1:0], x[11:0], y[11:0], score[11:0], quad[1:0], sector[3:0], desc[255:0]}`, `busy`, `kp_ovf[3:0]`, `arb_ovf[3:0]`.

### 2.24 `orb_record_writer` *(PL-to-DDR4 Buffer-A DMA Packer — URAM288)*
- **Path:** `hw/frontend_top/rtl/orb_record_writer.sv`
- **Purpose:** Buffers unified `orb_frontend_top` features in **UltraRAM (`(* ram_style = "ultra" *)`, `10` URAM288, `MAX_RECORDS = 1 << REC_AW` = 8192)** with 2-stage output prefetch (`rec_s1 -> rec_q`) and emits a 64-byte frame header followed by `n_records × 40`-byte records over 64-bit little-endian AXI4-Stream (`m_axis_*`). Supports AXI4-Stream-compliant `abort_emit` (`ST_ABORT_LAST` emits a clean `m_axis_tlast=1` beat under back-pressure without dropping `m_axis_tvalid`).
- **Parameters:** `IMG_W`, `IMG_H`, `REC_AW`, `MAGIC_ORBK`, `FMT_VER`.
- **Ports:** `clk`, `rst` (sync active-high), `frame_start`, `frame_done`, `abort_emit`, `frame_id[31:0]`, `frame_timestamp_ns[63:0]`, `feat_*`, `m_axis_{tvalid, tready, tdata[63:0], tlast}`, `busy`, `n_dropped[15:0]`.

### 2.25 `orb_extractor_ip` *(AXI4-Lite + AXI4-Stream Extractor Wrapper)*
- **Path:** `hw/frontend_top/rtl/orb_extractor_ip.sv`
- **Purpose:** KV260-ready AXI4-Lite + AXI4-Stream wrapper integrating `orb_input_fifo`, `orb_frontend_top`, and `orb_record_writer`. FSM (`ST_IDLE`, `ST_RESET`, `ST_STREAM`, `ST_DRAIN`, `ST_EMIT`, `ST_ABORT`) handles inter-frame reset, AXI4-Stream `s_axis_tlast` frame-length error detection, and AXI4-Stream-compliant SW abort (`CTRL[1]`, holding `m_axis_tvalid` stable until closing `m_axis_tlast=1` beat completes).
- **Parameters:** `S_DATA_W` (`32`), `FIFO_DEPTH` (`1024`), `IMG_W`, `IMG_H`, `ROUND`, `ENABLE_EXTRACTOR`, `N_SECT`, `KP_FIFO_AW`, `OUT_FIFO_AW`, `REC_AW`, `MAGIC_ORBK`, `FMT_VER`, `PATTERN_FILE`.
- **Ports:** `aclk`, `aresetn` (active-low), AXI4-Lite slave (`0x00..0x20`), AXI4-Stream slave (`s_axis_tdata`, `tvalid`, `tready`, `s_axis_tlast`), AXI4-Stream master (`m_axis_tdata[63:0]`, `tvalid`, `tready`, `tlast`).
- **Register Map (`0x00..0x20`):** `0x00 CTRL` (W[0]=start, W[1]=abort; R `{27'd0, tlast_err, arb_ovf_any, kp_ovf_any, done_sticky, busy}`), `0x04 THR`, `0x08 FRAME_ID`, `0x0C TS_LO`, `0x10 TS_HI`, `0x14 STATUS` (`{n_dropped[15:0], fifo_level[15:0]}`), `0x18 N_PIXELS`, `0x1C IMG_DIM`, `0x20 ERR_STAT` (`{23'd0, tlast_err, arb_ovf_mask[3:0], kp_ovf_mask[3:0]}`).

### 2.26 `orb_match_pkg` & `orb_lane` *(8-Lane Feature Matcher Bank)*
- **Path:** `hw/matcher/rtl/orb_match_pkg.sv`, `hw/matcher/rtl/orb_lane.sv`
- **Purpose:** Package constants/orientation-binning helper (`rot_bin`) and 1-of-8 parallel scan lanes (`LANES=8`, `MAX_TRAIN=8192`, `MAX_QUERY=8192`, `DIST_NONE=511`, `HISTO_LENGTH=30`, `LIM_LEN=257`). Each `orb_lane` stores descriptors/metadata in URAM/BRAM banks, runs a 6-stage pipeline with Q11.8 signed window check (`dx < r && dx > -r && dy < r && dy > -r`), and tracks `one_to_one` best distances (`d5 < md5`).
- **Clock / Reset / Handshake:** Single clock domain (`ap_clk` / `aclk`), synchronous active-low reset inside matcher core. Controlled internally by `orb_match_core`.

### 2.27 `orb_match_core` & `orb_match_top` *(ORB-SLAM3 Feature Matcher IP)*
- **Path:** `hw/matcher/rtl/orb_match_core.sv`, `hw/matcher/rtl/orb_match_top.sv`
- **Purpose:** Hardware ORB descriptor matcher implementing ORB-SLAM3 `SearchForInitialization` rules (Hamming distance <= `TH_DIST`, `ratio_lim[257]` test, optional `one_to_one`, optional 30-bin `check_orient` top-3 orientation consistency filter).
- **Stream / Register Interface:** AXI4-Lite slave (`0x00 CTRL`, `0x04 N_TRAIN`, `0x08 N_QUERY`, `0x0C TH_DIST`, `0x10 FLAGS` `{check_orient, one_to_one}`, `0x14 N_MATCHES`) with independent AMBA `AW`/`W` latches and full `s_axi_wstrb` byte-enable masking. 64-bit AXI4-Stream slave ingests `257` `ratio_lim` words + `5*n_train` + `6*n_query` words; 32-bit AXI4-Stream master emits `{dist[15:0], idx[15:0]}` per query (`0xFFFF` = unmatched).
- **Integration Fix (`S_IDLE`):** Added initialization of `hcnt`, `max1..3`, and `ind1_v..3_v` inside `S_IDLE: if (start)` in `orb_match_core.sv` to eliminate an empty-run deadlock/hang when `n_query == 0` right after reset (previously only initialized in `S_NEXT`, which empty runs skipped).
- **OOC Reference (Zaki README, `hw/matcher/rtl/README.md`):** K26 OOC 300 MHz target reported `11,508 LUT`, `4,759 FF`, `10.5 BRAM36`, `40 URAM`, `WNS +0.047 ns` (standalone matcher OOC; `vslam_pl_top` synthesis not yet run).

### 2.28 `vslam_pl_top` *(Unified KV260 PL Frontend Top Level)*
- **Path:** `hw/frontend_top/rtl/vslam_pl_top.sv`
- **Purpose:** Unified PL Frontend top level combining `u_extractor` (`orb_extractor_ip`) and `u_matcher` (`orb_match_top`) with registered 3-state AMBA-compliant 1-to-2 AXI4-Lite write/read splitters (`addr[8]==0` -> `0x000..0x03F` Extractor, `addr[8]==1` -> `0x100..0x13F` Matcher; `AWREADY`/`WREADY`/`ARREADY` registered with zero combinational `*VALID` coupling) and 4 AXI4-Stream DMA ports.
- **Parameters:** `S_DATA_W`, `FIFO_DEPTH`, `IMG_W`, `IMG_H`, `ROUND`, `ENABLE_EXTRACTOR`, `N_SECT`, `KP_FIFO_AW`, `OUT_FIFO_AW`, `REC_AW`, `MAGIC_ORBK`, `FMT_VER`, `PATTERN_FILE` (all defaulted from `vslam_cfg_pkg::*`).
- **Ports:** Single clock `aclk`, active-low `aresetn`; 12-bit AXI4-Lite slave (`s_axi_*`); DMA0 (`s_axis_pix_tdata[S_DATA_W-1:0]`, `tvalid`, `tready`, `tlast` -> `m_axis_rec_tdata[63:0]`, `tvalid`, `tready`, `tlast`); DMA1 (`s_axis_match_tdata[63:0]`, `tvalid`, `tready` -> `m_axis_match_tdata[31:0]`, `tvalid`, `tready`, `tlast`).

---

## 3. Include files

| File | Location | Contents |
|---|---|---|
| `orient_tan_table.svh` | `hw/orientation/rtl/` | `TBL_NSECT=64`, `FRAC_BITS=8`, `N_CMP=16`, `TC_W=13`, packed `TAN_TABLE` |
| `rbrief_lut.svh` | `hw/rbrief/rtl/` | Pre-rotated 64-angle constant slices for `RBRIEF_N_UPTS=375` unique OpenCV pattern coords (`RBRIEF_PATTERN_OPENCV=1`, `RBRIEF_CMP_LT_GEN=1`) |
| `sim_params.svh` | `hw/orientation/sim/` | `IMG_W=96`, `IMG_H=64`, `N_SECT=64`, `N_WIN=1680`, `N_KP=70`, `N_TOP=60` |
| `patch_params.svh` | `hw/orientation/sim/` | `N_PATCH=8`, `N_SECT=64` |

---

## 4. Integrated data path and compatibility resolutions

```mermaid
flowchart LR
    DMA0["AXI DMA MM2S\n(32-bit pixels + TLAST)"] --> FIFO["orb_input_fifo\n(IN_FIFO_DEPTH=1024)"]
    FIFO --> PYR["orb_image_pyramid\n(L0..L3, /1.2)"]
    PYR -->|"L0..L3 pixels"| EXT["4x orb_extractor_level:\norb_frontend_level -> orient_top\n(shared lb_col + 37x37x6b buf)"]
    EXT -->|"4x 1-deep CE hold regs\n-> aged round-robin arb"| RBR["1x shared rbrief_fast\n(64:1 LUT mux, II=1, 0 DSP)"]
    RBR -->|"feat_valid, lvl, x, y,\nscore, quad, sec, desc"| RW["orb_record_writer\n(10 URAM288, ST_ABORT_LAST)"]
    RW -->|"DDR4 Buffer A (.bin)\nvia AXI DMA S2MM"| PS["PS Host / Backend:\nScaling, Undistort,\nBuffer B Pack, Pose + BA"]
    PS -->|"DDR4 Buffer B\n257 ratio_lim + Train + Query"| MAT["orb_match_top\n(8-lane Hamming + Ratio + 30-bin)"]
    MAT -->|"32-bit {dist, idx} AXIS"| DMA1["AXI DMA S2MM\n-> PS Pose / BA"]
    AXIL["PS AXI4-Lite Master\n(Registered 1-to-2 Decode)"] -->|"0x000..0x03F"| EXT_REG["u_extractor\n(orb_extractor_ip)"]
    AXIL -->|"0x100..0x13F"| MAT_REG["u_matcher\n(orb_match_top)"]
```

**Integration bridges implemented in `orb_extractor_level`, `orb_frontend_top`, `orb_extractor_ip`, and `vslam_pl_top`:**
1. **Reset polarity & inter-frame cleanup:** `orb_*` modules use synchronous active-high `rst`; `orient_*` and `rbrief_fast` use synchronous active-low `rst_n`. `orb_extractor_level` drives `rst_n = ~rst`, while `orb_extractor_ip` `ST_RESET`/`ST_ABORT` (`CTRL[1]`) holds `m_axis_tvalid`/`tdata`/`tlast` stable under `!m_axis_tready`, emits a clean closing `m_axis_tlast=1` beat (`ST_ABORT_LAST`) when aborting mid-`ST_EMIT`, and only then asserts synchronous `rw_rst` and returns to `ST_IDLE`.
2. **Coordinate & SOF alignment:** `orb_gauss7` emits `(IMG_W-6)×(IMG_H-6)` interior pixels without `pix_sof`, whereas `orb_nms3x3` outputs keypoints in `[4..IMG_W-5]` level coordinates (`+3` offset). `orb_extractor_level` generates `g_sof` at `(0,0)` of the Gaussian raster, translates NMS keypoints by `(-3,-3)` for `orient_top`, and restores `(+3,+3)` at output.
3. **Score sideband in `kp_fifo` & registered `rptr_p1`:** `AUX_W=12` score sideband is packed directly inside `orient_top.u_fifo` (`kp_fifo` BRAM FWFT with registered `rptr_p1` / `eq_one`) and forwarded through `kp_match.out_aux`, eliminating `u_score_fifo`.
4. **Shared 37×37×6-bit window buffer & shared `rbrief_fast` (#1, #2):** `orb_extractor_level` taps `u_orient`'s 37-row `orient_linebuf` (`lb_col_*`) instead of duplicating BRAM and drops synchronous reset on the 37-column shift register; `orb_frontend_top` uses 4× 1-deep CE-only non-shifting `hold_win`/`hold_meta` registers + aged round-robin arbiter (`h_ovf[3:0]`), removing 3× 2-deep shifting skid queues and fixed-priority starvation while feeding 1× shared zero-multiplier `rbrief_fast` (`II=1`, `64:1` pre-rotated muxes).
5. **OpenCV rBRIEF polarity (#6) & `s_axis_tlast` check (#5):** `vslam_cfg_pkg::BRIEF_CMP_LT = 1` sets `pix_a < pix_b` matching OpenCV `orb.cpp`; `orb_extractor_ip` flags early or missing `s_axis_tlast` in `CTRL[4]` / `ERR_STAT[8]`.
6. **Unified AXI4-Lite decode & Buffer-B alignment (`sw/host/src/orb_records.py`):** Registered 3-state `AW`/`W`/`R` splitters (`addr[8]==0` -> `u_extractor`, `addr[8]==1` -> `u_matcher`); Buffer-B uses signed **Q11.8** verified bit-exact via `tb_ps_bufb_match.sv`.
7. **Hardening & matcher BRAM (#3, #4, #5):** `orb_extractor_ip` latches `frame_id`/`ts` on `start_pulse`, exits cleanly on short-frame early `s_axis_tlast`, and drains excess oversized beats (`flush_extra`) until closing `s_axis_tlast`; `orb_match_top`/`orb_match_core`/`orb_lane` use 100% synchronous reset, SW abort (`CTRL[1]` -> `S_ABORT_LAST`), busy config guard, `MAX_TRAIN`/`MAX_QUERY` clamp (`CTRL[2]`), and muxed single-write-port `md_mem` inferring `8× RAMB18E2`.

---

## 5. Testbenches and Vivado 2026.1 K26 synthesis results (2026-11-26)

After applying frontend optimization & robustness fixes **#1–#6** and running both Icarus Verilog 12 (`-Wall`, `0` warnings on touched files) + Vivado 2026.1 (`xsim` & `synth_design`), `python common\model\vslam_cfg.py --check` passed (`VSLAM_CFG_SYNC: PASS`) and every verification suite passed:

### Pre-fix vs Post-fix Bug Proofs
| Suite / Block | Pre-fix baseline | Post-fix verified |
|---|---|---|
| `tb_frontend_fixes` | **1 PASS / 3 FAIL** (`TB_RESULT: FAIL`: abort drops `tvalid`, no `s_axis_tlast`, `pix_a > pix_b`) | **5/5 PASS** (`TB_RESULT: PASS` in Vivado `xsim`: Checks 3, 4, 5, 6, 1) |
| `rbrief` vs `rbrief_fast` (K26 OOC) | Choked `synth_design` (`5,901 MB`, >10 min, 4× per level) | `rbrief_fast`: **`28,354` LUTs (`24.21%`)**, **`2,508` FFs (`1.07%`)**, **`0` DSPs**, `0` latches (`build/vivado_ooc_post_rbrief/`) |
| `orb_record_writer` (K26 OOC) | **`71.5` BRAM Tiles (`49.65%`)**, `0` URAM (`build/vivado_ooc_base_rw/`) | **`10` URAM288 (`15.63%`)**, **`0` BRAM**, `450` LUTs, `550` FFs (`build/vivado_ooc_post_rw/`) |
| `kp_fifo AW=10 DW=16` (K26 OOC) | **`320` LUTRAM (`440` LUTs)**, `0` BRAM (`build/vivado_ooc_base_kpfifo/`) | **`0.5` BRAM Tile (`1 RAMB18E2`)**, **`0` LUTRAM**, `47` LUTs, `39` FFs (`build/vivado_ooc_post_kpfifo/`) |

### Full Post-Fix Simulation Regression
| Testbench | Simulator | Result | Notes |
|---|---|---|---|
| `tb_frontend_fixes` | Vivado `xsim` `-d POST_FIX` | **PASS** *(2026-11-27)* | Checks 1, 3, 4, 5a–5e (`tlast_err`/short/oversized/`frame_id` latch), 6 (`pix_a < pix_b`), 7a–7d (`orb_match_top` SW abort, busy guard, bounds clamp, recovery): `6/6 PASS` |
| `tb_sec2_bugs` | Vivado `xsim` `-d POST_FIX` | **PASS** *(2026-11-26)* | `10/10 PASS` (`5a..7c`, `0` err; TB updated to drive `s_axis_*_tlast` on final frame beat) |
| `tb_image_pyramid` | Icarus 12 | **PASS** *(2026-11-26)* | 480×640, L1=213200 L2=147852 L3=102490 px, `0` err |
| `tb_orb_pyramid_top` | Icarus 12 | **PASS** *(2026-11-26)* | 480×640, 2 frames, 460739 back-pressure cycles, `0` err |
| `tb_frontend` | Icarus 12 (`-Wall` `0` warn) | **PASS** *(2026-11-26)* | 480×640 (`ENABLE_EXTRACTOR=0`), L0..L3 exact (`1329/1329` L3 kps) |
| `tb_system_top` | Vivado `xsim` | **PASS** *(2026-11-26)* | 144×108 (`input_custom.jpg`), OpenCV `<` polarity, `459/459` features (`L0=217, L1=139, L2=68, L3=35`), `arb_err=0` |
| `tb_record_writer` | Icarus 12 (`-Wall` `0` warn) | **PASS** *(2026-11-26)* | Tests 1–5 (`0` err), `459` feats -> `sw/host/data/frame0_rtl.bin` (`2303` words) |
| `tb_vslam_pl_top` | Vivado `xsim` | **PASS** *(2026-11-26)* | 104×84, Phases 1–5 `err=0`, F0=`190`, F1=`159`, RTL-to-RTL matches=`103/103` bit-exact |
| `tb_orb_match_sv` | Icarus 12 | **PASS** *(2026-11-26)* | EuRoC `mh01_300_1` `69/69` bit-exact + reset/empty tests |
| `tb_ps_bufb_match` | Icarus 12 (`-Wall` `0` warn) | **PASS** *(2026-11-26)* | PS `pack_matcher_job_stream()` (`407` train, `421` query, `4818` u64) -> `265/265` bit-exact, `0` mismatches |
| `test_backend.py` | Python 3.12 | **PASS** *(2026-11-26)* | Tests A–F PASS (`frame0_rtl.bin` `459` rec, `270` real matches, 3D pose `111` matches / `105` inliers `R_err=1.12°`, `t_err=3.21°`, `reproj=0.19 px`; Test D threshold relaxed `3.0° -> 3.5°` due to `a == b` ties under OpenCV `<`) |
| `tb_orient` (gap=0 / gap=40) | Icarus 12 | **PASS** *(2026-11-26)* | core `1680/1680`, top `60/60`, `0` err (BRAM `kp_fifo AW=10`) |
| `tb_patch` | Icarus 12 (`-Wall` `0` warn) | **PASS** *(2026-11-26)* | `8/8` patches identical (`patch_test.py plot`) |
| `tb_trig_decoder` / `tb_rbrief` / `tb_rbrief_top` | Icarus 12 | **PASS** *(2026-11-26)* | `64/64` trig; `100/100` OpenCV `<` descriptors in both `rbrief` and `rbrief_fast` |

### Vivado 2026.1 Post-Synth Kria K26 (`xck26-sfvc784-2LV-c`) Utilization & Timing (`build/vivado_ooc_v2/`)
From `util_summary.rpt`, `util_hier.rpt`, and `timing_summary.rpt` (out-of-context synthesis at provisional `200 MHz` `aclk`; pre-fix baseline `build/vivado_ooc/` in parentheses):
- **CLB LUTs:** **`62,005 / 117,120` (`52.94%`)** *(was `102,180` / `87.24%`)* (`59,965` Logic LUTs, `56` LUTRAM *(was `3,128`)*, `1,984` SRLs).
- **CLB Registers (FFs):** **`79,207 / 234,240` (`33.81%`)** *(was `92,254` / `39.38%`)*, **`0` async-reset FFs**, **`0` Latches**.
- **Block RAM Tiles:** **`52.5 / 144` (`36.46%`)** *(was `49.5`)* (`44` `RAMB36E2` + `17` `RAMB18E2`; `+8` `RAMB18E2` in `md_mem`, `-2` `RAMB36E2` removed `u_score_fifo`).
- **URAM288:** **`50 / 64` (`78.13%`)** (`10` in `u_extractor/u_rw/rec_mem`, `40` in `u_matcher/u_core/g_lane[0..7]`).
- **DSPs:** **`55 / 1,248` (`4.41%`)** (`0` in `rbrief_fast`; `52` in 4× `orient_quantizer` + `3` in `orb_image_pyramid`).
- **Timing (`200 MHz`, `5.000 ns` period, provisional OOC):** **`WNS = +1.138 ns`** *(was `+0.745 ns`)*, **`TNS = 0.000 ns`**, **`0 / 164,221` failing endpoints**, `WPWS = +1.700 ns` (critical path: `u_matcher/u_core/g_lane[0].u_lane/meta_mem_reg_uram_0` → `ok4_reg_srl2`).

**Not yet verified (honest status):**
- **Vivado P&R (`opt_design`/`place_design`/`route_design`), bitstream generation, and routed timing/congestion:** At `52.94%` pre-`opt_design` LUT utilization (`78.13%` URAM), post-route timing and routing congestion on K26 remain **UNKNOWN** until `impl` runs with PS block-design + AXI DMA.
- **Full `640×480` extractor + `orb_match_top` co-sim & Kria KV260 hardware/DMA test:** Extractor full-system sims ran at `144×108` / `104×84`; board Zynq Ultrascale+ PS+PL AXI DMA integration and on-hardware throughput remain **UNKNOWN**.
- **Out-of-scope algorithmic item (#7):** 8 pyramid levels (`L0..L7`), FAST retry threshold (`thr=7`), and Harris corner scoring were intentionally excluded (out of integration scope; 8 levels would exceed K26 LUT/BRAM budget without time-multiplexing).

### Vivado 2026.1 Full-BD Routed Timing Closure & Bitstream (2026-12-31, Option 1B)
- **RTL timing-closure fixes (zero accuracy impact):**
  - `hw/orientation/rtl/kp_fifo.sv`: 2-stage FF-head + SDP BRAM prefetch FWFT (`AW >= 8`), eliminating the `RAMB36E2 → kp_match → RAMB36E2` loop (BRAM inferred across all 4 levels: L0 `2 RAMB36`, L1 `1 RAMB36`, L2/L3 `1 RAMB18` each).
  - `hw/frontend_top/rtl/orb_frontend_level.sv`: per-level `thr_q` / `tile_cfg_q` registers (`equivalent_register_removal = "no"`, `max_fanout = 32`).
  - `hw/frontend_top/rtl/orb_frontend_top.sv`: 32-way replicated `q_rptr_rep` slicing `8,214`-bit `head_win[s]` muxes + `max_fanout = 256` on `grant`, `any_req`, `slot_ce0`, `slot_ce1`.
- **Implementation strategy (`impl/VSLAM/VSLAM.xpr`):** `Congestion_SpreadLogic_low` + post-route `phys_opt_design Explore` (`route_design` with `AlternateCLBRouting`).
- **Full-BD routed results (`vslam_bd_wrapper`, K26 `xck26-sfvc784-2LV-c` @ `200.000 MHz`, `build/vivado_bd/`):**
  - **Timing (`clk_pl_0`, `5.000 ns`):** **`WNS = +0.095 ns`**, `TNS = 0.000 ns` (`0 / 273,359` failing); **`WHS = +0.010 ns`**, `THS = 0.000 ns` (`0 / 273,359` failing); **`WPWS = +1.000 ns`** (`0 / 125,515` failing); `check_timing`: `0` issues.
  - **Routing & DRC:** `186,772 / 186,772` routable nets fully routed (`0` errors); `write_bitstream` completed with `0` DRC errors (`vslam_v2.bit`, `vslam_v2.hwh`).
  - **Utilization & Power:** `85,101` LUTs (`72.66%`), `120,330` FFs (`51.37%`, `0` latches), `14,496 / 14,640` CLBs (`99.02%`), `58.5` BRAM (`40.63%`: `47 RAMB36E2`, `23 RAMB18E2`), `50` URAM (`78.13%`), `59` DSP (`4.73%`), `4.819 W` total on-chip power (`2.425 W` PS8, `2.075 W` PL dynamic, `0.319 W` static; `36.2 °C` junction temp).
- **Verification:** `13/13` Vivado `xsim` TBs + `+gap=40` Icarus `tb_orient`/`tb_patch` + `sw/host/test/test_backend.py` (`100%` bit-exact, zero vector diffs); 5-run EuRoC `V1_03_difficult` (`91.86%` median coverage, `0.1114 m` Body ATE RMSE, `1/1` final map, `62.26 mm` RPE).
- **Pending on hardware:** Flashing and live boot/DMA verification of `vslam_v2.bit` + `vslam_v2.hwh` on the physical KR260 board.

---

## 6. Known / Open architectural items

1. **4 vs 8 pyramid levels (#7 excluded):** `orb_image_pyramid` and `orb_frontend_top` implement 4 levels (`L0..L3`), not 8 (`hw/pyramid/README.md`).
2. **AXI-Stream / AXI4-Lite PL top wrapper & framing/abort (DONE):** `orb_extractor_ip` (`s_axis_tlast` check + `ST_ABORT_LAST`) and `vslam_pl_top` verified at `104×84` and synthesized in Vivado 2026.1.
3. **Buffer-B coordinate alignment (`sw/host/src/orb_records.py`) (DONE):** Verified bit-exact via `tb_ps_bufb_match`. Open PS risk: `estimate_pose_and_triangulate()` uses 8-pt rank-2 + cheirality LO-RANSAC (future upgrade: 5-pt Essential + H/F selection).
4. **OpenCV rBRIEF compatibility (DONE):** Official `bit_pattern_31_` (`PATTERN_USE_OPENCV = 1`) and `pix_a < pix_b` (`BRIEF_CMP_LT = 1`) are both active and cross-verified across RTL and Python. Note minor model convention: PL uses `xr = x*c - y*s` (`trig_decoder` angle16).
5. **Legacy duplicate folders:** `test/orient/` and `src/python/vslam.py` remain untouched from earlier sessions.

---

## 7. Open parameters

All tunable system and frontend module parameters (Pyramid, FAST, NMS, Orientation, rBRIEF, Record Writer, PL Matcher, PS Backend, and TB defaults) live in one editable file: `common/rtl/vslam_cfg_pkg.sv`, wired directly to every frontend `.sv` module, RTL testbench, and Python golden model (`common/model/vslam_cfg.py`). Run `python common\model\vslam_cfg.py --check` to verify static C (`hw/matcher/hls/orb_match.h`) and `.svh` (`hw/orientation/rtl/orient_tan_table.svh`) constants remain in sync. Note: editing `SIM_IMG_W`, `SIM_IMG_H`, `PL_SIM_IMG_W`, `PL_SIM_IMG_H`, `UNIT_TB_IMG_*`, `N_SECT`, `ORIENT_TAN_FRAC`, `PATTERN_SEED`, `PATTERN_USE_OPENCV`, or `FAST_THR` requires regenerating the affected golden vectors (`gen_vectors.py`, `rbrief_python.py`, `orb_system_golden.py`, `vslam_pl_golden.py`) before simulating.

| Parameter | Current value | Source | Notes |
|---|---|---|---|
| Camera/sensor interface | UNKNOWN | — | `orb_extractor_ip` assumes 32-bit (`AXIS_PIX_W=32`) AXI-Stream MM2S DMA + `IN_FIFO_DEPTH=1024` |
| Production resolution (`IMG_W`, `IMG_H`) / fast-sim (`SIM_*`, `PL_SIM_*`) | `640×480` (prod) / `144×108` (sys sim) / `104×84` (PL sim) | `vslam_cfg_pkg.sv` | Verified at 480×640 (`tb_frontend`, pyramid), 144×108 (`tb_system_top`), and 104×84 (`tb_vslam_pl_top`) |
| Frame rate / PL clock frequency | `200 MHz` *(provisional OOC)* / frame rate UNKNOWN | `constraints/vslam_pl_top_ooc.xdc` | Provisional `5.0 ns` `aclk` constraint for K26 OOC synth (`orb_match_top` aims at 300 MHz); Vivado timing NOT yet run |
| Pyramid levels & scale (`PYR_LEVELS`, `PYR_ROUND`, `PYR_SCALE_FACTOR`) | 4 levels (`L0..L3`), `ROUND=1`, `1.2×` (5/6) | `vslam_cfg_pkg.sv`, `orb_image_pyramid.sv` | RTL pyramid fixed at 4 levels (`README.md` targets 8) |
| Pyramid accumulator / norm | Q13.0 unsigned (`0..6375`), `(acc+12)*5243 >> 17` | `orb_pyr_scaler.sv` | Round-half-up when `PYR_ROUND=1` |
| Gaussian kernel & format | 7×7 binomial `[1 6 15 20 15 6 1]`, Q20.0 `>> 12` → Q8.0 | `orb_gauss7.sv` | Floor division |
| FAST threshold & score (`FAST_THR`) | `20`, Q12.0 SAD score (`0..4080`) | `vslam_cfg_pkg.sv`, `orb_fast_core.sv` | Retry threshold 7 not implemented |
| Orientation angle format (`N_SECT`) | 64 sectors (`quadrant[1:0]`, `sector[3:0]`), Q5.8 tan LUT | `vslam_cfg_pkg.sv`, `orient_quantizer.sv` | Fixed to 64 in `trig_decoder.sv` & `orient_tan_table.svh` |
| Trig decoder & rBRIEF patch (`PATTERN_FILE`, `PATTERN_USE_OPENCV`, `PATTERN_SEED`) | Signed Q1.7 `cos/sin`; Q6.0 (`g_pixel[7:2]`) 37×37; `OPENCV=1` (`seed=42` fallback) | `vslam_cfg_pkg.sv`, `rbrief_python.py`, `rbrief.sv` | Official OpenCV `bit_pattern_31_` active; 2-stage parallel rBRIEF (`II=1`, 256 pairs/clk) |
| FIFO / Record caps (`IN_FIFO_DEPTH`, `KP_FIFO_AW`, `OUT_FIFO_AW`, `REC_AW`) | `1024`, `10` (1024), `6` (64), `13` (8192 records) | `vslam_cfg_pkg.sv`, `orb_record_writer.sv`, `orb_extractor_ip.sv` | `kp_ovf` / `arb_ovf` sticky in `0x20 ERR_STAT`; `REC_AW=13` matches `MATCH_MAX_TRAIN/QUERY` |
| Buffer-A record format (`MAGIC_ORBK`, `FMT_VER`, `HEADER_BYTES`, `RECORD_BYTES`) | `"ORBK"` (`0x4B42524F`), `v1`, `64 B` hdr, `40 B` rec | `vslam_cfg_pkg.sv`, `orb_record_writer.sv`, `orb_records.py` | `w0..w3` = `desc[255:0]` LE; `w4` = `{res[3:0], angle16, score[15:0], V, lvl[2:0], y[11:0], x[11:0]}` |
| Hardware Matcher config (`MATCH_TH_DIST`, `MATCH_WIN_R`, `MATCH_ONE_TO_ONE`, `MATCH_CHECK_ORIENT`, `MATCH_INIT_RATIO`, `MATCH_LANES`, `MATCH_MAX_TRAIN/QUERY`, `MATCH_DIST_W/NONE`, `MATCH_LIM_LEN`) | `50`, `100` px (Q11.8), `1`, `1`, `0.9`, `8` lanes, `8192/8192`, `9b`/`511`, `257` | `vslam_cfg_pkg.sv`, `orb_match_pkg.sv`, `orb_match_top.sv` | Integrated into `vslam_pl_top` at `0x100`; C header `orb_match.h` checked via `vslam_cfg.py --check` |
| PS backend (`BUF_B_*`, `BACKEND_MAX_FEATURES`, `MATCH_MAX_DIST`, `MATCH_RATIO`, `ORIENT_HIST_BINS`, `RANSAC_*`) | `64×48` grid, **signed `Q11.8`**, `450` kps, `dist<=64`, `ratio=0.8`, `30` bins, `600` iters, `1.5` px | `vslam_cfg_pkg.sv`, `orb_records.py`, `orb_backend.py` | Aligned & verified bit-exact vs `orb_match_top.sv` via `tb_ps_bufb_match` |
