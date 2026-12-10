# VslamCihuyy — Architecture, Literature, Decomposition & Verification Summary

> **Document Purpose:** Slide-ready technical reference consolidating **(1) Introduction**, **(2) Literature Study & Algorithm Comparison**, **(3) Computation Decomposition & Hardware Architecture**, and **(4) Performance Matrix, Implementation Progress & Verification** for the **VslamCihuyy** FPGA-accelerated Visual SLAM project.
>
> **Repository Snapshot:** Primary baseline is `integ/pl-unify` / `main` (`@ af532b9`), supplemented with documented results from active feature branches `origin/dev/feature-matching` (`@ 873c1e9`) and `origin/Raegrand` (`@ 15ea2e8`) where explicitly labeled.

---

## 1. Introduction

### 1.1 Problem Background & Motivation
- **Autonomous Navigation in GPS-Denied Environments:** Unmanned Aerial Vehicles (UAVs), mobile robots, and AR/VR systems require accurate 6-DoF ego-motion estimation and mapping indoors, underground, or in urban canyons where GPS is unavailable or meter-scale inaccurate.
- **Visual SLAM (VSLAM):** Solves Simultaneous Localization and Mapping using lightweight camera sensors (monocular, stereo, or RGB-D) at low cost and SWaP (Size, Weight, and Power).
- **Embedded Compute Bottleneck:** State-of-the-art feature-based SLAM (**ORB-SLAM3**) achieves centimeter-level trajectory accuracy on desktop CPUs, but **ORB feature extraction and descriptor matching consume 60–70% of total frame runtime**, preventing real-time execution within tight power budgets on embedded ARM cores alone.
- **Why Heterogeneous SoC-FPGA:** Pixel-level stencil filtering, corner detection, moment accumulation, binary descriptor generation, and wide popcount matching expose massive spatial and pipeline parallelism ideal for FPGA Programmable Logic (PL), while irregular graph optimization and nonlinear Bundle Adjustment remain well-suited to an embedded ARM Processing System (PS).

### 1.2 Project Objective (`VslamCihuyy`)
**VslamCihuyy** is a heterogeneous hardware/software co-designed ORB-SLAM3 accelerator targeting the **AMD/Xilinx Kria KV260 Vision AI Starter Kit** (`xck26-sfvc784-2LV-c` Zynq UltraScale+ MPSoC):
1. **PL Acceleration (SystemVerilog RTL & Vitis HLS):** Offloads multi-scale image pyramid generation, FAST-16 corner detection, 3×3 Non-Maximum Suppression (NMS), 7×7 Gaussian smoothing, intensity-centroid orientation (`IC_Angle`), rotated 256-bit rBRIEF descriptor extraction, and guided 256-bit Hamming descriptor matching.
2. **PS Backend (`sw/host/` Python baseline; `ORB-SLAM3` C++ integration):** Executes QuadTree/OctTree feature distribution, lens undistortion, spatial grid indexing, 8-point RANSAC pose recovery, triangulation, Bundle Adjustment (BA), and loop closing.
3. **Bit-Exact Golden Verification & Single-Source Configuration:** Every hardware stage is paired with a bit-exact software golden model, governed by a single shared parameter package (`common/rtl/vslam_cfg_pkg.sv` parsed directly by `common/model/vslam_cfg.py`).

### 1.3 Team & Subsystem Ownership

| Pipeline Subsystem | Repository Path | Owner | Implementation Language |
|---|---|---|---|
| AXI-Stream Input FIFO & 4-Level Image Pyramid | `hw/pyramid/` | Timothy | SystemVerilog + Python golden |
| FAST-16 Corner Detector, 3×3 NMS & 7×7 Gaussian | `hw/fast/`, `hw/gaussian/` | Fadhly | SystemVerilog + Python golden |
| 37×37 Intensity-Centroid Orientation (`IC_Angle`) | `hw/orientation/` | Raegrand | SystemVerilog + Python golden |
| Trig LUT & 256-bit Rotated BRIEF (`rBRIEF`) | `hw/rbrief/` | Kenny | SystemVerilog + Python golden |
| Guided ORB Descriptor Matcher (`SearchForInitialization`) | `hw/matcher/` | Zaki | C / Vitis HLS + SystemVerilog |
| Multi-Level Integration, DMA Writer & PS Host Backend | `hw/frontend_top/`, `sw/host/` | Team / Integration | SystemVerilog + Python |

---

## 2. Literature Study & Algorithm Comparison

### 2.1 Primary Reference Papers

1. **Primary Hardware Architecture Reference ("VSLAM2022"):**
   - **Vibhakar Vemulapati and Deming Chen**, *"ORB-based SLAM accelerator on SoC FPGA"*, University of Illinois at Urbana-Champaign (UIUC), `arXiv:2207.08405v1 [eess.IV]`, July 2022.
   - **Key Result:** Demonstrated an SoC-FPGA ORB-SLAM system (Avnet Ultra96 Zynq UltraScale+ `ZU3EG` @ `150 MHz` PL + quad-core ARM @ `1.5 GHz`) achieving **`8.5×` speedup over ARM CPU**, **`1.55×` over Intel desktop CPU**, and **`1.35×` speedup (`3.7×` faster extraction at `2.5 ms`) with `~2×` better trajectory accuracy (`50–70%` lower ATE)** than prior state-of-the-art FPGA SLAM (`eSLAM`), while staying within `5–10%` ATE of full-precision CPU ORB-SLAM on TUM RGB-D benchmarks.
2. **Primary Algorithmic & Golden-Model Reference:**
   - **Carlos Campos, Richard Elvira, Juan J. G. Rodríguez, José M. M. Montiel, and Juan D. Tardós**, *"ORB-SLAM3: An Accurate Open-Source Library for Visual, Visual-Inertial, and Multimap SLAM"*, IEEE Transactions on Robotics (T-RO), Vol. 37, No. 6, pp. 1874–1890, 2021 (building on Mur-Artal et al., *ORB-SLAM* 2015 & *ORB-SLAM2* 2017).
3. **Foundational Feature & Prior FPGA SLAM Works Referenced:**
   - **Ethan Rublee et al.**, *"ORB: An efficient alternative to SIFT or SURF"*, IEEE ICCV, 2011 (FAST + IC_Angle + steered/learned 256-bit rBRIEF).
   - **Weikang Fang et al.**, *"FPGA-based ORB feature extraction for real-time visual SLAM"*, IEEE FPL, 2017.
   - **Runze Liu et al. ("eSLAM")**, *"eSLAM: An energy-efficient accelerator for real-time ORB-SLAM on FPGA platform"*, ACM/IEEE DAC, 2019.
   - **Weberruss et al. (2017)** & **Tran et al. (2018)** (Harris-based ORB FPGA extractors); **Boikos & Bouganis (2016–2017)** (semi-dense direct *LSD-SLAM* on Zynq SoC).

### 2.2 VSLAM Paradigm & Feature Algorithm Comparison

| Paradigm / Descriptor | Representative Algorithms | Compute Operations | Rotation & Scale Invariance | Embedded FPGA Suitability |
|---|---|---|---|---|
| **Dense / Semi-Dense Direct SLAM** | DTAM, LSD-SLAM, DSO | Whole-image photometric warping & Gauss-Newton optimization | Sensitive to rolling shutter & illumination changes | High memory bandwidth; lacks compact loop-closure descriptors |
| **Sparse Floating-Point Features** | SIFT, SURF | DoG / Haar wavelets, gradient histograms, 64D–128D float vectors, Euclidean ($L_2$) distance | High scale & rotation invariance | Heavy floating-point / DSP & BRAM demand; slow $L_2$ matching |
| **Harris + BRIEF** | Weberruss et al., Tran et al. | $2\times 2$ structure tensor ($\det - k\cdot\text{tr}^2$) + binary tests | Accurate corners, high compute cost | Multipliers/DSPs per pixel for Harris response |
| **RS-BRIEF (Bit-Shift Rotation)** | eSLAM (Liu et al., 2019) | Rotates descriptor via bit-shifts on circularly symmetric pattern | Approximate discrete rotation | Low LUT cost, **severe accuracy loss**; incompatible with ORB-SLAM3 BoW vocabulary |
| **Oriented FAST + Learned rBRIEF (Chosen)** | **ORB / ORB-SLAM3 / VslamCihuyy** | Ring comparators (FAST), shift-add moments (`IC_Angle`), 256-bit steered binary tests, `XOR + popcount` Hamming distance | Multi-scale pyramid + 64-sector continuous steering | **Optimal:** integer/binary datapath, line-buffer streaming, 1-cycle 256-bit `XOR + popcount` |

### 2.3 Comparison of Prior FPGA VSLAM Architectures vs. `VslamCihuyy`

| Design Aspect | Fang et al. (FPL 2017) | eSLAM — Liu et al. (DAC 2019) | Vemulapati & Chen (`arXiv:2207.08405`, 2022) | **VslamCihuyy (Ours — Kria KV260)** |
|---|---|---|---|---|
| **Target SoC Platform** | Altera Stratix V / FPGA | Xilinx Zynq-7000 (`XC7Z045`) | Xilinx Zynq UltraScale+ (`ZU3EG` Ultra96) | **AMD/Xilinx Kria KV260 (`xck26` Zynq US+)** |
| **Multi-Scale Pyramid** | 2 levels stored in on-chip frame buffers (high BRAM) | Resizer reads/writes intermediate scales via DRAM; single time-shared extractor | **4-level concurrent streaming** (`5/6` mod-6 bilinear), zero frame buffers | **4-level concurrent streaming** (`orb_pyr_scaler`, `(nrm+12)*5243 >> 17`), zero frame buffers |
| **Corner Detector & Blur** | FAST + Gaussian | FAST + smoothing | Shared 7×7 window: FAST-16 SAD + DSP-free `[1,6,15,20,15,6,1]` Gaussian | Shared `orb_window7`: `orb_fast_core` (SAD) + `orb_nms3x3` + DSP-free `orb_gauss7` (`>>12`) |
| **Orientation (`IC_Angle`)** | CORDIC `atan2` | CORDIC / coupled | Sliding column moments + **sectorized `tan` LUT comparators** (no CORDIC/divider) | 15-clk `orient_core`: 37-row BRAM + `pipelined_adder_tree` + **64-sector Q5.8 `TAN_TABLE`** |
| **Descriptor Engine** | rBRIEF (8-bit pixels) | **RS-BRIEF** (bit-shift rotation; drops accuracy) | **6-bit patch quantization** (`-25%` FFs, `-3.9%` acc impact) + `cos/sin` dispatch rBRIEF | **6-bit `37×37` patch (`8214b`)** + `Q1.7` `trig_decoder` + 256-bit rBRIEF (`rbrief` / `rbrief_fast`) |
| **Feature Matching** | None (extractor only) | Brute-force / heap threshold matcher | Heap-based Hamming threshold matcher | **Bit-exact ORB-SLAM3 guided matcher** (`8` URAM lanes, `[lo,hi)` grid window, float-LUT Lowe ratio, 1-to-1 steal, 30-bin rot hist) |
| **SLAM Back-End** | External CPU | Motion-only BA (**no Local BA, no Loop Closing** $\rightarrow$ high drift) | Full ORB-SLAM Tracking + **Local BA + Loop Closing** on ARM PS | PS QuadTree culling, undistort, RANSAC Pose, DLT + **soft-L1 BA** (`sw/host/` & ORB-SLAM3 bridge) |

### 2.4 Algorithmic-to-Hardware Design Decisions Adopted in `VslamCihuyy`
1. **Exact `5/6` Rational Scale Factor (`1/1.2`):** Replaces floating-point coordinate multiplication with modulo-6 counters (`cx6`, `cy6` $\in \{0..5\}$), 25 integer bilinear weight combinations, and multiplier-shift normalization by $1/25 \approx 5243 / 2^{17}$.
2. **Multiplier-Free Binomial Gaussian (`7×7`):** Replaces floating-point $\sigma=2$ convolution with separable Pascal row `[1, 6, 15, 20, 15, 6, 1]` and `>> 12` right-shift (`0` DSPs, 2-clock latency).
3. **CORDIC-Free 64-Sector Centroid Quantizer:** Instead of dividing $m_{01}/m_{10}$ or running multi-cycle CORDIC, `orient_quantizer` tests $|m_{01}| \cdot 2^8$ against $|m_{10}| \cdot \text{TAN\_TABLE}[k]$ across 16 sector boundaries per quadrant (`N_SECT = 64`, $5.625^\circ$ resolution).
4. **6-Bit Patch Quantization (`g_pixel[7:2]`):** Following Vemulapati & Chen's ablation study (`25%` flip-flop reduction across the `37×37` patch register array with minimal trajectory impact), rBRIEF buffers 6-bit Gaussian intensities (`8,214` bits instead of `10,952` bits per buffered patch).
5. **Exact Float-to-Integer Matching (`ratio_lim[257]` & Grid Counting Sort):** Reproduces ORB-SLAM3 `SearchForInitialization` *bit-for-bit* (`1,883/1,883` matches on EuRoC `MH_01`), avoiding the `0.6f` IEEE-754 float-rounding discrepancy (which causes 18 mismatches under naive `10*best < 6*best2` integer math) via a 257-entry precomputed threshold table.

---

## 3. Computation Decomposition & Hardware Architecture

### 3.1 HW/SW (PL vs. PS) Workload Partitioning

| Stage | Location | Computational Complexity | Rationale for Placement |
|---|---|---|---|
| **4-Level Pyramid (`÷1.2`)** | **PL** | $\mathcal{O}(W \cdot H)$ streaming (`~1.96×` input pixels) | Line-buffered `2×2` stencil eliminates DRAM round-trips |
| **7×7 Gaussian + FAST-16 + 3×3 NMS** | **PL** | $\mathcal{O}(W \cdot H)$ (`49`-px window + `16`-ring + `9`-px NMS) | Massive bit/pixel parallelism; `1` pixel/clock per level |
| **37×37 `IC_Angle` + 256-bit rBRIEF** | **PL** | $\mathcal{O}(W \cdot H)$ moments + $256$ rotated pairs/kp | Recursive column sums + wide shift registers keep patches on-chip |
| **Buffer-A DMA Packetizer** | **PL** | $\mathcal{O}(N_{\text{kp}})$ (`64 B` hdr + `40 B`/kp) | Coalesces asynchronous multi-level keypoints into burst AXI4-Stream |
| **OctTree Culling, Scale & Undistort** | **PS** | $\mathcal{O}(N_{\text{kp}} \log N_{\text{kp}})$, iterative float (`N ≤ 1024`) | Recursive tree splitting & 8-iter Brown-Conrady run in `< 1 ms` on ARM |
| **64×48 Grid Counting Sort (Buffer B)** | **PS** | $\mathcal{O}(N_{\text{train}})$ counting sort | Converts irregular 2D cell lists into a single contiguous `[lo, hi)` scan range for PL |
| **Guided Hamming Matcher** | **PL** *(or PS fallback)* | $\mathcal{O}(N_{\text{query}} \cdot N_{\text{cand}})$ × 256-bit popcount | 8 URAM lanes evaluate `2,048` descriptor bits/clock with `0` DSPs |
| **RANSAC Pose, Triangulation & BA** | **PS** | Sparse SVD / Cholesky / Levenberg-Marquardt | Double-precision matrix math, dynamic graph structures, outlier loops |

### 3.2 End-to-End System Dataflow

```mermaid
flowchart TB
    subgraph PL_FE["Zynq UltraScale+ PL — ORB Extractor Front-End"]
        AXIS_IN["AXI4-Stream MM2S Input\n(32-bit LE Pixel Beats)"] --> INFIFO["orb_input_fifo\n(FWFT Byte Serializer)"]
        INFIFO --> PYR["orb_image_pyramid\n(L0 Passthrough + 3x orb_pyr_scaler 5/6)"]
        PYR -->|"4 Concurrent Pixel Streams\n(L0: 640x480 .. L3: 370x277)"| LVL["4x orb_extractor_level\n(Window7 -> FAST+NMS || Gauss7\n-> Orient 16-clk + 37x37x6b Buf -> rBRIEF)"]
        LVL -->|"4x Feature Streams"| ARB["4x kp_fifo + Priority Arbiter\n(Strict L0 -> L1 -> L2 -> L3)"]
        ARB --> RW["orb_record_writer\n(BRAM Buffer -> 64-bit AXIS Buffer A)"]
    end

    subgraph PS_SW["ARM Cortex-A53 PS — SLAM Host & Backend (sw/host/ & ORB-SLAM3)"]
        RW ==>|"AXI DMA S2MM: Buffer A\n('ORBK' 64B Hdr + N x 40B Records)"| PARSE["orb_records.py\nBuffer-A Parser"]
        PARSE --> OCT["distribute_oct_tree (450 kps)\n+ Scale (1.2^lvl) + Brown-Conrady Undistort"]
        OCT --> PACKB["pack_matcher_buffer_b\n(64x48 Grid Sort, Signed Q10.8/Q11.8, ratio_lim[257])"]
        POSE["8-pt RANSAC Essential Matrix\n+ DLT Triangulation + Soft-L1 BA"]
    end

    subgraph PL_BM["Zynq UltraScale+ PL — Guided ORB Matcher (hw/matcher/)"]
        PACKB ==>|"AXI DMA MM2S: Buffer B\n(Ratio LUT + Train + Query)"| MATCH["orb_match_top\n(8x URAM Lanes: Gate + XOR/Popcount\n+ Ratio + 1-to-1 Steal + 30-Bin Hist)"]
    end

    MATCH ==>|"AXI DMA S2MM\n(32-bit Match Index + Dist)"| POSE
```

### 3.3 PL Extractor Micro-Architecture (`hw/frontend_top/`)

1. **Cascaded Streaming Pyramid (`orb_image_pyramid`):**
   - Level 0 passes raw `Q8.0` pixels directly; three cascaded `orb_pyr_scaler` stages produce `L1 (533×400)`, `L2 (444×333)`, and `L3 (370×277)` for a `640×480` input (`4` clocks latency per scaler stage).
   - Each scaler uses one `IMG_W × 8-bit` BRAM row buffer to form a `2×2` window, computes $w_{00}p_{00} + w_{01}p_{01} + w_{10}p_{10} + w_{11}p_{11} \in [0, 6375]$ (`Q13.0`), and normalizes via `((acc + 12) * 5243) >> 17`.
2. **Parallel Corner Detection & Smoothing (`orb_frontend_level`):**
   - `orb_window7` buffers 6 rows (`IMG_W × 48-bit` BRAM) to emit a `392-bit` (`49 × 8-bit`) window every clock (`2`-clock latency) shared by two parallel branches:
     - **FAST + NMS (`6` clocks total):** `orb_fast_core` (`3` clk) checks 9 contiguous brighter/darker pixels on the 16-pixel Bresenham ring against `FAST_THR = 20` and computes the 16-pixel SAD score (`Q12.0`, `0..4080`); `orb_nms3x3` (`3` clk) buffers 2 score rows (`MAP_W × 24-bit`) and suppresses non-maxima over `3×3`.
     - **Binomial Blur (`2` clocks):** `orb_gauss7` convolves the `7×7` window with separable `[1, 6, 15, 20, 15, 6, 1]` using shift-add trees and `>> 12` truncation to `Q8.0`.
3. **Keypoint-Gated Streaming Orientation (`orient_top`, `16` clocks):**
   - `orient_linebuf` (`37`-row BRAM, `2` clk) $\rightarrow$ `orient_colsum` (`pipelined_adder_tree`, `7` clk) computes column sum $S(c) = \sum_{r=-18}^{18} I(r,c)$ and vertical moment $m_{01}(c) = \sum_{r=-18}^{18} r \cdot I(r,c)$.
   - `orient_moments` (`2` clk) maintains a 37-column delay line to update sliding $37\times 37$ moments recursively in $\mathcal{O}(1)$ additions per pixel:
     $$m_{00}(x) = m_{00}(x-1) + S_{\text{new}} - S_{\text{old}}, \quad m_{01}(x) = m_{01}(x-1) + m_{01,\text{new}} - m_{01,\text{old}}$$
   - `orient_quantizer` (`4` clk) maps $(m_{10}, m_{01})$ into `(quadrant[1:0], sector[3:0])` (`64` sectors) via `orient_tan_table.svh` (`Q5.8`).
   - `orient_top` filters out keypoints within the 18-pixel Gaussian border, queues valid NMS keypoints in `kp_fifo`, and pairs them against `orient_core` via `kp_match` (`+1` clk).
4. **Cycle-Exact Bridges & Window Alignment (`orb_extractor_level`):**
   - **Reset & Coordinate Bridge:** Translates active-high `rst` to `rst_n = ~rst`, synthesizes Gaussian `sof` at `(0,0)` of the `(W-6)×(H-6)` interior raster, shifts NMS keypoints by `(-3,-3)` before `orient_top`, and restores `(+3,+3)` at output.
   - **Score & Patch Lockstep:** `u_score_fifo` mirrors the 18-px border filter in lockstep with `orient_top`. Simultaneously, a 6-bit `orient_linebuf` (`g_pixel[7:2]`) + `13`-clock pipeline delay (`7+2+4`) + `37`-column shift register captures the exact `37×37×6-bit` (`8,214`-bit) patch at cycle 16 (`ori_out_valid`), queues it in `u_win_fifo`, and transposes column-major to row-major for `rbrief_top`.
5. **Rotated BRIEF (`rbrief_top`) & Multi-Level Arbitration (`orb_frontend_top` + `orb_record_writer`):**
   - `trig_decoder` converts `(quad, sector)` combinationally to signed `Q1.7` $(\cos\theta, \sin\theta) \in [-128, +128]$.
   - On `main`, `rbrief.sv` evaluates 1 steered point pair per clock (`257` clocks/keypoint); on `origin/Raegrand`, `rbrief_fast.sv` evaluates all 256 pairs in parallel (`II = 1`, 2-stage pipeline).
   - `orb_frontend_top` buffers concurrent `L0..L3` outputs in four FIFOs and drains them with strict `L0 -> L1 -> L2 -> L3` priority into `orb_record_writer`.

### 3.4 PL Guided Matcher Micro-Architecture (`hw/matcher/` on Feature Branches)
- **8 Parallel Comparison Lanes (`orb_lane.sv` × 8):** Train descriptors and metadata are cyclically partitioned modulo 8 across **32 descriptor URAMs (`2,048 bits/clock`) + 8 metadata URAMs**, preserving K26 BRAM tiles for the extractor's line buffers.
- **Per-Clock Candidate Pipeline (`II = 1`):** Each lane checks index bounds `[lo, hi)`, validity, pyramid level `[min_lvl, max_lvl]`, exact window $|x_j - q_x| < r \land |y_j - q_y| < r$, and one-to-one availability (`d < matched_dist[j]`), computes combinational 256-bit `XOR` + adder-tree `popcount` (`0` DSPs), and tracks lane-local `(best, best2, best_idx)`.
- **Sequential Query Semantics (`orb_match_core.sv`):** Queries execute sequentially while candidate scanning is 8-way parallel so ORB-SLAM3's order-dependent **one-to-one match stealing** and **30-bin rotation-consistency histogram** (top-3 bins with 10% height rule) match software bit-for-bit.

### 3.5 PS/PL Binary Wire Protocols (`vslam_cfg_pkg.sv` / `orb_records.py`)
- **Buffer A (PL Extractor $\rightarrow$ PS DDR4, 64-bit LE AXI4-Stream):**
  - **64-Byte Frame Header:** `MAGIC_ORBK` (`0x4B42524F`), `FMT_VER` (`0x0001`), `frame_id`, `n_records`, `timestamp_ns`, `width`, `height`, `n_dropped`, `status`, and per-level counts `L0..L7`.
  - **40-Byte Feature Record (`5 × 64-bit` words):** Words `0..3` = `desc[255:0]` (little-endian); Word `4` = `{reserved[3:0], angle16[15:0], score[15:0], valid[0], level[2:0], y[11:0], x[11:0]}` (`angle16`: $65536 = 360^\circ$).
- **Buffer B (PS DDR4 $\rightarrow$ PL Matcher, 64-bit LE AXI4-Stream):**
  - `257 × 64-bit` precomputed `ratio_lim[best2]` words $\rightarrow$ `n_train × 5` words (`256-bit` desc + packed `{valid, level, angle16, y_fp, x_fp}`) $\rightarrow$ `n_query × 6` words (`256-bit` desc + window/level/range `[lo, hi)` metadata).

---

## 4. Performance Matrix, Implementation Progress & Verification

### 4.1 RTL Datapath Latency, Throughput & Precision Matrix (`main` @ `af532b9`)

| Module | Path | Fixed-Point Format | Pipeline Latency | Peak Throughput | Key On-Chip Memory |
|---|---|---|---|---|---|
| `orb_input_fifo` | `hw/pyramid/rtl/` | `S_DATA_W` $\rightarrow$ `Q8.0` | FWFT (`1` clk) | `1` px/clk | `DEPTH × S_DATA_W` FIFO |
| `orb_pyr_scaler` (×3) | `hw/pyramid/rtl/` | `Q8.0` $\rightarrow$ `Q13.0` acc $\rightarrow$ `Q8.0` | `4` clk / stage (`4, 8, 12` clk) | `1` in-px/clk (`5/6` out rate) | `1 × IMG_W × 8b` BRAM/stage |
| `orb_window7` | `hw/fast/rtl/` | `49 × Q8.0` (`392b`) | `2` clk after `(6,6)` | `1` window/clk | `IMG_W × 48b` BRAM (6 rows) |
| `orb_fast_core` | `hw/fast/rtl/` | `Q8.0` thr $\rightarrow$ `Q12.0` SAD (`0..4080`) | `3` clk | `1` score/clk | Pipeline regs only |
| `orb_nms3x3` | `hw/fast/rtl/` | `Q12.0` $\rightarrow$ `{score12, y12, x12}` | `3` clk | `1` px/clk | `MAP_W × 24b` BRAM (2 rows) |
| `orb_gauss7` | `hw/gaussian/rtl/` | `Q20.0 >> 12` $\rightarrow$ `Q8.0` | `2` clk | `1` px/clk (`0` DSPs) | Pipeline regs only |
| `orient_core` / `orient_top` | `hw/orientation/rtl/` | `m00`: `Q19.0`, `m10/m01`: signed `22b`, `TAN`: `Q5.8` | `15` clk (`core`) / `16` clk (`top`) | `1` window or kp/clk | `37`-row BRAM + `37`-col SR + `kp_fifo` |
| `trig_decoder` + `rbrief` | `hw/rbrief/rtl/` | `Q6.0` patch (`8214b`), signed `Q1.7` `cos/sin` | `257` clk/kp (`main`) / `2` clk (`rbrief_fast`*) | `1/257` kp/clk (`main`) / `1` kp/clk* | `256`-entry pattern ROM |
| `orb_record_writer` | `hw/frontend_top/rtl/` | `64B` hdr + `40B` rec (`AXIS64`) | Frame-buffered burst | `64` bits/clk (`5` clks/kp) | `2^REC_AW × 296b` BRAM/URAM |
| `orb_match_top`* | `hw/matcher/rtl/`* | Signed `Q11.8` `(x,y)`, `16b` angle, `9b` dist | `~5·N_tr + Σ(⌈range/8⌉ + 20)` | `8` descriptors/clk (`2048b/clk`) | `40` URAM + `10.5` BRAM36 |

*\*Implemented and verified on unmerged branches `origin/dev/feature-matching` / `origin/Raegrand`.*

### 4.2 Baseline Verification Matrix (`integ/pl-unify` / `main` @ `af532b9` — Linux Regression)
Executed via `scripts/run_all.sh` (`iverilog -g2012 -Wall` + `vvp` + `python3`), logged in `build/logs/full_verify.log`: **`11 / 11 PASSED, 0 FAILED`**.

| Testbench / Suite | Target DUT | Resolution / Stimulus | Verified Quantitative Result | Status |
|---|---|---|---|---|
| `tb_image_pyramid` | `orb_image_pyramid` | `480×640` (`test.png`), 1 frame | `L1=213,200`, `L2=147,852`, `L3=102,490` px + accumulators + EOL/EOF (`0` err) | **PASS** |
| `tb_orb_pyramid_top` | `orb_pyramid_top` | `480×640`, 32-bit AXIS, `FIFO=16`, 2 frames | `460,739` back-pressure/stall cycles, `0` pixel drops or mismatches | **PASS** |
| `tb_frontend` | `orb_frontend_top` (`EXT=0`) | `480×640` (`FAST_THR=20`) | `L0..L3` Gauss, FAST score & NMS bit-exact (`4510, 2849, 1890, 1329` kps) | **PASS** |
| `tb_system_top` | `orb_frontend_top` (`EXT=1`) | `144×108`, mid-frame reset, 10% bubbles | **`459 / 459` features bit-exact** (`L0=217, L1=139, L2=68, L3=35`), `arb_err=0`, `rst_leak=0` | **PASS** |
| `tb_record_writer` | `orb_record_writer` + `orb_frontend_top` | Empty, overflow+stall, mid-frame rst, live `96×84` | Exact `n_dropped=3` on cap overflow, `18,424 B` `frame0_rtl.bin` SHA-256 match, `21` live feats (`0` err) | **PASS** |
| `tb_orient` (`gap=0` & `40`) | `orient_core` + `orient_top` | `96×64`, `0%` and `40%` valid bubbles | `1,680 / 1,680` core windows + `60 / 60` gated keypoints bit-exact (2 runs) | **PASS (×2)** |
| `tb_trig_decoder` | `trig_decoder` | Exhaustive `4 × 16` sectors | `64 / 64` signed `Q1.7` `(cos, sin)` pairs exact | **PASS** |
| `tb_rbrief` / `tb_rbrief_top` | `rbrief`, `rbrief_top` | `100` `37×37×6b` patches + angles | `100 / 100` 256-bit descriptors bit-exact vs Python golden (2 runs) | **PASS (×2)** |
| `test_backend.py` (Tests A–E) | `vslam_cfg`, `orb_records`, `orb_backend` | `frame0_rtl.bin` + real pair + synthetic 3D scene | `459` rec parsed, OctTree `180` kps, undistort err `1.59e-14 px`, `256` real matches, 3D pose **`R_err = 0.51°`**, **`t_err = 1.85°`**, **`med_reproj = 0.16 px`** | **PASS** |

### 4.3 Documented FPGA Resource, Timing & Benchmark Matrices (Feature Branches)

> **Important Attribution Note:** Vivado synthesis/place-and-route was **not** run on `main` (`af532b9`) during this session (local machine has `iverilog`/`vvp` only). The tables below quote documented Vivado reports from `origin/dev/feature-matching` (`@ 873c1e9`) and `origin/Raegrand` (`@ 15ea2e8`).

#### A. Guided Matcher Standalone Implementation — Kria K26 Post-Route OOC @ `300 MHz` (`origin/dev/feature-matching` & `origin/Raegrand`)

| Metric | Vitis HLS (`orb_match_hls.c`) | Hand-Written SV RTL (`orb_match_top.sv`) | CPU Reference (`ORB-SLAM3` C++) |
|---|---|---|---|
| **EuRoC `MH_01` Accuracy (5 pairs)** | **`1,883 / 1,883` bit-exact** | **`1,883 / 1,883` bit-exact** (+60 random stall tests) | Golden reference (`SearchForInitialization`) |
| **Post-Route Timing (`300 MHz`)** | Met (`WNS = +0.122 ns`, $f_{\max} \approx 311\text{ MHz}$) | Met (`WNS = +0.047 ns`, $f_{\max} \approx 304\text{ MHz}$) | Ryzen 7 8840HS desktop CPU |
| **CLB LUTs** (of `117,120`) | `11,103` (`9.5%`) | `11,508` (`9.8%`) | — |
| **CLB Flip-Flops** (of `234,240`) | `11,022` (`4.7%`) | `4,759` (`2.0%`) | — |
| **BRAM36 Tiles** (of `144`) | `30` (`21.0%`) | `10.5` (`7.3%`) | — |
| **URAM288 Blocks** (of `64`) | `40` (`62.5%`) | `40` (`62.5%`) | — |
| **DSP Slices** (of `1,248`) | `0` (`0.0%`) | `0` (`0.0%`) | — |
| **Init Pair Latency (`mh01_1500_10`: 5003×5002)** | `300,781` cycles (**`1.00 ms`**) | `268,157` cycles (**`0.89 ms`**) | **`5.0–6.5 ms`** (`5.6×–7.3×` slower than RTL) |

#### B. Unified Full PL (`vslam_pl_top` = Extractor IP + `rbrief_fast` + Matcher) — Kria K26 Post-Synth OOC @ `200 MHz` (`origin/Raegrand`, Vivado 2026.1 `build/vivado_ooc_v2/`)

| Kria K26 Resource (`xck26-sfvc784-2LV-c`) | Used | Available | Utilization | Architectural Breakdown |
|---|---:|---:|---:|---|
| **CLB LUTs** | `62,005` | `117,120` | **`52.94%`** | `59,965` Logic LUTs + `1,984` SRLs + `56` LUTRAM |
| **CLB Registers (FFs)** | `79,207` | `234,240` | **`33.81%`** | `0` latches, `0` async-reset FFs |
| **Block RAM Tiles (`RAMB36` eq.)** | `52.5` | `144` | **`36.46%`** | `44` `RAMB36E2` + `17` `RAMB18E2` (line buffers & FIFOs) |
| **UltraRAM (`URAM288`)** | `50` | `64` | **`78.13%`** | `40` in `orb_match_top` (8 lanes) + `10` in `orb_record_writer` |
| **DSP48E2 Slices** | `55` | `1,248` | **`4.41%`** | `52` in 4× `orient_quantizer` + `3` in `orb_image_pyramid` (`0` in rBRIEF/Matcher) |
| **Timing @ `200 MHz` (`5.000 ns` OOC)** | **`WNS = +1.138 ns`** | `TNS = 0.000 ns` | **`0` failing** | `164,221` endpoints checked (provisional OOC constraint) |

### 4.4 Implementation Progress & Open Risks

| Milestone / Component | Status on `main` (`af532b9`) | Status on Unmerged Branches (`origin/dev/feature-matching`, `origin/Raegrand`) | Remaining Action / Open Risk |
|---|---|---|---|
| **4-Level Pyramid, FAST, NMS, Gauss, Orientation, rBRIEF** | **Done & Verified (`11/11` PASS)** | Upgraded (`rbrief_fast` `II=1`, OpenCV `bit_pattern_31_`) | Merge `rbrief_fast` + OpenCV pattern onto `integ/pl-unify` |
| **Buffer-A Record Writer & PS Host Backend (`sw/host/`)** | **Done & Verified (Tests A–E)** | Extended to video pipeline + `Q11.8` Buffer-B alignment (`tb_ps_bufb_match`) | Unify `Q10.8` vs `Q11.8` coordinate width across `main` & matcher |
| **AXI-Stream Input Wrapper & Unified `vslam_pl_top`** | **Pending** (`orb_input_fifo` unwired) | **Done** (`orb_extractor_ip.sv` + `vslam_pl_top.sv` + OOC synth) | Port & verify with self-checking Icarus TB on `integ/pl-unify` |
| **Hardware Guided Matcher (`hw/matcher/`)** | **Stubbed** (`.gitkeep`) | **Done & Verified** (`1,883/1,883` EuRoC + 300 MHz post-route OOC) | Port SV matcher into unified `scripts/rtl.f` & regression suite |
| **Full Block-Design P&R & On-Board KV260 Execution** | **Not Verified (`UNKNOWN`)** | OOC synth/route only; PS+AXI-DMA bitstream **Not Verified** | Build Vivado Zynq US+ block design, route full chip, benchmark ARM Cortex-A53 vs. PL on KV260 |
| **System / Algorithmic Scope Limits** | `4` pyramid levels (`L0..L3`), single `FAST_THR=20` | Intentional (`8` levels would exceed K26 LUT/BRAM without time-sharing) | Camera interface, target FPS, and final system clock remain open specs |
