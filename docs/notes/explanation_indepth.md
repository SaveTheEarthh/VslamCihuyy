# VslamCihuyy: In-Depth First-Principles Hardware & System Explanation

> **Repository Snapshot & Branch Context**
> - **Checked-out baseline (`integ/pl-unify` / `main` @ `af532b9`):** Implements the centralized parameter source ([`common/rtl/vslam_cfg_pkg.sv`](common/rtl/vslam_cfg_pkg.sv) + [`common/model/vslam_cfg.py`](common/model/vslam_cfg.py)), 4-level streaming ORB front-end (`orb_frontend_top.sv`), sequential `rbrief.sv` (`257 clk/kp`), Buffer-A DMA packetizer (`orb_record_writer.sv`), and Python PS SLAM backend (`sw/host/orb_records.py`, `sw/host/orb_backend.py`).
> - **Unified PL integration branch (`origin/Raegrand` @ `15ea2e8`):** Adds the KV260 top-level wrapper `hw/frontend_top/rtl/vslam_pl_top.sv`, the AXI4-Lite/AXIS extractor IP wrapper `hw/frontend_top/rtl/orb_extractor_ip.sv`, the 8-lane hardware descriptor matcher `hw/matcher/rtl/orb_match_top.sv`, and the zero-multiplier 2-stage parallel descriptor engine `hw/rbrief/rtl/rbrief_fast.sv` (`rbrief_lut.svh`), alongside Vivado 2026.1 Kria K26 out-of-context synthesis (`200 MHz`, `WNS = +1.138 ns`).
> - Where parameter defaults evolved between `main` and `origin/Raegrand` (e.g., `REC_AW: 10 -> 13`, `KP_FIFO_AW: 9 -> 10`, Buffer-B coordinates `Q10.8 -> Q11.8`, and `rbrief.sv` `257 clk/kp` -> shared `rbrief_fast.sv` `II = 1`), both values and the engineering reasons behind the upgrade are documented explicitly below.

---

# Section 1: High-Level System Overview, PS↔PL Dataflow, and Top-Level Port & AXI Interfaces

## 1.1 First-Principles System Overview: Why Hardware/Software Co-Design for VSLAM?

### What Visual SLAM Must Solve Every Frame
**Visual Simultaneous Localization and Mapping (VSLAM)** estimates a moving camera's 6-degree-of-freedom (6-DoF) pose—3D rotation $\mathbf{R} \in \mathrm{SO}(3)$ and translation $\mathbf{t} \in \mathbb{R}^3$—while simultaneously reconstructing a sparse 3D point cloud $\mathcal{M} = \{\mathbf{X}_k \in \mathbb{R}^3\}$ of the environment from grayscale video frames $I_0, I_1, \dots$ alone.

Following the **ORB-SLAM3** paradigm (and the **VSLAM2022** FPGA accelerator architecture), every frame pair passes through four mathematical stages:
1. **Multi-Scale Feature Detection (Scale-Space oFAST):** Downsample the raw frame into an image pyramid ($s = 1.2\times$ per level) and detect repeatable intensity corners (FAST-9-16 + 3×3 Non-Maximum Suppression) at every scale so physical landmarks remain recognizable whether viewed from $0.5\text{ m}$ or $5\text{ m}$.
2. **Rotation-Invariant Binary Description (IC_Angle + Steered rBRIEF):** Smooth each pyramid level with a 7×7 Gaussian filter to suppress sensor shot noise, measure each corner's dominant brightness-gradient direction $\theta = \operatorname{atan2}(m_{01}, m_{10})$ over a $37 \times 37$ patch, and steer 256 learned point-pair intensity comparisons by $\theta$ to pack a compact **256-bit binary fingerprint** (descriptor).
3. **Cross-Frame Feature Matching:** Match 256-bit descriptors between Query frame $F_{t-1}$ and Train frame $F_t$ using Hamming distance ($\operatorname{popcount}(d_q \oplus d_t)$), spatial search windows, Lowe's nearest-neighbor ratio test ($d_{\text{best}} < \rho \cdot d_{\text{best2}}$), one-to-one ownership disambiguation, and 30-bin global rotation-histogram outlier rejection.
4. **Geometric Pose Estimation & Optimization:** Undistort matched 2D pixel coordinates using camera calibration intrinsics/distortion coefficients, solve epipolar geometry via **RANSAC** (Essential matrix $\mathbf{E} = [\mathbf{t}]_\times \mathbf{R}$), triangulate 3D landmarks via Direct Linear Transform (**DLT**), and refine $(\mathbf{R}, \mathbf{t}, \{\mathbf{X}_k\})$ by minimizing reprojection error via non-linear **Bundle Adjustment (BA)**.

### First-Principles Partitioning Across Kria KV260 PS and PL
The **AMD/Xilinx Kria KV260** (`xck26-sfvc784-2LV-c` Zynq UltraScale+ MPSoC) couples a quad-core **ARM Cortex-A53 Processing System (PS)** with **Programmable Logic (PL)** fabric (117,120 CLB LUTs, 234,240 FFs, 144 Block RAM tiles, 64 UltraRAM288 blocks, and 1,248 DSP48E2 slices) sharing external **DDR4** memory over high-bandwidth AXI interconnects.

A pure-CPU implementation bottlenecks on Stages 1–3 because touching every pixel across multiple pyramid levels with 7×7 and 37×37 stencils plus $O(N_{\text{query}} \times N_{\text{train}})$ 256-bit Hamming sweeps burns billions of scalar instructions per second. Conversely, a pure-FPGA implementation is ill-suited for Stage 4 because tree-based spatial culling and iterative sparse linear algebra (`SVD`, `Levenberg-Marquardt`) exhibit irregular control flow, dynamic memory allocation, and double-precision floating-point sensitivity.

**VslamCihuyy** partitions the pipeline at the exact boundary where regular fixed-point streaming ends and irregular floating-point geometry begins:

| Subsystem | Location | Workloads Assigned | Why It Belongs There (First Principles) |
|---|---|---|---|
| **ORB Feature Extractor (`u_extractor`)** | **PL** (`orb_extractor_ip`) | 4-level $5/6$ pyramid, 7×7 windowing, FAST-16 + SAD score, 3×3 NMS, 7×7 Gaussian, 37×37 `IC_Angle`, 256-bit `rbrief_fast`, Buffer-A packetization | 100% deterministic raster dataflow (`1 px/clk`), small fixed-point integers (`Q8.0`, `Q6.0`, `Q5.8`), BRAM/SRL sliding line buffers eliminate random DDR reads, 375-way parallel LUT muxing + 256 comparators run in 1 clock (`II = 1`). |
| **Mid-End Conditioning** | **PS** (`orb_records.py`, `orb_backend.py`) | Buffer-A unpack, ORB-SLAM3 QuadTree culling (`distribute_oct_tree`), $1.2^L$ scale-to-L0, iterative Brown-Conrady undistortion, $64 \times 48$ spatial grid sort, Buffer-B packing | Operates only on sparse keypoints ($\sim 450$–$2,000$/frame instead of $307,200$ pixels/frame); recursive tree splitting and $8$-iteration radial-tangential polynomial inversion map cleanly to ARM NEON/FPU caches. |
| **ORB Hardware Matcher (`u_matcher`)** | **PL** (`orb_match_top`) | 8-lane parallel 256-bit XOR + popcount, `Q11.8` bounding-box + pyramid-level gating, Lowe ratio LUT, 1-to-1 match stealing, 30-bin orientation histogram filter | Hamming distance on 256 bits is a single wide XOR + shallow LUT adder tree; 8 URAM-backed lanes evaluate **8 candidate pairs per clock**, turning quadratic $O(N_q N_t)$ descriptor matching into deterministic linear scan bursts. |
| **SLAM Geometric Back-End** | **PS** (`orb_backend.py`) | 8-point RANSAC Essential matrix (`600` iters), cheirality DLT triangulation, soft-L1 non-linear Bundle Adjustment | Consumes only compact matched index pairs ($\sim 100$–$400$ correspondences); requires `SVD`, eigensolvers, and sparse Jacobian optimization (`scipy` / Eigen / g2o). |

### Single Source of Truth for Hardware/Software Co-Verification
In heterogeneous PS+PL designs, silent drift between RTL bit widths, C/HLS structs, and Python host parsers is the #1 integration failure mode. VslamCihuyy eliminates this via [`common/rtl/vslam_cfg_pkg.sv`](common/rtl/vslam_cfg_pkg.sv):
- Compiled **first** in [`scripts/rtl.f`](scripts/rtl.f) so every SystemVerilog module and testbench imports `vslam_cfg_pkg::*` directly.
- Parsed at runtime via regular expressions by stdlib-only [`common/model/vslam_cfg.py`](common/model/vslam_cfg.py) (`CFG`), feeding identical image dimensions, Q-formats, FIFO depths, `"ORBK"` magic constants, and matcher thresholds to all golden models and `sw/host/` codecs (verified on `origin/Raegrand` via `python3 common/model/vslam_cfg.py --check`).

---

## 1.2 End-to-End PS ↔ DDR4 ↔ PL Dataflow & Binary Wire Protocols

On the Kria KV260 Zynq UltraScale+ SoC, the PS never bit-bangs pixel or descriptor data over register writes. Instead, **PS and PL communicate bulk tensors through shared DDR4 memory via two Direct Memory Access engines (`DMA0` and `DMA1`)**, while the PS orchestrates job startup, frame metadata, and completion polling via a single memory-mapped **AXI4-Lite** control port.

```mermaid
flowchart TB
    subgraph PS["ARM Cortex-A53 Processing System (PS) + Shared DDR4"]
        CAM["Raw Grayscale Frame I_t\n(IMG_W x IMG_H, 8-bit Q8.0)"]
        BUFA["DDR4 Buffer A (.bin)\n64B 'ORBK' Header + N x 40B Records"]
        MID["PS Mid-End (sw/host/)\n1. QuadTree Culling (450 kps)\n2. Scale x 1.2^lvl to L0\n3. Brown-Conrady Undistort\n4. 64x48 Grid Sort (Train)"]
        BUFB["DDR4 Buffer B (Matcher Job)\n257x u64 ratio_lim +\n5*n_train u64 + 6*n_query u64"]
        MATCH_BUF["DDR4 Match Array\nn_query x 32-bit {dist16, idx16}"]
        BACK["PS Geometric Back-End\n8-pt RANSAC Essential Matrix\n+ Cheirality DLT + Soft-L1 BA"]
    end

    subgraph DMA["Zynq PL AXI Interconnect & DMAs"]
        AXIL["PS M_AXI_HPM0_FPD\n(32-bit AXI4-Lite)"]
        DMA0["AXI DMA 0\nMM2S (32b) / S2MM (64b)"]
        DMA1["AXI DMA 1\nMM2S (64b) / S2MM (32b)"]
    end

    subgraph PL["vslam_pl_top.sv (Single Clock Domain: aclk, Active-Low Reset: aresetn)"]
        DEC["Registered 1-to-2 AXI4-Lite Decoder\naddr[8]==0 -> 0x000 | addr[8]==1 -> 0x100"]
        subgraph EXT["u_extractor : orb_extractor_ip (0x000..0x020)"]
            INFIFO["orb_input_fifo\n(32b->8b FWFT)"]
            FETOP["orb_frontend_top\n4-Lvl Pyramid + 4x Extractor\n+ Aged RR Arb + 1x rbrief_fast"]
            RW["orb_record_writer\n(8192-rec URAM -> AXIS64)"]
            INFIFO --> FETOP --> RW
        end
        subgraph MAT["u_matcher : orb_match_top (0x100..0x114)"]
            MCORE["orb_match_core\nlim_mem + 8x orb_lane (40 URAM)\n+ 1-to-1 Steal + 30-Bin Hist"]
        end
        DEC -->|"0x000..0x03F"| EXT
        DEC -->|"0x100..0x13F"| MAT
    end

    AXIL --> DEC
    CAM --> DMA0
    DMA0 -->|"s_axis_pix (32b + TLAST)"| INFIFO
    RW -->|"m_axis_rec (64b + TLAST)"| DMA0
    DMA0 --> BUFA
    BUFA --> MID --> BUFB --> DMA1
    DMA1 -->|"s_axis_match (64b)"| MCORE
    MCORE -->|"m_axis_match (32b + TLAST)"| DMA1
    DMA1 --> MATCH_BUF --> BACK
```

### Step-by-Step Walkthrough of One Complete Frame-Pair Pass

#### Phase 1: PL ORB Feature Extraction (`DDR4 Raw Frame -> DMA0 -> u_extractor -> DDR4 Buffer A`)
1. **PS Setup:** Software places the raw `IMG_W × IMG_H` 8-bit grayscale image (`640 × 480 = 307,200` bytes in production) in contiguous physical DDR4 memory, arms `DMA0 S2MM` to write into DDR4 **Buffer A**, arms `DMA0 MM2S` to read `FRAME_BEATS = (IMG_W * IMG_H + 3) / 4` (`76,800` 32-bit words), writes `THR` (`0x004`), `FRAME_ID` (`0x008`), `TS_LO` (`0x00C`), and `TS_HI` (`0x010`), and writes `0x1` (`start`) to `CTRL` (`0x000`).
2. **Inter-Frame Clean Reset (`ST_RESET`):** `orb_extractor_ip` latches `active_thr`, `active_frame_id`, and `active_ts`, pulses synchronous `fe_rst` for 3 `aclk` cycles to zero all pyramid/FAST/orientation coordinate counters and FIFOs cleanly without disturbing AXI, pulses `rw_frame_start`, and enters `ST_STREAM`.
3. **Pixel Streaming (`ST_STREAM`):** `DMA0 MM2S` pushes 4 grayscale pixels per 32-bit beat (`s_axis_pix_tdata[7:0]` = earliest pixel in raster order) into `orb_input_fifo`, which serializes 1 pixel/clock into `orb_frontend_top`. All four pyramid levels (`L0..L3`) extract keypoints, orientations, and 256-bit rBRIEF descriptors concurrently. Every completed feature writes immediately into `orb_record_writer`'s on-chip memory (`10 × URAM288`, `8,192` records deep on `origin/Raegrand`; `1,024`-deep BRAM on `main`).
4. **Pipeline Drain & Packet Emission (`ST_DRAIN -> ST_EMIT`):** Once `pix_cnt == IMG_W * IMG_H` pixels enter `orb_frontend_top`, `ST_DRAIN` waits `15` clocks for pipeline valid chains to fill and then waits until `fe_busy == 0`. It pulses `rw_frame_done`, causing `orb_record_writer` to stream **Buffer A** out over 64-bit `m_axis_rec_*` (`DMA0 S2MM`) into DDR4, asserting `m_axis_rec_tlast = 1` on the final 64-bit word and setting sticky `CTRL.done = 1`.

#### Wire Protocol 1: Buffer A (`m_axis_rec_*`, 64-bit Little-Endian)
Buffer A consists of a fixed **64-byte (`8 × 64-bit`) Header** followed by **`n_records × 40-byte` (`5 × 64-bit`) Feature Records** (`64 + 40 N` bytes total; if `n_records == 0`, `m_axis_rec_tlast` asserts on header word `h7`):

| Section | 64-bit Word | Byte Offset | Bit Layout (`[63:0]`, Little-Endian) | Meaning & Format |
|---|---|---|---|---|
| **Header (`64 B`)** | `h0` | `0x00` | `{16'd0, FMT_VER[15:0], MAGIC_ORBK[31:0]}` | `MAGIC_ORBK = 0x4B42524F` (`"ORBK"` in ASCII bytes `[0..3]`), `FMT_VER = 0x0001` |
| | `h1` | `0x08` | `{n_records[31:0], frame_id[31:0]}` | Latched frame ID and number of stored records (`0 .. 2^REC_AW`) |
| | `h2` | `0x10` | `timestamp_ns[63:0]` | 64-bit nanosecond capture timestamp (`{TS_HI, TS_LO}`) |
| | `h3` | `0x18` | `{status[15:0], n_dropped[15:0], IMG_H[15:0], IMG_W[15:0]}` | `status[0] = (n_dropped != 0)` overflow indicator |
| | `h4` | `0x20` | `{lvl_cnt3[15:0], lvl_cnt2[15:0], lvl_cnt1[15:0], lvl_cnt0[15:0]}` | Per-pyramid-level feature counts (`L0..L3`) |
| | `h5` | `0x28` | `{lvl_cnt7[15:0], lvl_cnt6[15:0], lvl_cnt5[15:0], lvl_cnt4[15:0]}` | Reserved `0` (`L4..L7` counts for 8-level spec compatibility) |
| | `h6..h7` | `0x30..0x38` | `64'd0`, `64'd0` | Reserved zero padding (`tlast = 1` on `h7` iff `n_records == 0`) |
| **Record $k$ (`40 B`)** | `w0..w3` | `+0x00..0x18` | `desc[63:0]`, `desc[127:64]`, `desc[191:128]`, `desc[255:192]` | 256-bit rBRIEF descriptor (`32` bytes little-endian) |
| | `w4` | `+0x20` | `{4'd0, angle16[15:0], 4'd0, score[11:0], 1'b1, 1'b0, lvl[1:0], y[11:0], x[11:0]}` | `[11:0]` `x`, `[23:12]` `y` (level px), `[26:24]` `level` (`0..3`), `[27]` `valid=1`, `[43:28]` `score` (`Q12.0` zero-ext), `[59:44]` `angle16` (`65536 = 360°`) |

> **Why `angle16` uses 16-bit binary angles (`65536 = 360°`):** Mapping `(feat_quad[1:0], feat_sector[3:0])` to `{q_img[1:0], sec_img[3:0], 10'd512}` centers each of the 64 sectors at `(bin + 0.5) * 1024` units so angle subtraction `(a1 - a2)` wraps modulo $360^\circ$ **for free** in 16-bit unsigned arithmetic (`orb_match_pkg::rot_bin`) without conditional `+360` branches!

#### Phase 2: PS Mid-End Conditioning & Buffer-B Packing (`sw/host/`)
1. **Unpack & Spatial Homogenization:** PS parses Buffer A (`parse_frame_bin`) and applies ORB-SLAM3's recursive QuadTree distributor (`distribute_oct_tree` in `orb_backend.py`) per pyramid level so up to `BACKEND_MAX_FEATURES = 450` keypoints are spread evenly across the image rather than clumped on one high-contrast texture.
2. **Scale-to-Level-0 & Undistortion:** Keypoint coordinates $(x_L, y_L)$ from pyramid level $L \in \{0,1,2,3\}$ are projected to Level-0 pixel space via $(x_0, y_0) = (x_L \cdot 1.2^L, y_L \cdot 1.2^L)$ and undistorted via `UNDISTORT_ITERS = 8` fixed-point iterations of the Brown-Conrady radial-tangential lens model (allowing slightly negative or $> W$ coordinates near image edges!).
3. **Grid Sorting & Buffer-B Serialization (`pack_matcher_job_stream`):** Train keypoints (Frame 2) are bucket-sorted by `(cell_x, cell_y)` over a `64 × 48` grid and quantized into **20-bit two's-complement signed `Q11.8` fixed-point** (`1` sign + `11` integer + `8` fractional bits, range $[-2048.0, +2047.996]$ px at $1/256\text{ px}$ precision; upgraded from `Q10.8` on `main` to match `orb_match_top`'s 20-bit fields).

#### Wire Protocol 2: Buffer B (`s_axis_match_*` In, 64-bit) & Match Stream (`m_axis_match_*` Out, 32-bit)
`DMA1 MM2S` streams `257 + 5 * n_train + 6 * n_query` 64-bit words into `u_matcher` in three back-to-back sections (no `tlast` required on input because `u_matcher` counts words against `N_TRAIN` and `N_QUERY`):

| Stream Direction | Section | Word Count | Bit Layout (`[63:0]` In / `[31:0]` Out) | Purpose |
|---|---|---|---|---|
| **`s_axis_match` (`64b` In)** | **1. Ratio LUT** | `257` words | `{55'd0, ratio_lim[k][8:0]}` (`k = 0..256`) | Precomputed $\lfloor \rho \cdot k \rfloor$ (`\rho = 0.9` init / `0.8` track) so hardware tests $d_{\text{best}} < \text{ratio\_lim}[d_{\text{best2}}]$ with zero multipliers |
| | **2. Train Set** | `n_train × 5` | `w0..w3`: `desc[255:0]`; `w4`: `{valid[63], 4'd0, lvl[58:56], angle16[55:40], y_q11_8[39:20], x_q11_8[19:0]}` | Striped round-robin across 8 parallel `orb_lane` URAMs (`row = j / 8`, `lane = j % 8`) |
| | **3. Query Set** | `n_query × 6` | `w0..w3`: `desc[255:0]`; `qm0`: `{4'd0, r_q12_8[59:40], y_q11_8[39:20], x_q11_8[19:0]}`; `qm1`: `{valid[63], use_win[62], 8'd0, max_lvl[53:51], min_lvl[50:48], hi[47:32], lo[31:16], angle16[15:0]}` | Fetched 1 query at a time; scans candidate rows `[lo/8 .. (hi+7)/8)` within `|tx - qx| <= r`, `|ty - qy| <= r`, and `lvl in [min_lvl, max_lvl]` |
| **`m_axis_match` (`32b` Out)** | **Match Results** | `n_query × 1` | `{best_dist[31:16], train_idx[15:0]}` (`tlast = 1` on `qi == n_query - 1`) | `train_idx` in sorted train array (`0xFFFF` if rejected by `th_dist`, Lowe ratio, 1-to-1 steal, or 30-bin top-3 rotation filter); `best_dist = 511` if no candidate in window |

---

## 1.3 Top-Level RTL (`vslam_pl_top.sv`), AXI First Principles, and Register Maps

### AMBA AXI4-Lite & AXI4-Stream from First Principles
Every external port on `vslam_pl_top.sv` (`origin/Raegrand`) speaks one of two AMBA AXI protocols clocked on rising-edge `aclk` with synchronous active-low reset `aresetn`:

1. **The Fundamental `VALID`/`READY` Handshake Law:**
   - Every AXI channel transfers one datum ("beat") on `posedge aclk` **if and only if `VALID == 1` and `READY == 1` simultaneously**.
   - **Rule 1 (Stability under back-pressure):** Once a sender asserts `VALID = 1`, it **must hold `VALID` and all payload signals (`TDATA`, `TLAST`, `AWADDR`, `WDATA`, etc.) constant** until a rising clock edge where `READY == 1`. Dropping `VALID` or mutating `TDATA` mid-stall corrupts or hangs downstream DMA state machines.
   - **Rule 2 (No combinational deadlock):** A sender's `VALID` **must never depend combinationally on `READY`**, and in AXI4-Lite slave design, keeping `AWREADY`/`WREADY` independent of `AWVALID`/`WVALID` prevents combinational handshake loops across interconnect crossbars.
2. **Why AXI4-Lite Has 5 Channels (`AW`, `W`, `B`, `AR`, `R`):**
   - **Write transactions** decouple Write Address (`AWADDR`, `AWVALID`, `AWREADY`) from Write Data (`WDATA`, `WSTRB[3:0]` byte lane enables, `WVALID`, `WREADY`), because Zynq interconnects may route address decode ahead of data—or deliver `WDATA` **before** `AWADDR`! Only after *both* `AW` and `W` have shaken hands does the slave return a Write Response (`BRESP = 2'b00` `OKAY`, `BVALID`, `BREADY`).
   - **Read transactions** send a Read Address (`ARADDR`, `ARVALID`, `ARREADY`) and return Read Data + status (`RDATA`, `RRESP = 2'b00` `OKAY`, `RVALID`, `RREADY`).
3. **Why AXI4-Stream Drops Addresses Entirely (`TDATA`, `TVALID`, `TREADY`, `TLAST`):**
   - High-throughput pixel and feature pipelines access memory sequentially. Stripping per-word addresses lets AXI DMA burst full DDR4 cache lines continuously at **1 beat per clock cycle**, using single-bit `TLAST` to mark packet/frame end boundaries for S2MM scatter-gather completion interrupts.

### Complete Top-Level Parameters & Ports of `vslam_pl_top.sv`
In `hw/frontend_top/rtl/vslam_pl_top.sv` (`origin/Raegrand`), all defaults come directly from `vslam_cfg_pkg`:
- **Parameters:** `S_DATA_W = 32` (`AXIS_PIX_W`), `FIFO_DEPTH = 1024` (`IN_FIFO_DEPTH`), `IMG_W = 640`, `IMG_H = 480`, `ROUND = 1`, `ENABLE_EXTRACTOR = 1`, `N_SECT = 64`, `KP_FIFO_AW = 10`, `OUT_FIFO_AW = 6`, `REC_AW = 13`, `MAGIC_ORBK = 32'h4B42_524F`, `FMT_VER = 16'h0001`, `PATTERN_FILE = "vectors/pattern_rom.hex"`.

| Port Group | Signal(s) | Dir | Width | Protocol & Exact Functional Role |
|---|---|---|---|---|
| **Clock & Reset** | `aclk` | In | `1` | Single PL clock domain (`200 MHz` provisional OOC constraint on K26) |
| | `aresetn` | In | `1` | Synchronous active-low reset (`!aresetn` resets AXI FSMs; inverted to `rst = ~aresetn` where needed) |
| **Unified AXI4-Lite Slave** | `s_axi_awaddr` | In | `12` | Byte write address (`0x000..0x03F` -> Extractor, `0x100..0x13F` -> Matcher via `awaddr[8]`) |
| (`4 KB` aperture) | `s_axi_awvalid`, `s_axi_awready` | In / Out | `1`, `1` | Write address handshake |
| | `s_axi_wdata`, `s_axi_wstrb` | In | `32`, `4` | Write data word and per-byte write strobes (`wstrb[b]` enables `[8b+7:8b]`) |
| | `s_axi_wvalid`, `s_axi_wready` | In / Out | `1`, `1` | Write data handshake |
| | `s_axi_bresp`, `s_axi_bvalid`, `s_axi_bready` | Out / Out / In | `2`, `1`, `1` | Write completion response (`2'b00 = OKAY`) |
| | `s_axi_araddr` | In | `12` | Byte read address (`araddr[8]` selects Extractor vs. Matcher) |
| | `s_axi_arvalid`, `s_axi_arready` | In / Out | `1`, `1` | Read address handshake |
| | `s_axi_rdata`, `s_axi_rresp` | Out | `32`, `2` | Read data word and status (`2'b00 = OKAY`) |
| | `s_axi_rvalid`, `s_axi_rready` | Out / In | `1`, `1` | Read data handshake |
| **DMA0: Extractor** | `s_axis_pix_tdata` | In | `S_DATA_W` (`32`) | Raw grayscale pixels (`4 × Q8.0` pixels/beat, little-endian) from `DMA0 MM2S` |
| | `s_axis_pix_tvalid`, `s_axis_pix_tready` | In / Out | `1`, `1` | Pixel stream handshake (gated outside `ST_STREAM`; drains oversized frames via `flush_extra`) |
| | `s_axis_pix_tlast` | In | `1` | Expected `1` on beat `FRAME_BEATS - 1`; early/missing `TLAST` sets sticky `tlast_err` |
| | `m_axis_rec_tdata` | Out | `64` | Buffer-A `"ORBK"` header (`8` beats) + feature records (`5` beats/feat) to `DMA0 S2MM` |
| | `m_axis_rec_tvalid`, `m_axis_rec_tready`, `m_axis_rec_tlast` | Out / In / Out | `1`, `1`, `1` | Buffer-A stream handshake (`tlast = 1` on final word of frame or `ST_ABORT_LAST`) |
| **DMA1: Matcher** | `s_axis_match_tdata` | In | `64` | Buffer-B job stream (`257 + 5*n_train + 6*n_query` words) from `DMA1 MM2S` (no `tlast` needed) |
| | `s_axis_match_tvalid`, `s_axis_match_tready` | In / Out | `1`, `1` | Matcher input handshake (`tready` high during `S_LIM`, `S_TRAIN`, `S_FETCH`) |
| | `m_axis_match_tdata` | Out | `32` | `{best_dist[31:16], train_idx[15:0]}` per query (`n_query` beats) to `DMA1 S2MM` |
| | `m_axis_match_tvalid`, `m_axis_match_tready`, `m_axis_match_tlast` | Out / In / Out | `1`, `1`, `1` | Matcher output handshake (`tlast = 1` on final query or `S_ABORT_LAST`) |

### Inside `vslam_pl_top.sv`: Registered 1-to-2 AXI4-Lite Crossbar Slice
Rather than instantiating an external Vivado AXI SmartConnect IP just to split two register blocks—or wiring combinational multiplexers that couple timing paths between `u_extractor` and `u_matcher`—`vslam_pl_top.sv` implements two clean **registered 3-state FSMs** decoding address bit `addr[8]`:
- **Write Decoder (`wr_state_t`):**
  1. `WR_ACCEPT`: Asserts `s_axi_awready = !aw_got` and `s_axi_wready = !w_got`. Captures `awaddr_q <= s_axi_awaddr[5:0]` + target select `wr_sel <= s_axi_awaddr[8]` on `aw_fire`, and `wdata_q` + `wstrb_q` on `w_fire` **in any arrival order** (simultaneous, `AW`-first, or `W`-first). Once `(aw_got || aw_fire) && (w_got || w_fire)`, sets `sub_aw_v <= 1`, `sub_w_v <= 1`, and advances to `WR_FWD`.
  2. `WR_FWD`: Drives `ext_awvalid`/`ext_wvalid` (`wr_sel == 0`) or `mat_awvalid`/`mat_wvalid` (`wr_sel == 1`), clearing `sub_aw_v` and `sub_w_v` independently as the selected sub-core acknowledges `awready` and `wready`. Once both are acknowledged (`sel_aw_ack && sel_w_ack`), transitions to `WR_RESP`.
  3. `WR_RESP`: Routes the selected core's `bvalid`/`bresp` back to `s_axi_bvalid`/`s_axi_bresp` and returns to `WR_ACCEPT` on `s_axi_bvalid && s_axi_bready`.
- **Read Decoder (`rd_state_t`):** `RD_ACCEPT` latches `araddr_q <= s_axi_araddr[5:0]` and `rd_sel <= s_axi_araddr[8]`; `RD_FWD` presents `arvalid` to the selected core until `arready`; `RD_RESP` routes `rdata`/`rresp`/`rvalid` until `s_axi_rvalid && s_axi_rready`.

### Complete AXI4-Lite Register Map (`0x000..0x114`)

| Top Byte Addr | Sub-Core | Reg Name | R/W | Bitfields & Exact Hardware Behavior |
|---|---|---|---|---|
| **`0x000`** | `u_extractor` | `CTRL` | R/W | **W:** `[0]` `start` (if `ST_IDLE` & `!wdata[1]`, clears sticky flags, latches config, enters `ST_RESET`); `[1]` `abort` (priority soft-reset from any state -> `ST_ABORT`).<br>**R:** `{27'd0, tlast_err, arb_ovf_any, kp_ovf_any, done_sticky, busy}` |
| **`0x004`** | `u_extractor` | `THR` | R/W | `{24'd0, thr_reg[7:0]}` — `Q8.0` FAST-16 corner threshold (default `20`; latched into `active_thr` on `start`) |
| **`0x008`** | `u_extractor` | `FRAME_ID` | R/W | `frame_id_reg[31:0]` — copied into Buffer-A header word `h1[31:0]` (latched on `start`) |
| **`0x00C`** | `u_extractor` | `TS_LO` | R/W | `ts_lo_reg[31:0]` — lower 32 bits of Buffer-A `timestamp_ns` |
| **`0x010`** | `u_extractor` | `TS_HI` | R/W | `ts_hi_reg[31:0]` — upper 32 bits of Buffer-A `timestamp_ns` |
| **`0x014`** | `u_extractor` | `STATUS` | R | `{status_ndrop[15:0], fifo_level[15:0]}` — dropped records due to URAM full (`[31:16]`) + live `orb_input_fifo` occupancy (`[15:0]`) |
| **`0x018`** | `u_extractor` | `N_PIXELS` | R | `pix_cnt[31:0]` — pixels consumed into `orb_frontend_top` (`IMG_W * IMG_H` upon frame completion) |
| **`0x01C`** | `u_extractor` | `IMG_DIM` | R | `{IMG_H[15:0], IMG_W[15:0]}` — compiled frame dimensions (`{16'd480, 16'd640}`) |
| **`0x020`** | `u_extractor` | `ERR_STAT` | R | `{23'd0, tlast_err, arb_ovf_mask[3:0], kp_ovf_mask[3:0]}` — per-level sticky overflow bitmasks + `s_axis_pix_tlast` framing mismatch flag |
| **`0x100`** | `u_matcher` | `CTRL` | R/W | **W:** `[0]` `start` (ignored if `busy`); `[1]` `abort` (AXI-safe soft-reset -> `S_ABORT_LAST`).<br>**R:** `{29'd0, cfg_clamp, done_sticky, busy}` (`cfg_clamp = 1` if `N_TRAIN` or `N_QUERY` exceeded `8192`) |
| **`0x104`** | `u_matcher` | `N_TRAIN` | R/W | `n_train[13:0]` — Train keypoint count (`0..8192`, clamped on `start`) |
| **`0x108`** | `u_matcher` | `N_QUERY` | R/W | `n_query[13:0]` — Query keypoint count (`0..8192`, clamped on `start`) |
| **`0x10C`** | `u_matcher` | `TH_DIST` | R/W | `th_dist[8:0]` — Max accepted Hamming distance (default `50`) |
| **`0x110`** | `u_matcher` | `FLAGS` | R/W | `[0]` `one_to_one` (default `1`), `[1]` `check_orient` 30-bin top-3 rotation filter (default `1`) |
| **`0x114`** | `u_matcher` | `N_MATCHES` | R | `{16'd0, n_matches[15:0]}` — Total surviving matches emitted on the last run |

### AXI-Safe Framing & Software Abort Engineering (`orb_extractor_ip.sv`)
Two subtle hardware-software failure modes are explicitly hardened in `orb_extractor_ip.sv` (and mirrored in `orb_match_top.sv`):
1. **Malformed DMA Frame Protection (`short_frame` & `flush_extra`):** During `ST_STREAM`, `beat_cnt` tracks accepted `s_axis_pix` beats against `FRAME_BEATS`. If `s_axis_pix_tlast` arrives *early* (`beat_cnt < FRAME_BEATS - 1`), `tlast_err` and `short_frame` assert, draining `orb_input_fifo` and advancing cleanly to `ST_DRAIN` instead of deadlocking forever waiting for missing pixels. Conversely, if `beat_cnt == FRAME_BEATS - 1` arrives *without* `s_axis_pix_tlast`, `tlast_err` and `flush_extra` assert, holding `s_axis_pix_tready = 1` while blocking `orb_input_fifo` writes until the stray closing `TLAST` is sunk.
2. **AXI-Compliant Mid-Packet Abort (`ST_ABORT` + `ST_ABORT_LAST`):** If software writes `CTRL.abort = 1` while `orb_record_writer` is mid-way through `ST_EMIT` (`rw_busy == 1`), asserting `rw_rst` immediately would drop `m_axis_tvalid` asynchronously to `m_axis_tready` (violating AMBA AXI4-Stream) and leave `DMA0 S2MM` wedged mid-packet without `TLAST`. Instead, `orb_extractor_ip` asserts `rw_abort_emit`, instructing `orb_record_writer` to finish the current beat handshake and emit one clean closing beat (`ST_ABORT_LAST`, `m_axis_tlast = 1`) before returning to `ST_COLLECT` / `ST_IDLE`.

---

# Section 2: Step-by-Step RTL Deep Dive — Pyramid, FAST + Gaussian, Orientation, and `rbrief_fast.sv`

## 2.1 Stage 1: Streaming 4-Level Image Pyramid (`hw/pyramid/rtl/`)

### First Principles: Scale Space Without Framebuffers
A FAST corner detector inspects a fixed circle of radius $3\text{ pixels}$. If a camera moves $1.44\times$ closer to a scene, a physical corner that previously spanned $3\text{ pixels}$ now spans $4.3\text{ pixels}$ and may no longer look like a sharp radius-3 corner. Constructing a **scale pyramid**—repeatedly downsampling the image by scale factor $s = 1.2 = \frac{6}{5}$ per level (`L0` = $1.0\times$, `L1` = $1/1.2\times$, `L2` = $1/1.44\times$, `L3` = $1/1.728\times$)—allows identical fixed-radius hardware extractors on each level to achieve scale invariance.

In software, building a pyramid writes each level to DRAM before reading it back. In FPGA hardware, **cascaded streaming downscalers** compute all 4 levels on the fly using only **one 1-row Block RAM per scaler**, zero DDR bandwidth, and 4 clocks of latency per level.

### Module 1: `orb_input_fifo.sv` — FWFT AXI-Stream Slave & Little-Endian Byte Serializer
- **Role:** Bridges `S_DATA_W`-bit (`32`-bit = `4` pixels/beat) bursty AXI DMA beats into an un-backpressured `8`-bit `Q8.0` pixel stream (`pix_valid`, `pix_data[7:0]`).
- **Step-by-Step RTL Mechanics:**
  1. **Pointer Math (`AW = $clog2(DEPTH)`):** Uses `(AW+1)`-bit pointers `wr_ptr` and `rd_ptr` (`used = wr_ptr - rd_ptr`, `full = (used == DEPTH)`, `s_tready = ~full`). Because synchronous Block RAM (`mem[0:DEPTH-1]`) takes 1 clock cycle from write enable (`wr_en`) before a newly written word can be read into output register `q`, emptiness is checked against a **1-cycle delayed write pointer** `wr_ptr_d`: `empty = (rd_ptr == wr_ptr_d)`.
  2. **Zero-LUTRAM First-Word-Fall-Through (FWFT) Prefetch:** Every clock cycle, the synchronous RAM reads at the *next* read address `rd_ptr_n = pop ? (rd_ptr + 1) : rd_ptr` (`q <= mem[rd_ptr_n[AW-1:0]]`). When `!empty` and `bidx` is `0..2`, `pop` is `0` so `q` holds steady on `mem[rd_ptr]`; on the 4th byte (`last_byte = (bidx == 3)`), `pop` asserts for 1 cycle, advancing `rd_ptr_n` to `rd_ptr + 1` so `q` loads the *next* 32-bit beat on the very next clock edge with zero bubble cycles!
  3. **Little-Endian Pixel Unpacking:** Byte counter `bidx` (`0 -> 1 -> 2 -> 3`) slices `pix_data = q[{bidx, 3'b000} +: 8]`, emitting `tdata[7:0]` first, then `[15:8]`, `[23:16]`, `[31:24]`, with `pix_valid = ~empty` at `1 pixel/clock`.

### Module 2: `orb_pyr_scaler.sv` — 5/6 Mod-6 Bilinear Downscaler (4-Clock Latency)
- **Mathematical Derivation of Mod-6 Bilinear Interpolation:**
  Downsampling by $\frac{6}{5} = 1.2\times$ maps every block of $6$ input pixels to $5$ output pixels ($k \in \{0, 1, 2, 3, 4\}$) at fractional source positions:
  $$x_{\text{src}}(k) = \frac{6}{5}k = k + \frac{k}{5} \quad \Longrightarrow \quad x = \lfloor x_{\text{src}} \rfloor = k, \quad \alpha_x = x_{\text{src}} - x = \frac{k}{5}$$
  Notice the remarkable hardware property: for every $6$-pixel period, anchor columns $x \bmod 6 = x_6 \in \{0, 1, 2, 3, 4\}$ produce an output pixel with rational weight $\alpha_x = \frac{x_6}{5}$ (and $1 - \alpha_x = \frac{5 - x_6}{5}$), whereas anchor $x_6 = 5$ is **dropped** (since $k=5 \implies x_{\text{src}} = 6.0$, the anchor `0` of the *next* 6-pixel block)! Scaling weights by $5 \times 5 = 25$ eliminates all fractions:
  $$\text{acc} = (5 - x_6)(5 - y_6) I(x, y) + x_6(5 - y_6) I(x+1, y) + (5 - x_6) y_6 I(x, y+1) + x_6 y_6 I(x+1, y+1)$$
  where $(5-x_6) + x_6 = 5 \implies \sum w_{ij} = 25$, so $0 \le \text{acc} \le 25 \times 255 = 6,375$ (`13-bit` unsigned `Q13.0`), and the output dimension is $\text{osz}(N) = (N - 1) - \lfloor (N - 1) / 6 \rfloor$ (`640×480 -> 533×400 -> 444×333 -> 370×277`).

- **Cycle-by-Cycle 4-Stage Pipeline Walkthrough:**
  - **Stage 0 (Counters & 1-Row BRAM Line Buffer):** `(cx, cy)` track the arriving pixel's coordinates alongside tiny 3-bit modulo-6 counters `cx6`, `cy6` (`0..5`, wrapping `5 -> 0` with no hardware divider). On `in_valid`, Block RAM `lb[0:IMG_W-1]` performs a read-first update: `s1_top <= lb[cx]` fetches $I(\text{cx}, \text{cy}-1)$ from the previous row while `lb[cx] <= in_pixel` stores $I(\text{cx}, \text{cy})$ for the next row.
  - **Stage 1 (`s1_*` & `wp_*` — Forming the $2 \times 2$ Window):** Registers `s1_pix <= in_pixel` ($I(\text{cx}, \text{cy})$) and `s1_cx6, s1_cy6` aligned with `s1_top`, while `wp_pix <= s1_pix` and `wp_top <= s1_top` hold the *previous* valid column $\text{cx}-1$. Thus when pixel $(\text{cx}, \text{cy}) = (x+1, y+1)$ is in Stage 1, `{wp_top, s1_top, wp_pix, s1_pix}` holds the complete $2 \times 2$ neighborhood $\{I(x,y), I(x+1,y), I(x,y+1), I(x+1,y+1)\}$!
  - **Stage 2 (`v2`, `p00..p11` — Weight Generation & Products, Clock +2):**
    - **Zero-Subtractor Border & Mod-6 Filter:** Because $\text{cx} = x + 1$, anchor $x_6 = 5$ corresponds to $\text{cx6} = (5 + 1) \bmod 6 = 0$—which is *also* true at the left image border $\text{cx} = 0$ (where no left neighbor exists)! Thus `v2_in = s1_v && (s1_cx6 != 0) && (s1_cy6 != 0)` simultaneously rejects both top/left image borders *and* every 6th column/row!
    - For `s1_cx6` $\in \{1..5\}$, $x_6 = \text{s1\_cx6} - 1 \in \{0..4\}$ and $5 - x_6 = 6 - \text{s1\_cx6} \in \{1..5\}$. Four 6-bit weights `w00..w11` multiply the four 8-bit pixels into 13-bit registers `p00, p01, p10, p11`.
  - **Stage 3 (`v3`, `acc3` — Summation, Clock +3):** Sums `acc3 <= p00 + p01 + p10 + p11` (`0..6375`).
  - **Stage 4 (`out_valid`, `out_pixel` — Exact Multiply-Shift $\div 25$, Clock +4):**
    Adds optional rounding offset `RND = ROUND ? 13'd12 : 13'd0` (`nrm = acc3 + RND <= 6387`) and divides by `25` without a divider using reciprocal multiplication:
    $$\left\lfloor \frac{\text{nrm}}{25} \right\rfloor = \left\lfloor \frac{\text{nrm} \times 5243}{2^{17}} \right\rfloor = \text{prod}[24:17]$$
    *(Proof of exactness: $\frac{5243}{131072} = \frac{1 + 3/131072}{25}$; for all integers $0 \le n \le 6387$, the numerator excess $3n / 131072 \le 19161 / 131072 < \frac{1}{25} \cdot \frac{131072}{131072}$ never crosses a multiple-of-25 boundary, so integer division is 100% bit-exact!)* Output counters `(ox, oy)` generate `out_eol` and `out_eof`.

### Modules 3 & 4: `orb_image_pyramid.sv` & `orb_pyramid_top.sv`
- `orb_image_pyramid.sv` passes `L0` directly (`0` clk latency, $1.0\text{ px/clk}$) and chains three `orb_pyr_scaler` instances (`u_scaler1` -> `u_scaler2` -> `u_scaler3`), producing concurrent pixel streams `L1` (`4` clk, $\approx 0.694\text{ px/clk}$), `L2` (`8` clk, $\approx 0.482\text{ px/clk}$), and `L3` (`12` clk, $\approx 0.335\text{ px/clk}$), using just `3` DSPs across the entire pyramid on Kria K26.
- `orb_pyramid_top.sv` wraps `orb_input_fifo` + `orb_image_pyramid` for standalone AXI-Stream pyramid verification (`tb_orb_pyramid_top.sv`), while in full PL integration `orb_extractor_ip.sv` wires `orb_input_fifo` directly into `orb_frontend_top.sv`.

---

## 2.2 Stage 2: FAST-16 Corner Detection, 3×3 NMS & Parallel 7×7 Gaussian (`hw/fast/rtl/`, `hw/gaussian/rtl/`)

### First Principles: Why Corners, Why NMS, and Why Parallel Blur?
- **Aperture Problem & Corners:** Along a straight 1D edge, sliding a patch parallel to the edge produces zero intensity change, making 2D localization ambiguous. A **corner** exhibits strong intensity variation in *two* independent directions—equivalently, along a small circle surrounding pixel $p$, a contiguous wedge of pixels is strictly brighter (or strictly darker) than $p$ by threshold $T$.
- **Cluster Suppression (NMS):** Because neighboring pixels $(x, y)$ and $(x+1, y)$ around a physical corner both satisfy the FAST wedge test, raw FAST fires in dense $2 \times 2$ to $4 \times 4$ blobs. **3×3 Non-Maximum Suppression (NMS)** assigns each corner a contrast score $V$ and retains only strict local maxima.
- **Why Gaussian Smoothing Runs in Parallel (Not Ahead of FAST):** Blurring *before* FAST rounds off sharp corners and reduces repeatability, whereas computing orientation (`IC_Angle`) and point-pair comparisons (`rBRIEF`) on *unsmoothed* pixels makes descriptors brittle to single-pixel shot noise. Therefore `orb_frontend_level.sv` feeds **one shared 7×7 raw pixel window (`orb_window7`)** into two parallel branches: `orb_fast_core -> orb_nms3x3` (unblurred corners) and `orb_gauss7` (smoothed pixels for orientation + rBRIEF).

### Module 1: `orb_window7.sv` — Shared 7×7 Sliding Window Generator (2-Clock Latency)
- **Line-Buffer Architecture:** Maintains one `48-bit × IMG_W` Block RAM `lb[0:IMG_W-1]` packing the 6 previous rows `{y-6, y-5, y-4, y-3, y-2, y-1}` (`6 × 8 = 48` bits) for each column `cx`.
- **Collision-Free Read-Then-Write:**
  - **Clock +1 (`in_valid`):** Reads `s1_old <= lb[cx]` and latches `s1_pix <= in_pixel`, `s1_cx <= cx`, `s1_cy <= cy`.
  - **Clock +2 (`s1_v`):** Writes updated 6-pixel column `{s1_old[39:0], s1_pix}` (dropping `y-6`, appending `y`) back to `lb[s1_cx]` while simultaneously shifting the full 7-row column `{s1_old, s1_pix}` (`56` bits) into the top of `cols[391:0]` (`cols <= {{s1_old, s1_pix}, cols[391:56]}`). Because consecutive valid pixels advance `cx`, `s1_cx != cx` on back-to-back cycles, so simultaneous BRAM read at `cx` and write at `s1_cx` never collide!
- **Row-Major Output Mapping & Valid Region:** A zero-gate `generate` loop transposes `cols` into row-major `win_data[(r*7 + c)*8 +: 8] = cols[c*56 + (6-r)*8 +: 8]` (`r=0` top row `y-6`, `c=0` left col `x-6`, center `(3,3)` at index `24`). `win_valid` asserts whenever `s1_cx >= 6 && s1_cy >= 6`, emitting `(IMG_W - 6) × (IMG_H - 6)` windows centered at `(win_x, win_y) = (s1_cx - 3, s1_cy - 3) ∈ [3..IMG_W-4] × [3..IMG_H-4]`.

### Module 2: `orb_fast_core.sv` — FAST-9-16 Detector + SAD Score (3-Clock Latency)
- **Bresenham Radius-3 Ring Extraction:** Extracts center pixel `p = win[24*8 +: 8]` and the 16 clockwise Bresenham perimeter pixels `ring[0..15]` at flattened 7×7 indices `3, 4, 12, 20, 27, 34, 40, 46, 45, 44, 36, 28, 21, 14, 8, 2`.
- **Overflow-Safe 9-Bit Thresholding:** Zero-extends operands to 9 bits before adding `thr`:
  $$\text{bri}[i] = (\{0, \text{ring}[i]\} > \{0, p\} + \{0, \text{thr}\}), \qquad \text{dar}[i] = (\{0, p\} > \{0, \text{ring}[i]\} + \{0, \text{thr}\})$$
  preventing 8-bit unsigned wrap-around when $p + \text{thr} > 255$!
- **Circular Contiguity via 25-Bit Bitmask Duplication:** A 9-pixel arc can wrap across index `15 -> 0` (e.g., `ring[12..15]` followed by `ring[0..4]`). Duplicating the lower 9 bits onto the MSBs—`bw = {bri[8:0], bri[15:0]}` and `dw = {dar[8:0], dar[15:0]}`—turns all 16 wrap-around arcs into 16 parallel contiguous 9-bit reduction-AND slices: `corner = |_{j=0}^{15} ((&bw[j +: 9]) || (&dw[j +: 9]))`.
- **3-Stage SAD Score Pipeline:**
  - **Stage 1 (`v1`, `c1`, `ad_r`):** Registers `c1 <= corner` and all 16 unsigned 8-bit absolute differences `ad[i] = |ring[i] - p|`.
  - **Stage 2 (`v2`, `c2`, `ps_r`):** Sums four groups of 4 differences into 10-bit partial sums (`max = 4 × 255 = 1,020`).
  - **Stage 3 (`out_valid`, `out_score`):** Sums the four partial sums into `Q12.0` `out_score[11:0]` (`0 .. 16 × 255 = 4,080`) if `c2 == 1`, else `12'd0`.

### Module 3: `orb_nms3x3.sv` — Asymmetric Tie-Breaking 3×3 NMS (3-Clock Latency)
- **3×3 Score Windowing:** Consumes the `(IMG_W-6) × (IMG_H-6)` (`MAP_W × MAP_H`) score stream using a `24-bit × MAP_W` BRAM `lb` (storing 2 prior rows `{y-2, y-1}` of 12-bit scores) and a `3 × 36-bit` column shift register `cols[107:0]`, asserting `w_valid` when `s1_cx >= 2 && s1_cy >= 2` (`2` clocks to form the 3×3 window).
- **First-Principles Asymmetric Tie-Breaking:**
  ```systemverilog
  wire is_kp = (n_c != 12'd0) &&
               (n_c >  n_ul) && (n_c >  n_u)  && (n_c >  n_ur) && (n_c >  n_l) &&
               (n_c >= n_r)  && (n_c >= n_dl) && (n_c >= n_d)  && (n_c >= n_dr);
  ```
  *Why mix `>` and `>=`?* Suppose two adjacent pixels share an identical local-maximum score `S > 0`. If all 8 neighbors used strict `>`, **both pixels would kill each other** (losing a real corner). If all 8 used `>=`, **both pixels would survive** (emitting duplicate keypoints). Using strict `>` for the **4 earlier raster neighbors** (`upper-left`, `up`, `upper-right`, `left`) and `>=` for the **4 later raster neighbors** (`right`, `down-left`, `down`, `down-right`) guarantees **uniqueness**: the *first* pixel in raster order wins the tie (`n_c >= n_r`), and when the second pixel reaches center one clock later, `n_c > n_l` fails! This also guarantees `out_valid` (`Clock +3`) can never fire on two consecutive pixels (`II >= 2` horizontally), a property exploited downstream by the shared rBRIEF arbiter.
- **Output Format:** Restores full-level coordinates via `X_OFF = 3, Y_OFF = 3` (`w_x = s1_cx + 2 ∈ [4 .. IMG_W-5]`) and emits `out_kp[35:0] = {score[11:0], y[11:0], x[11:0]}`.

### Module 4: `orb_gauss7.sv` — Multiplier-Free Separable 7×7 Binomial Filter (2-Clock Latency)
- **Mathematical Structure:** Implements the separable 2D Pascal-row binomial kernel $K = \frac{1}{4096} \mathbf{k}^T \mathbf{k}$ with $\mathbf{k} = [1, 6, 15, 20, 15, 6, 1]$ ($\sum k_i = 64$, $64^2 = 4096 = 2^{12}$, variance $\sigma^2 = \frac{6}{4} = 1.5 \implies \sigma \approx 1.225$).
- **Zero-DSP Symmetry Folding & Shift-Add Decomposition:**
  First folds symmetric pairs $s_0 = a_0 + a_6$, $s_1 = a_1 + a_5$, $s_2 = a_2 + a_4$, then replaces multiplications by $6, 15, 20$ with pure bit-shifts (`6s1 = (s1<<2) + (s1<<1)`, `15s2 = (s2<<4) - s2`, `20a3 = (a3<<4) + (a3<<2)`):
  - **Stage 1 (`v1`, `h_r`):** Evaluates `hfilt` across all 7 rows in parallel (`7 × 14-bit` registers; max $64 \times 255 = 16,320 < 2^{14}$).
  - **Stage 2 (`out_valid`, `out_pixel`):** Evaluates `vfilt` vertically across `h_0..h_6` (`20-bit` wire `vsum`; max $4096 \times 255 = 1,044,480 < 2^{20}$) and floor-divides by $4096$ via wire slice `out_pixel <= vsum[19:12]` (`Q8.0`).

---

## 2.3 Stage 3: Streaming Intensity-Centroid Orientation (`hw/orientation/rtl/`)

### First Principles: Intensity Centroid & Separable Recursive Moments
To make BRIEF rotation-invariant, ORB defines a patch's canonical orientation via **Rosin's Intensity Centroid (`IC_Angle`)**: in a $37 \times 37$ patch ($x, y \in [-18, +18]$) centered on a keypoint, raw moments are:
$$m_{00} = \sum_{x=-18}^{+18}\sum_{y=-18}^{+18} I(x, y), \qquad m_{10} = \sum_{x=-18}^{+18}\sum_{y=-18}^{+18} x \, I(x, y), \qquad m_{01} = \sum_{x=-18}^{+18}\sum_{y=-18}^{+18} y \, I(x, y)$$
The vector from the geometric center $(0,0)$ to the brightness centroid $(m_{10}/m_{00}, m_{01}/m_{00})$ has angle $\theta = \operatorname{atan2}(m_{01}, m_{10})$. Because $m_{00} > 0$ cancels out in $\frac{m_{01}/m_{00}}{m_{10}/m_{00}}$, division by $m_{00}$ is never needed!

Computing $1,369$ pixel products from scratch every clock would require thousands of adders. Following VSLAM2022 Section 4.5, using a **square $37 \times 37$ window** makes the 2D sums **separable and horizontally recursive**, reducing hardware cost from $O(W^2)$ to one vertical 37-element column reduction (`orient_colsum`) plus an $O(1)$ sliding recurrence (`orient_moments`).

### Step-by-Step Module Walkthrough (`orient_top.sv` = 16 Clocks Total)

#### 1. `orient_linebuf.sv` (2 Clocks) — 37-Row Column Generator
- Stores 36 prior Gaussian rows per column in a single wide `288-bit × G_W` (`36 × 8b`) Block RAM `mem`.
- **Stage 1:** Latches incoming `pix_q <= pix_data`, `col_q <= pix_col`, `tag_q <= {win_valid, cy, cx}` (where `win_valid = (cur_row >= 36) && (cur_col >= 36)`, `cx = cur_col - 18`, `cy = cur_row - 18`) and reads `rd <= mem[pix_col]`.
- **Stage 2:** Emits the complete 37-pixel vertical column `col_data <= {pix_q, rd}` (`element 0` = oldest row $y = -18$ top; `element 36` = newest row $y = +18$ bottom) and writes `{pix_q, rd[287:8]}` back to `mem[col_q]`. *(On `origin/Raegrand`, `orient_core` also exports `lb_col_valid_o` and `lb_col_data_o` directly so `orb_extractor_level` can tap the 37×1 column without instantiating a second 37-row BRAM!)*

#### 2. `pipelined_adder_tree.sv` ($L = \lceil \log_2 N \rceil$ Clocks) & `orient_colsum.sv` (7 Clocks)
For each 37-pixel vertical column $C$, `orient_colsum` computes two column statistics in parallel:
- **Unsigned Column Sum $S(C) = \sum_{y=-18}^{+18} I(C, y)$:** Feeds all 37 `8-bit` pixels into `pipelined_adder_tree #(.N(37), .W(8), .SIGNED(0))`, which pads to $P = 64 = 2^6$ and sums across $L = 6$ registered binary tree levels into `SW = 14-bit` unsigned `s_tree` (`max = 37 × 255 = 9,435`), followed by **1 alignment register** (`s_dly[0]`) = **7 clocks**.
- **Signed Column Vertical Moment $m_{01}(C) = \sum_{y=-18}^{+18} y \, I(C, y)$:** Exploits odd symmetry ($y = 0$ weight is zero; $+y$ and $-y$ share magnitude $y$):
  1. *Clock 1 (`d[y-1]`):* Pairs symmetric rows $d_y = I(+y) - I(-y)$ (`9-bit` signed, $y \in \{1..18\}$), cutting multipliers in half!
  2. *Clock 2 (`t[y-1]`):* Multiplies by small constants $t_y = y \cdot d_y$ (`TW = 14-bit` signed, synthesized as LUT shift-adds).
  3. *Clocks 3..7 (`u_m`):* Sums the 18 signed terms via `pipelined_adder_tree #(.N(18), .W(14), .SIGNED(1))` ($L = \lceil \log_2 18 \rceil = 5$ stages) into `MCW = 19-bit` signed `m01c_out` ($\max = \pm \frac{18 \times 19}{2} \times 255 = \pm 43,605$) = **7 clocks**.

#### 3. `orient_moments.sv` (2 Clocks) — Sliding 37-Column Delay Line & Recursive Moments
- **First-Principles Derivation of the $m_{10}$ Recurrence (and Why $x$ Is Mirrored):**
  `orient_moments` delays `(s_in, m01c_in)` through a 37-entry shift register (`dl_s[0..36]`, `dl_m[0..36]`) advancing on `valid_in`, so `s_old = dl_s[36]` is $S(C_{\text{out}})$, the column that entered **37 valid columns ago** and is now sliding out of the window.
  Assign hardware window $x$-coordinates so the **newest arriving column $C_{\text{in}}$ enters at $x_{\text{hw}} = -18$**, existing columns shift $x_{\text{hw}} \to x_{\text{hw}} + 1$, and the oldest column $C_{\text{out}}$ (which sat at $x_{\text{hw}} = +18$ on the prior step) exits. *(Because image column indices grow rightward, $C_{\text{in}}$ is on the right edge of the image patch while $x_{\text{hw}} = -18$, meaning **hardware $x$ is mirrored relative to image $x$: $m_{10,\text{hw}} = -m_{10,\text{img}}$**!)*
  Updating $m_{00}$ and $m_{01}$ is immediate:
  $$m_{00}' = m_{00} + S(C_{\text{in}}) - S(C_{\text{out}}), \qquad m_{01}' = m_{01} + m_{01}(C_{\text{in}}) - m_{01}(C_{\text{out}})$$
  For $m_{10}'$, every surviving column $k \in [-18, +17]$ increments its weight from $k$ to $k + 1$, while $C_{\text{in}}$ enters with weight $-18$:
  $$m_{10}' = \sum_{k=-18}^{+17} (k + 1) S(C_k) - 18 S(C_{\text{in}}) = \underbrace{\left(m_{10} - 18 S(C_{\text{out}})\right)}_{\sum_{k=-18}^{+17} k S(C_k)} + \underbrace{\left(m_{00} - S(C_{\text{out}})\right)}_{\sum_{k=-18}^{+17} S(C_k)} - 18 S(C_{\text{in}}) = m_{10} + m_{00} - \bigl(18 S(C_{\text{in}}) + 19 S(C_{\text{out}})\bigr)$$
- **2-Stage Feedback-Shortening Pipeline:**
  - **Stage `U0`:** Shifts `dl_s`/`dl_m` and precomputes `d00 <= Sin - Sout`, `d01 <= m01in - m01out`, and multiplier-free `corr10 <= (t <<< 4) + (t <<< 1) + s_old_x` (since $t = S_{\text{in}} + S_{\text{out}} \implies 16t + 2t + S_{\text{out}} = 18 S_{\text{in}} + 19 S_{\text{out}}$!).
  - **Stage `U1`:** Updates accumulators `r00 <= r00 + d00` (`M0W = 19b`), `r01 <= r01 + d01` (`MW = 22b` signed), and `r10 <= r10 + r00 - corr10` (`MW = 22b` signed, naturally using the *pre-update* `r00` = $m_{00}$!).

#### 4. `orient_quantizer.sv` + `orient_tan_table.svh` (4 Clocks) — Division-Free 64-Sector Quantizer
Instead of an iterative CORDIC $\operatorname{atan2}$, `orient_quantizer` discretizes the circle into `N_SECT = 64` sectors ($5.625^\circ$ each; `NQ = 16` sectors per quadrant) in 4 pipelined stages:
- **Stage `Q0` (Sign Folding & Quadrant Decode):** Takes magnitudes `a10_w = |m10|`, `a01_w = |m01|`, shifts `rhs0 <= |m01| << 8` (`FRAC_BITS = 8`), and encodes quadrant `q0 <= {m01[21], m01[21] ^ m10[21]}`:
  - `q = 0`: $m_{10} \ge 0, m_{01} \ge 0 \implies$ image angle $180^\circ - \alpha \in (90^\circ, 180^\circ)$ (remember $m_{10,\text{hw}} = -m_{10,\text{img}}$!)
  - `q = 1`: $m_{10} < 0, m_{01} \ge 0 \implies$ image angle $\alpha \in (0^\circ, 90^\circ)$
  - `q = 2`: $m_{10} < 0, m_{01} < 0 \implies$ image angle $360^\circ - \alpha \in (270^\circ, 360^\circ)$
  - `q = 3`: $m_{10} \ge 0, m_{01} < 0 \implies$ image angle $180^\circ + \alpha \in (180^\circ, 270^\circ)$
- **Stage `Q1` (16 Parallel Constant Products):** Multiplies `a10_0` by all 16 `Q5.8` tangent constants `TAN_TABLE[k]` (`13, 38, 64, 92, ..., 5211`, representing $\operatorname{round}(256 \cdot \tan((k + 0.5) \cdot 5.625^\circ))$ per VSLAM2022 Table 2; `13` DSPs per level on K26).
- **Stage `Q2` (16 Parallel Comparators):** Registers `hit[k] <= (prod[k] > rhs1)` ($\iff |m_{01}| / |m_{10}| < \tan\theta_k$).
- **Stage `Q3` (Priority Encoder):** Picks the lowest index `k ∈ [0..15]` where `hit[k] == 1` (defaulting to sector `15` when the vector is near-vertical and no comparator hits). Total `orient_core` latency = $2 + 7 + 2 + 4 = \mathbf{15\text{ clocks}}$.

#### 5. `kp_fifo.sv`, `kp_match.sv`, and `orient_top.sv` (+1 Clock = 16 Clocks Total)
`orient_core` computes angles for *every* valid $37 \times 37$ window, whereas downstream rBRIEF only wants angles at *NMS keypoints*:
1. **18-Pixel Border Filter (`kp_ok`):** Drops keypoints with $x_g < 18$, $x_g > G_W - 19$, $y_g < 18$, or $y_g > G_H - 19$ whose $37 \times 37$ Gaussian patch would extend outside the blurred image.
2. **BRAM FWFT Keypoint Queue (`kp_fifo.sv`):** Why can FAST push into `kp_fifo` *before* `orient_core` finishes that coordinate? Because FAST/NMS triggers when row $y_g + 3$ arrives, whereas the $37 \times 37$ orientation window centered at $(x_g, y_g)$ doesn't even *finish* arriving until row $y_g + 18$ (**15 image rows later**)! On `origin/Raegrand` (`KP_FIFO_AW = 10` -> 1,024 entries), `kp_fifo` infers a synchronous `RAMB18E2` (`ram_style = "block"`) plus a 1-word write-to-head bypass register (`byp_v` when pushing into an empty or last-popping `eq_one` queue) for zero-LUTRAM FWFT, carrying `{score[11:0], y_g, x_g}` together (`AUX_W = 12`).
3. **Raster Coordinate Matcher (`kp_match.sv`, +1 Clock):** Compares `orient_core`'s `(res_x, res_y)` against `kp_fifo` head `(head_x, head_y)`:
   - **`match` (`head == res`):** Registers `out_valid <= 1` with `(out_x, out_y, out_quad, out_sector, out_aux)` and pops the FIFO.
   - **`stale` (`head` earlier in raster order than `res`):** Pops and discards the stale entry silently so a missed/duplicate keypoint can never block the FIFO head.

---

## 2.4 Stage 4: Zero-Multiplier Parallel Descriptor (`rbrief_fast.sv`) & Multi-Level Integration

### First Principles: Steered BRIEF (`rBRIEF`)
Given a smoothed $37 \times 37$ patch centered at $(0, 0)$ ($x, y \in [-18, +18]$) and keypoint orientation $\theta$, **steered BRIEF** evaluates 256 learned coordinate pairs $\bigl((x_{1,i}, y_{1,i}), (x_{2,i}, y_{2,i})\bigr) \in [-13, +13]^2$ (`OPENCV_BIT_PATTERN_31` from OpenCV's `orb.cpp`):
1. Rotate both test offsets by $\theta$ using signed **Q1.7** $(\cos\theta, \sin\theta) \in [-128, +128]$ (`trig_decoder.sv`) with round-half-up (`+64`) and arithmetic right shift (`>>> 7`):
   $$x_r = (x \cdot c - y \cdot s + 64) \gg 7, \qquad y_r = (x \cdot s + y \cdot c + 64) \gg 7$$
   *(Range safety: $\max_{x,y \in [-13,13]} \sqrt{x^2 + y^2} = \sqrt{338} \approx 18.38$; across all 64 quantized `(c, s)` pairs in `trig_decoder`, `check_range()` proves $|x_r|, |y_r| \le 18$ strictly, so $(x_r + 18, y_r + 18) \in [0, 36]^2$ **never overflows the $37 \times 37$ window**!)*
2. Quantize smoothed pixel intensities from 8-bit `Q8.0` to **6-bit `Q6.0`** (`g_pixel[7:2]`), cutting the flattened $37 \times 37$ patch bus from $10,952$ bits to **`8,214` bits** (`1369 × 6`).
3. Set descriptor bit $i$ (`i = 0..255`) via intensity comparison:
   $$\text{descriptor}[i] = \bigl(I_6(y_{r,a} + 18, x_{r,a} + 18) < I_6(y_{r,b} + 18, x_{r,b} + 18)\bigr) \quad (\text{when } \texttt{BRIEF\_CMP\_LT} = 1)$$

### Why Naive RTL Implementations Fail—and How `rbrief_fast.sv` Solves It
Look at the three architectural generations in this codebase:
1. **Gen 1 — Sequential `rbrief.sv` (`main` @ `af532b9`):** Reads 1 pair/clock from `pattern_rom` over `257` clocks/keypoint (`busy = 1`). Requires four deep 8,214-bit `u_win_fifo` patch buffers and risks dropping keypoints whenever corners cluster denser than 1 per 257 pixels.
2. **Gen 2 — Dynamic-Multiplier Parallel `rbrief.sv` (`origin/Raegrand`):** Computes all 512 rotated bit offsets in parallel in 1 clock (`rot_bit_off()`). Because `cos_val` and `sin_val` look like runtime variables to synthesis, each instance infers **1,024 signed multipliers** plus **512 variable `1,369:1` 6-bit multiplexers** over `window_flat[8213:0]`—choking Vivado synthesis (`> 5.9 GB` RAM) when replicated across 4 pyramid levels.
3. **Gen 3 — `rbrief_fast.sv` + `rbrief_lut.svh` (`origin/Raegrand`):** Achieves **1 descriptor per clock (`II = 1`, 2-clock latency) with ZERO multipliers and ZERO `1,369:1` muxes** via two mathematical observations:
   - **Observation A (Endpoint Deduplication: $512 \to 375$):** Across the $256 \times 2 = 512$ endpoints in OpenCV's `bit_pattern_31_`, many pairs share endpoints—there are only **`RBRIEF_N_UPTS = 375` unique `(x_u, y_u)` points**! Each pair $i \in [0..255]$ only needs two 9-bit indices `(u_a, u_b) ∈ [0..374]` packed in constant parameters `RBRIEF_PAIR_A[2303:0]` and `RBRIEF_PAIR_B[2303:0]`.
   - **Observation B (Finite 64-Angle Pre-Rotation):** Because `angle_idx = {quadrant[1:0], sector[3:0]}` only takes **64 discrete values (`0..63`)**, every rotated pixel index $\text{pos}(u, \text{ang}) = (y_r + 18) \cdot 37 + (x_r + 18) \in [0..1368]$ is a **compile-time constant**!

### Step-by-Step Line-by-Line Walkthrough of `rbrief_fast.sv`
```systemverilog
`define RBRIEF_LUT_PARAMS
`include "rbrief_lut.svh"   // Pass 1: localparams RBRIEF_N_UPTS=375, RBRIEF_PAIR_A, RBRIEF_PAIR_B
`undef RBRIEF_LUT_PARAMS

    logic                   v1;
    wire  [64*6-1:0]        cand   [0:RBRIEF_N_UPTS-1]; // 375 x 384-bit pure wire bundles
    logic [5:0]             pix_s1 [0:RBRIEF_N_UPTS-1]; // Stage-1 sampled 6-bit intensities
    assign busy = v1;

`include "rbrief_lut.svh"   // Pass 2: 375 constant wire concatenations: assign cand[u] = {...};
```
1. **Pass 1 & Pass 2 Preprocessor Trick (`rbrief_lut.svh`):** Generated by `dump_rbrief_lut_svh()` in `hw/rbrief/model/rbrief_python.py`. Pass 1 (`RBRIEF_LUT_PARAMS` defined) declares `RBRIEF_N_UPTS = 375` so `cand` and `pix_s1` arrays can be sized. Pass 2 (`RBRIEF_LUT_PARAMS` undefined) emits `375` continuous wire assignments:
   ```systemverilog
   assign cand[u] = {window_flat[pos_63*6 +: 6], ..., window_flat[pos_0*6 +: 6]};
   ```
   **Hardware cost of `cand[0..374]`:** **0 LUTs, 0 FFs, 0 DSPs**—it is purely static metal routing tapping constant bit slices of `window_flat`!
2. **Pipeline Stage 1 — 375 Parallel `64:1` Muxes (`Clock +1`, when `start == 1`):**
   ```systemverilog
   v1 <= start;
   if (start) begin
       for (int u = 0; u < RBRIEF_N_UPTS; u++) begin
           pix_s1[u] <= cand[u][({3'd0, angle_idx} * 9'd6) +: 6];
       end
   end
   ```
   Instead of `512` huge `1,369:1` muxes driven by multiplier outputs, all `375` unique points select from just **64 pre-rotated candidates** using the same 6-bit `angle_idx = {quadrant, sector}` (`4` 6-input LUTs + dedicated `MUXF7`/`MUXF8` carry-muxes per bit in UltraScale+, registering into `375 × 6 = 2,250` FFs `pix_s1`).
3. **Pipeline Stage 2 — 256 Parallel 6-Bit Comparators (`Clock +2`, when `v1 == 1`):**
   ```systemverilog
   done <= v1;
   if (v1) begin
       for (int i = 0; i < 256; i++) begin : g_cmp
           if (vslam_cfg_pkg::BRIEF_CMP_LT != 0)
               descriptor[i] <= (pix_s1[RBRIEF_PAIR_A[i*9 +: 9]] < pix_s1[RBRIEF_PAIR_B[i*9 +: 9]]);
           else
               descriptor[i] <= (pix_s1[RBRIEF_PAIR_A[i*9 +: 9]] > pix_s1[RBRIEF_PAIR_B[i*9 +: 9]]);
       end
   end
   ```
   Constant slices `RBRIEF_PAIR_A[i*9 +: 9]` and `RBRIEF_PAIR_B[i*9 +: 9]` wire each comparator directly to its two `pix_s1` registers, latching all 256 bits of `descriptor[255:0]` alongside `done <= 1` on **Clock +2** (`II = 1`, `28,354` LUTs, `2,508` FFs, **`0` DSPs** on Kria K26).

### Cycle-Exact Glue & 4-Level Sharing (`orb_extractor_level.sv` & `orb_frontend_top.sv`)
To feed `rbrief_fast` without large patch FIFOs, `orb_extractor_level` and `orb_frontend_top` (`origin/Raegrand`) align three parallel paths to the **exact clock cycle**:

1. **Level ↔ Gaussian Coordinate & `SOF` Bridge (`orb_extractor_level.sv`):**
   - `orb_gauss7` strips the 3-pixel outer ring of the 7×7 window, outputting a `(IMG_W - 6) × (IMG_H - 6)` (`G_W × G_H`) raster without a start-of-frame pulse. `orb_extractor_level` counts `(g_col, g_row)` to synthesize `g_sof = g_valid && (g_col == 0) && (g_row == 0)`.
   - `orb_nms3x3` emits keypoints in full-level coordinates `(kp_raw_x, kp_raw_y) ∈ [4 .. IMG_W-5]`. Subtracting `(-3, -3)` maps them into Gaussian coordinates `(kp_gx, kp_gy)` entering `orient_top`, and adding `(+3, +3)` restores full-level coordinates `(ori_x, ori_y)` on exit!
2. **Exact 16-Clock Patch Alignment (`2 + 13 + 1 = 16 Clocks`):**
   - When the bottom-right pixel of a $37 \times 37$ Gaussian patch arrives, `orient_top` takes **16 clocks** (`orient_linebuf` `2` + `orient_colsum` `7` + `orient_moments` `2` + `orient_quantizer` `4` + `kp_match` `1`) to assert `ori_out_valid`.
   - In parallel, `orb_extractor_level` taps `u_orient`'s `orient_linebuf` output (`2` clocks), quantizes each of the 37 pixels to 6 bits (`lb6_col[r*6 +: 6] = ori_lb_data[r*8 + 2 +: 6]`), delays the 222-bit column through a **13-stage unreset shift array `dly_col[0:12]`** (`13` clocks, inferring compact Xilinx `SRL16E` primitives because reset is separated onto 13-bit `dly_v`), and shifts into the **37-column patch register `win37_cols[0:36]`** (`1` clock) with a zero-FF combinational column-to-row transpose `win_rowmajor_bus[8213:0]`.
   - $2 + 13 + 1 = \mathbf{16\text{ clocks}}$: on the exact cycle `ori_out_valid` fires, `win_rowmajor_bus` holds that exact keypoint's centered $37 \times 37 \times 6\text{-bit}$ smoothed patch! *(Note: on `main` @ `af532b9`, matched patches were queued into `u_win_fifo` for sequential `257-clk` `rbrief.sv`; on `origin/Raegrand`, `II = 1` `rbrief_fast.sv` eliminates `u_win_fifo` completely!)*
3. **Aged Round-Robin Arbiter & Single Shared `rbrief_fast` (`orb_frontend_top.sv`):**
   - What is the peak combined keypoint rate across all 4 pyramid levels? Because 3×3 NMS forbids adjacent horizontal or vertical corners, a level can emit keypoints on at most $1/2$ of columns on every 2nd row ($\le 0.25\text{ kp/px}$). Summed across all 4 pyramid levels ($1 + \frac{25}{36} + \frac{625}{1296} + \frac{15625}{46656} \approx 2.51\text{ px/clk}$), average peak corner rate is well below **`1.0 kp/clk`**—the throughput of a **single** `rbrief_fast`!
   - Therefore `orb_frontend_top.sv` sets `EXTERNAL_RBRIEF = 1` on all four `orb_extractor_level` instances, captures simultaneous multi-level hits in four **1-deep clock-enabled holding registers** (`hold_win[0..3]`, `hold_meta[0..3]`), arbitrates via an **aged round-robin arbiter** (`aged[3:0]` prioritizes any level that waited 1 cycle so lower pyramid levels can never starve), isolates the `4:1` 8,214-bit mux with pipeline register `rb_win_s0`, and feeds **one shared `u_rbrief_shared` (`rbrief_fast`)**—slashing total Kria K26 LUT utilization from `87.24%` (`102,180` LUTs) down to **`52.94%` (`62,005` LUTs)** while meeting `200 MHz` timing with **`+1.138 ns` positive slack**.

### End-to-End Frontend Module Latency & Precision Summary

| Stage / RTL Module | Clock Latency | Peak Throughput | Input -> Output Precision / Width | Primary Memory / Compute Primitive |
|---|---|---|---|---|
| [`orb_input_fifo.sv`](hw/pyramid/rtl/orb_input_fifo.sv) | `1` clk (BRAM) | `1` px/clk | `32b` AXIS LE -> `Q8.0` (`8b` unsigned) | `1024 × 32b` Block RAM (`FWFT`) |
| [`orb_pyr_scaler.sv`](hw/pyramid/rtl/orb_pyr_scaler.sv) (`×3`) | `4` clk / lvl (`4, 8, 12`) | `25/36` px/in-px | `Q8.0` -> `Q13.0` acc (`0..6375`) -> `Q8.0` | `1 × IMG_W` byte BRAM + `1` DSP (`×5243 >> 17`) |
| [`orb_window7.sv`](hw/fast/rtl/orb_window7.sv) | `2` clk | `1` win/clk | `Q8.0` -> `49 × Q8.0` (`392b` row-major) | `IMG_W × 48b` BRAM + `7 × 56b` FF array |
| [`orb_fast_core.sv`](hw/fast/rtl/orb_fast_core.sv) | `3` clk | `1` score/clk | `392b` win + `Q8.0` `thr` -> `Q12.0` (`0..4080`) | `16` 9b cmp + `25b` mask + 2-stage SAD tree |
| [`orb_nms3x3.sv`](hw/fast/rtl/orb_nms3x3.sv) | `3` clk | $\le 0.5$ kp/clk | `Q12.0` score -> `{score[11:0], y[11:0], x[11:0]}` | `(IMG_W-6) × 24b` BRAM + `8` 12b comparators |
| [`orb_gauss7.sv`](hw/gaussian/rtl/orb_gauss7.sv) | `2` clk | `1` px/clk | `392b` win -> `Q14.0` row -> `Q20.0 >> 12` (`Q8.0`) | Pure shift-add LUTs (`0` DSPs) |
| [`orient_linebuf.sv`](hw/orientation/rtl/orient_linebuf.sv) | `2` clk | `1` col/clk | `Q8.0` -> `37 × Q8.0` (`296b` col, shared w/ rBRIEF) | `(IMG_W-6) × 288b` BRAM |
| [`orient_colsum.sv`](hw/orientation/rtl/orient_colsum.sv) | `7` clk | `1` col/clk | `296b` col -> `S(C)` (`14b` U), `m01(C)` (`19b` S) | `37`-in + `18`-in `pipelined_adder_tree` |
| [`orient_moments.sv`](hw/orientation/rtl/orient_moments.sv) | `2` clk | `1` win/clk | `(S, m01c)` -> `m00` (`19b` U), `m10, m01` (`22b` S) | `37`-col SR + shift-add `18*Sin + 19*Sout` |
| [`orient_quantizer.sv`](hw/orientation/rtl/orient_quantizer.sv) | `4` clk | `1` ang/clk | `(m10, m01)` + `Q5.8` `TAN_TABLE` -> `(quad[1:0], sec[3:0])` | `16` parallel DSP products (`13` DSP/lvl) + prio-enc |
| [`kp_match.sv`](hw/orientation/rtl/kp_match.sv) (`orient_top`) | `+1` (`16` tot) | `1` kp/clk | Streams `(res_x, res_y)` vs `kp_fifo` (`RAMB18E2`) | `1024`-entry BRAM FWFT FIFO + raster comparator |
| `rbrief_fast.sv` (`origin/Raegrand`) | `2` clk (`+1` s0) | **`1` desc/clk (`II=1`)** | `8214b` (`37×37×Q6.0`) + `6b` ang -> `256b` desc | `375 × 64:1` LUT muxes + `256` 6b cmp (**`0` DSPs**) |
