# VslamCihuyy — System Block Diagrams (`BlockDiagram.md`)

> Complete Mermaid architecture diagrams for **Kria K26 SoC (`KR260` / `KV260`, `xck26-sfvc784-2LV-c`)**:
> 1. **PL (FPGA Fabric)** — `vslam_pl_top` (`200 MHz`, `640×480` 4-level Extractor + 8-Lane Guided Matcher)
> 2. **PS (ARM Cortex-A53)** — Both **Stage 1 Python/PYNQ (`sw/host/`)** and **Stage 2 Native C++17 + `ORB_SLAM3` (`sw/orbslam3/`)**
> 3. **PS ↔ PL Co-Design Integration** — Full K26 SoC dataflow + exact anti-deadlock AXI-Lite / AXI-DMA handshake sequence

---

## 1. How the PL (FPGA Fabric) Works (`vslam_pl_top` @ `200 MHz`)

The PL contains two independent streaming hardware accelerators sharing a single `200 MHz` clock (`aclk`), controlled via a 1-to-2 AXI4-Lite splitter (`addr[8]`) and fed via two 32-bit AXI-DMAs (`axi_dma_0` and `axi_dma_1`).

```mermaid
flowchart LR
    subgraph AXIL["AXI4-Lite Control (0xA002_0000)"]
        SPLIT["1-to-2 Registered Splitter\n(addr[8] decode)"]
        REG_EXT["Extractor Regs (+0x000..0x020)\nCTRL, THR, FRAME_ID, TS,\nSTATUS, N_PIXELS, IMG_DIM, ERR"]
        REG_MAT["Matcher Regs (+0x100..0x114)\nCTRL, N_TRAIN, N_QUERY,\nTH_DIST, FLAGS, N_MATCHES"]
        SPLIT -->|"addr[8]=0"| REG_EXT
        SPLIT -->|"addr[8]=1"| REG_MAT
    end

    subgraph EXT["DMA0 Extractor Pipeline (orb_extractor_ip — 1.88 ms raw / 533 FPS)"]
        DMA0_IN["DMA0 MM2S\n32b AXIS + TLAST\n(640x480 Grayscale)"] --> IN_FIFO["orb_input_fifo\n32b->8b FWFT (1024-deep)"]
        IN_FIFO --> PYR["orb_image_pyramid\nL0 + 3x orb_pyr_scaler (5/6)\n4-level streaming"]

        PYR -->|"4 parallel levels (L0..L3)"| LVL["4x orb_extractor_level"]

        subgraph LVL_DETAIL["Inside Each orb_extractor_level"]
            W7["orb_window7 (2 clk)\n7x7 sliding window"] --> FAST["orb_fast_core (3 clk)\n-> orb_nms3x3 (3 clk)"]
            W7 --> GAUSS["orb_gauss7 (2 clk)\n7x7 binomial >>12 (0 DSP)"]
            FAST --> ORI["orient_top (16 clk)\n37x37 BRAM linebuf + m10/m01\nQ5.8 TAN_TABLE (64 sect) + kp_fifo"]
            GAUSS --> ORI
            GAUSS --> PATCH["Shared lb_col (Q8.0->Q6.0)\n+ 13-clk SRL + 37-col SR\n(8214-bit 37x37 patch)"]
        end

        LVL --> ARB["orb_frontend_top\n4x Hold Regs +\nAged Round-Robin Arbiter"]
        ARB --> RBRIEF["Shared rbrief_fast\n(2-clk, II=1, 0 DSP)\n64-sect Pre-Rotated OpenCV LUT\n-> 256-bit Descriptor"]
        RBRIEF --> WR["orb_record_writer\n10x URAM288 (8192 recs max)\nHeader ORBK (64B) + N*40B\nST_ABORT_LAST safe TLAST"]
        WR --> DMA0_OUT["DMA0 S2MM\n64b AXIS Buffer A\n-> DDR4 CMA"]
    end

    subgraph MAT["DMA1 8-Lane Matcher (orb_match_top — 1.91..2.99 ms @ 200 MHz)"]
        DMA1_IN["DMA1 MM2S\n64b AXIS Buffer B\n(257 ratio_lim + 5*N_tr + 6*N_q)"] --> MCORE["orb_match_core\nLoad ratio_lim LUT +\nDistribute Train to 8 Lanes"]
        MCORE --> LANES["8x orb_lane (Parallel, 0 DSP)\n40x URAM + 8x RAMB18E2 md_mem\n2,048 bit/clk XOR + Popcount\nRange [lo,hi) + Level + Q11.8 Window\nRatio LUT + 1-to-1 Steal"]
        LANES --> ROTHIST["30-Bin Orientation\nConsistency Histogram\n+ S_ABORT_LAST safe TLAST"]
        ROTHIST --> DMA1_OUT["DMA1 S2MM\n32b AXIS Matches\n{dist[15:0], idx[15:0]} -> DDR4"]
    end

    REG_EXT -.->|"THR, START, ABORT"| WR
    REG_EXT -.->|"START / THR"| PYR
    REG_MAT -.->|"N_TRAIN, N_QUERY, FLAGS, START"| MCORE
```

### Key PL Hardware Highlights
- **Single-pass streaming:** Pixels never bounce back to DDR4 between pyramid scales, FAST, Gaussian blur, orientation, or rBRIEF.
- **Zero-DSP rBRIEF & Matcher:** `orb_gauss7`, `rbrief_fast` (`II=1`, shared across all 4 levels), and all 8 `orb_lane` engines use `0` DSPs (`55` DSPs total across the entire PL = `4.41%` of K26).
- **Safe Abort:** Writing `CTRL[1] = 1` forces `ST_ABORT_LAST` (extractor) and `S_ABORT_LAST` (matcher) to emit a legal closing `TLAST=1` beat so AXI-DMA never deadlocks on timeouts.

---

## 2. How the PS (ARM Cortex-A53) Works — Python Version vs. C++ Version

Both PS backends talk to the **exact same PL (`vslam.bit`)** and **exact same Buffer-A / Buffer-B wire formats**, but differ in memory transport, CPU overhead, and 3D SLAM backend depth.

### 2A. Stage 1 — Python / PYNQ Backend (`sw/host/`)
*Best for rapid bring-up, live USB webcam Jupyter demos, and `.mp4`/`.ply`/`.json` export (`5.27–10.19 FPS`, `15.12 cm` ATE on TUM `fr1/xyz`).*

```mermaid
flowchart TD
    PY_IN["1. Input Source (run_kr260_vslam.py)\nUSB Webcam (/dev/video0) | Video (.mp4) | TUM Frames\n4:3 Center-Crop -> 640x480 Grayscale"] --> PY_DRV1["2. PL Driver — Trip 1 (vslam_fpga_driver.py)\nPynqVslamDriver / UioDevmemVslamDriver / MockVslamDriver\nUncached CMA (< 2 GB) via pynq.allocate(cacheable=False)"]

    PY_DRV1 -->|"DMA0: Pixels -> Buffer A (~6-31 ms)"| PY_PARSE["3. Buffer-A Decode (orb_records.py)\nNumPy parse 64B ORBK header + N*40B records"]

    PY_PARSE --> PY_PREP["4. PS Feature Prep (orb_backend.py — ~86-115 ms Python bottleneck)\n- distribute_oct_tree (cull to ~450 kps)\n- scale_to_level0 (x 1.2^level)\n- Brown-Conrady undistort_points\n- 64x48 grid counting sort -> pack Buffer B (Q11.8)"]

    PY_PREP --> PY_DRV2["5. PL Driver — Trip 2 (vslam_fpga_driver.py)\nSend Buffer B via DMA1 MM2S -> Read Matches via DMA1 S2MM\n(~2.7 ms)"]

    PY_DRV2 --> PY_POSE["6. Frame-to-Frame Visual Odometry (orb_backend.py — ~18 ms)\ncv2.findEssentialMat (RANSAC) -> cv2.decomposeEssentialMat\n-> cv2.triangulatePoints (Cheirality) + Scale Propagation\n+ Auto-Recovery (reseed_kf on low displacement/lost)"]

    PY_POSE --> PY_OUT["7. Visuals & Outputs\n- Live Jupyter Stream (http://kria-ip:9090)\n- *_overlay.mp4, *_map.ply, *_traj.txt, *_run.json"]
```

### 2B. Stage 2 — Native C++17 + Full `ORB_SLAM3` Backend (`sw/orbslam3/`)
*Best for real-time speed and full SLAM accuracy (`14.10–14.45 FPS` = **`2.20×` vs CPU**, **`1.02 cm` ATE**, `r = +0.998` on TUM `fr1/xyz`).*

```mermaid
flowchart TD
    CPP_IN["1. Input Sequence (ORB_SLAM3 mono_tum / ROS 2)\nTUM RGB-D | EuRoC | Video | Camera"] --> CPP_ENV["2. Runtime Switch (fpga_orbslam3_runtime.hpp)\nVSLAM_USE_FPGA=0 (CPU) | 1 (FPGA)\nVSLAM_USE_DEVMEM=1, VSLAM_CMA_BACKEND=xrt"]

    CPP_ENV -->|"Reversible Hook in ORBextractor.cc\n(accepts vLapping {0,0} and {0,>=width})"| CPP_EXT["3. FPGA Extractor Bridge (orbslam3_bridge.hpp)\nfpgaExtractToOrbSlam3() -> FpgaVslamDriver::extractFrame()\nDevMemMmio (0xA000_0000 / 0xA002_0000)\n+ XrtDmaBuf (dlopen libxrt_core.so.2, < 2 GB) + dsb sy\n-> C++ parseBufferA() + distributeOctTree()\n(2.73 ms/frame avg = 366 FPS!)"]

    CPP_EXT -->|"cv::KeyPoint + cv::Mat (256b descriptors)"| CPP_TRACK["4. ORB-SLAM3 Tracking Thread (ARM Cortex-A53)"]

    CPP_TRACK -->|"Init frames: Reversible Hook in\nORBmatcher::SearchForInitialization()"| CPP_MAT["5. FPGA Matcher Bridge (orbslam3_bridge.hpp)\nfpgaMatchSearchForInit() -> packMatcherJob() (64x48, Q11.8)\n-> FpgaVslamDriver::matchJob() via DMA1 (0xA001_0000)\n(2.99 ms/call, 5000x5000 -> 847 matches)"]

    CPP_MAT --> CPP_TRACK

    CPP_TRACK -->|"Subsequent frames:\nMotion Model + SearchByProjection + Pose Opt"| CPP_MAP["6. ORB-SLAM3 Local Mapping Thread (ARM)\nKeyframe Insertion + MapPoint Triangulation\n+ g2o Local Bundle Adjustment (Optimizer.cc)"]

    CPP_MAP --> CPP_LOOP["7. ORB-SLAM3 Loop Closing Thread (ARM)\nDBoW2 Place Recognition (ORBvoc.txt)\n+ Sim(3) Alignment + Essential Graph + Global BA"]

    CPP_LOOP --> CPP_OUT["8. Outputs & Verification\n- KeyFrameTrajectory.txt (1.02 cm ATE RMSE)\n- [KR260_ORBSLAM3_STATS] telemetry\n- compare_tum.py (tum_compare_axes.png & 3D HTML)"]
```

---

## 3. How PS and PL Work Together (Full Kria K26 SoC Architecture)

### 3A. End-to-End Hardware/Software Co-Design Map

```mermaid
flowchart LR
    subgraph PS["Kria K26 PS — Quad ARM Cortex-A53 (Ubuntu 22.04 Linux)"]
        APP_PY["Stage 1: Python / PYNQ VO\n(sw/host/run_kr260_vslam.py)"]
        APP_CPP["Stage 2: C++17 ORB-SLAM3\n(mono_tum + sw/orbslam3/)"]
        DRV["Unified Driver Contract\nAXI-Lite MMIO + Uncached CMA (< 2 GB)\nARM64 dsb sy Memory Barriers"]
        APP_PY --> DRV
        APP_CPP --> DRV
    end

    subgraph DDR["Shared DDR4 RAM (4 GB — Uncached CMA Region < 0x8000_0000)"]
        S_PIX["Slice 0: Input Frame\n640x480 Grayscale (307 KB)"]
        S_BUFA["Slice 1: Buffer A\n64B ORBK + <=8192x40B (~328 KB)"]
        S_BUFB["Slice 2: Buffer B\n257 lim + 5*N_tr + 6*N_q u64"]
        S_MAT["Slice 3: Match Output\nN_query x 4B {dist, idx}"]
    end

    subgraph PL["Kria K26 PL — FPGA Fabric (vslam.bit @ 200 MHz)"]
        DMA0["axi_dma_0\n(0xA000_0000, 32-bit)"]
        DMA1["axi_dma_1\n(0xA001_0000, 32-bit)"]
        PL_EXT["vslam_pl_top.u_extractor\n(+0x000: 4-Lvl Pyramid + FAST +\nGauss + IC_Angle + rBRIEF + URAM)"]
        PL_MAT["vslam_pl_top.u_matcher\n(+0x100: 8-Lane Guided Matcher\n40x URAM + 30-bin RotHist)"]
    end

    DRV -->|"AXI4-Lite GP\n0xA000_0000..0xA002_0FFF"| DMA0
    DRV -->|"AXI4-Lite GP"| DMA1
    DRV -->|"AXI4-Lite GP"| PL_EXT
    DRV -->|"AXI4-Lite GP"| PL_MAT

    DRV <-->|"CPU Write Pixels / Read Buffer A\nWrite Buffer B / Read Matches"| DDR

    S_PIX -->|"HP0 MM2S"| DMA0
    DMA0 -->|"32b AXIS"| PL_EXT
    PL_EXT -->|"64b AXIS"| DMA0
    DMA0 -->|"HP0 S2MM"| S_BUFA

    S_BUFB -->|"HP1 MM2S"| DMA1
    DMA1 -->|"64b AXIS"| PL_MAT
    PL_MAT -->|"32b AXIS"| DMA1
    DMA1 -->|"HP1 S2MM"| S_MAT
```

### 3B. Exact Anti-Deadlock Handshake Sequence (Per Frame)

Both Python (`vslam_fpga_driver.py`) and C++ (`fpga_vslam_driver.cpp`) enforce the **exact same ordering** (`armS2mm` → `CTRL.start` → `dsb sy` → `startMm2s`) so the AXI4-Stream pipeline never back-pressures into deadlock:

```mermaid
sequenceDiagram
    participant PS as ARM PS (Python or C++ Driver)
    participant CMA as DDR4 Uncached CMA (< 2 GB)
    participant DMA0 as AXI-DMA0 (0xA000_0000)
    participant EXT as PL Extractor (+0x000)
    participant DMA1 as AXI-DMA1 (0xA001_0000)
    participant MAT as PL 8-Lane Matcher (+0x100)

    Note over PS,EXT: Trip 1 — Feature Extraction (DMA0, ~1.88 ms raw / 2.73 ms C++ total)
    PS->>CMA: memcpy 640x480 grayscale frame to slice_pix
    PS->>EXT: Write THR, FRAME_ID, TS_LO, TS_HI
    PS->>DMA0: 1. armS2mm(slice_buf_a, MAX_BUF_A_BYTES) [Receiver armed FIRST]
    PS->>EXT: 2. Write CTRL = START (bit 0)
    PS->>CMA: ARM64 dsb sy barrier
    PS->>DMA0: 3. startMm2s(slice_pix, 307200 B) [Launch pixel stream]
    CMA->>DMA0: Read 307,200 bytes (HP0)
    DMA0->>EXT: Stream 32-bit AXIS + TLAST
    EXT->>DMA0: Stream 64-bit AXIS Buffer A (ORBK + N*40B) + TLAST
    DMA0->>CMA: Write Buffer A to slice_buf_a (HP0)
    PS->>DMA0: Poll MM2S IDLE/IOC + S2MM IDLE/IOC -> rx_bytes
    PS->>EXT: Poll CTRL DONE=1 && BUSY=0; read STATUS & ERR_STAT
    CMA->>PS: parseBufferA() + OctTree cull + (scale/undistort)

    Note over PS,MAT: Trip 2 — Guided Matching (DMA1, ~1.91..2.99 ms)
    PS->>CMA: Pack 64x48 grid Buffer B (Q11.8) into slice_buf_b
    PS->>MAT: Write N_TRAIN, N_QUERY, TH_DIST, FLAGS
    PS->>DMA1: 1. armS2mm(slice_match, N_query*4 B) [Receiver armed FIRST]
    PS->>MAT: 2. Write CTRL = START (bit 0)
    PS->>CMA: ARM64 dsb sy barrier
    PS->>DMA1: 3. startMm2s(slice_buf_b, stream_bytes)
    CMA->>DMA1: Read Buffer B (HP1)
    DMA1->>MAT: Stream 64-bit AXIS Buffer B + TLAST
    MAT->>DMA1: Stream 32-bit AXIS {dist, idx} + TLAST
    DMA1->>CMA: Write matches to slice_match (HP1)
    PS->>DMA1: Poll MM2S + S2MM IDLE/IOC (verify rx_bytes == N_query*4)
    PS->>MAT: Poll CTRL DONE=1 && BUSY=0; read N_MATCHES
    CMA->>PS: Decode matches -> Pose Estimation / ORB-SLAM3 Tracking + BA

    Note over PS,MAT: Error Recovery (On Any Timeout / DMA Error)
    PS-->>EXT: Write CTRL = ABORT (bit 1) -> ST_ABORT_LAST emits legal TLAST
    PS-->>MAT: Write CTRL = ABORT (bit 1) -> S_ABORT_LAST emits legal TLAST
    PS-->>DMA0: Soft-reset MM2S & S2MM DMACR[2]
    PS-->>DMA1: Soft-reset MM2S & S2MM DMACR[2]
```

---

## 4. Quick Reference — Python vs. C++ Backend Summary

| Stage | Python Backend (`sw/host/`) | C++17 Backend (`sw/orbslam3/` + `ORB_SLAM3`) |
|---|---|---|
| **Bitstream Loaded** | `vslam.bit` (`200 MHz`) via PYNQ `Overlay` | Same `vslam.bit` (`200 MHz`) via `load_bitstream_pynq.py` |
| **DMA Memory** | `pynq.allocate(..., cacheable=False)` | `XrtDmaBuf` (`libxrt_core.so.2`) or `u-dma-buf` |
| **Extractor Call** | Every frame (`DMA0`) | Every frame (`DMA0` via `ORBextractor.cc` hook) |
| **Matcher Call** | Every consecutive frame pair (`DMA1`) | Initialization (`DMA1` via `ORBmatcher::SearchForInitialization` hook) |
| **Pose & Mapping** | OpenCV Essential Matrix RANSAC + `reseed_kf` (VO) | Full `ORB_SLAM3` (Keyframes + Local BA + DBoW2 Loop Closure) |
| **Verified TUM `fr1/xyz`** | `5.27 FPS`, **`15.12 cm`** ATE RMSE | **`14.10–14.45 FPS`** (`2.20×` vs CPU), **`1.02 cm`** ATE RMSE |
