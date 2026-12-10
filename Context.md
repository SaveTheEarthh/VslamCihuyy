# VslamCihuyy — AI Agent / LLM Project Context

> **Document Role:** Compact, high-signal technical context for any AI agent or LLM working in `/home/timothy/Documents/VslamCihuyy`.
> **Snapshot Date:** 2026-12-10
> **Workspace Status:** Directory cleanup & consolidation from `VslamCihuyy-Raegrand/` + 4 `origin/dev/feature-matching` files is **complete** on `integ/pl-unify`. See [`Plan.md`](Plan.md) for the next-stage roadmap to build the KV260 bitstream, bring up hardware drivers, and run full FPGA ORB-SLAM3.

---

## 1. Project Identity & Scope

- **Name:** `VslamCihuyy` — FPGA-accelerated ORB-SLAM3 Visual SLAM (VSLAM) front-end.
- **Target Hardware:** AMD/Xilinx **Kria KR260 Robotics Starter Kit** (`xck26-sfvc784-2LV-c`, Zynq UltraScale+ MPSoC — same K26 SOM chip as KV260; note `impl/VSLAM/VSLAM.xpr` currently still lists `xilinx.com:kv260_som:part0:2.0` and must be switched to KR260 board preset before bitstream export).
  - **PL (Programmable Logic, SystemVerilog RTL + Vitis HLS reference):** Streaming 4-level image pyramid, 7×7 windowing, FAST-16 corner detection + 3×3 NMS, 7×7 binomial Gaussian blur, 37×37 intensity-centroid orientation (`IC_Angle`, 64 sectors), 256-bit steered rBRIEF descriptors (`rbrief_fast`), Buffer-A DMA record writer (`orb_record_writer`), AXI4-Lite/AXIS extractor wrapper (`orb_extractor_ip`), 8-lane guided ORB descriptor matcher (`orb_match_top`), and unified top level (`vslam_pl_top` + Vivado BD wrapper `vslam_pl_top_bd.v`).
  - **PS (ARM Cortex-A53 Processing System; Python backend in `sw/host/`, ORB-SLAM3 C++ integration in `sw/orbslam3/`):** Buffer-A decoding, ORB-SLAM3 OctTree/QuadTree feature culling, level-0 coordinate scaling (`1.2^lvl`), Brown-Conrady lens undistortion, 64×48 spatial-grid counting sort + signed `Q11.8` Buffer-B packing for the PL matcher, 8-point rank-2 + cheirality LO-RANSAC Essential-matrix pose estimation, DLT triangulation, and soft-L1 Bundle Adjustment (BA).
- **Design References:**
  - Hardware architecture: Vemulapati & Chen, *"ORB-based SLAM accelerator on SoC FPGA"* (`arXiv:2207.08405v1`, "VSLAM2022").
  - Algorithmic golden model: Campos et al., *ORB-SLAM3* (IEEE T-RO 2021) & OpenCV `orb.cpp` (`bit_pattern_31_`, `pix_a < pix_b`).
- **Verification Principle:** Every PL stage has a bit-exact software golden model (Python or C) and self-checking testbenches. Never claim something works without simulation/synthesis output from the current session.

### Subsystem Ownership
| Subsystem | Path | Owner |
|---|---|---|
| Input FIFO & 4-level 5/6 Image Pyramid | `hw/pyramid/` | Timothy |
| 7×7 Window, FAST-16 SAD & 3×3 NMS | `hw/fast/` | Fadhly |
| Multiplier-Free 7×7 Binomial Gaussian | `hw/gaussian/` | Fadhly |
| 37×37 `IC_Angle` Orientation + `kp_fifo` | `hw/orientation/` | Raegrand |
| Trig LUT & 256-bit rBRIEF (`rbrief_fast`) | `hw/rbrief/` | Kenny |
| 8-Lane Guided Descriptor Matcher (HLS + SV) | `hw/matcher/` | Zaki |
| Full PL Integration, Vivado BD & PS Host | `hw/frontend_top/`, `sw/host/`, `impl/VSLAM/` | Team / Raegrand |

---

## 2. Repository & Branch Topology (As of 2026-12-10)

| Ref / Folder | State | Key Contents |
|---|---|---|
| `main` / `integ/pl-unify` (`af532b9`) | Base git commit | Working 4-level frontend (`orb_frontend_top`), `orb_record_writer`, flat `sw/host/`, `rbrief.sv` (257 clk/kp), stubbed `hw/matcher/`. |
| `origin/dev/feature-matching` (`873c1e9`) | Unmerged branch | Zaki's full `hw/matcher/` (C ref, Vitis HLS, SV RTL, 5 EuRoC `MH_01` pairs), `docs/notes/W8_Feature_Matching_FPGA.md`, `impl/scripts/vivado_ooc.tcl`, `sw/orbslam3/{dump_orbslam3.cc,build_dump.sh}`. |
| `origin/Raegrand` (`e257198`) | Unmerged branch | Integrates `hw/matcher/` + adds `rbrief_fast.sv` (`II=1`, 0 DSP, OpenCV `bit_pattern_31_`, `pix_a < pix_b`), `orb_extractor_ip.sv`, `vslam_pl_top.sv`, URAM `orb_record_writer`, BRAM `kp_fifo`, `constraints/vslam_pl_top_ooc.xdc`, `scripts/synth_k26_ooc.tcl`, video/3D host runners. |
| `VslamCihuyy-Raegrand/` *(dropped ZIP, Dec 9)* | **Newest codebase** | Supersedes `origin/Raegrand`: adds aged tie-break fix in `orb_frontend_top.sv`, `hw/frontend_top/rtl/vslam_pl_top_bd.v`, Vivado BD project `impl/VSLAM/` (Zynq US+ PS8 + 2× AXI DMA + `vslam_pl_top_bd`), reorganized `sw/host/{src,sim,test,data,results}/`, removes legacy `test/orient/`. *(Contains 209 MB generated `VSLAM.gen/` + media/PDFs to exclude/quarantine per `Plan.md`.)* |
| `VslamCihuyy-main/` *(dropped ZIP)* | Duplicate | Exact copy of `main @ af532b9`; scheduled for deletion in `Plan.md`. |
| `origin/{Timothy,Fadhly,Kenny,Zaki}` | Historical | Earlier individual stage branches already ported into `main`. |

> **Check first:** If `VslamCihuyy-Raegrand/` still exists at repo root, cleanup (`Plan.md`) has not been run yet and root RTL is still at `af532b9`. After `Plan.md` completes, root is the consolidated `VslamCihuyy-Raegrand/` baseline + 4 extras from `origin/dev/feature-matching`.

---

## 3. Single Source of Truth (`common/rtl/vslam_cfg_pkg.sv`)

All tunable parameters live in `common/rtl/vslam_cfg_pkg.sv` (compiled first in `scripts/rtl.f`) and are parsed at runtime by `common/model/vslam_cfg.py` (`CFG`, `load_cfg()`). Validate static C/SVH header sync with:
```bash
python3 common/model/vslam_cfg.py --check   # Expect: VSLAM_CFG_SYNC: PASS
```

### Key Active Parameters (Consolidated Raegrand Baseline)
| Group | Parameters & Values |
|---|---|
| **Image & Pyramid** | `IMG_W=640`, `IMG_H=480`, `PYR_LEVELS=4` (`L0..L3`), `PYR_ROUND=1`, `PYR_SCALE_FACTOR=1.2` (`5/6`), `FAST_THR=20`, `PIX_W=8`, `NMS_BORDER=3`, `AXIS_PIX_W=32`, `IN_FIFO_DEPTH=1024` |
| **Orientation & rBRIEF** | `N_SECT=64`, `PATCH_WIN=37`, `PATCH_HALF=18`, `ORIENT_TAN_FRAC=8` (`Q5.8`), `BRIEF_BITS=256`, `BRIEF_PIX_W=6` (`g_pixel[7:2]`), `BRIEF_SCALE_BITS=7` (`Q1.7`), `KP_FIFO_AW=10` (1024, BRAM FWFT), `OUT_FIFO_AW=6`, `PATTERN_USE_OPENCV=1` (`bit_pattern_31_`), `BRIEF_CMP_LT=1` (`pix_a < pix_b`) |
| **Buffer-A Wire Protocol** | `REC_AW=13` (`8192` max records, 10× URAM288), `MAGIC_ORBK=32'h4B42_524F` (`"ORBK"`), `FMT_VER=16'h0001`, `HEADER_BYTES=64`, `RECORD_BYTES=40` |
| **Buffer-B & Matcher** | `BUF_B_GRID_W=64`, `BUF_B_GRID_H=48`, signed **`Q11.8`** (`BUF_B_COORD_INT_BITS=11`, `FRAC=8`), `MATCH_TH_DIST=50`, `MATCH_WIN_R=100`, `MATCH_ONE_TO_ONE=1`, `MATCH_CHECK_ORIENT=1`, `MATCH_INIT_RATIO=0.9`, `MATCH_LANES=8`, `MATCH_MAX_TRAIN=8192`, `MATCH_MAX_QUERY=8192`, `MATCH_DIST_W=9`, `MATCH_DIST_NONE=511`, `MATCH_LIM_LEN=257` |
| **PS Backend** | `BACKEND_MAX_FEATURES=450`, `MATCH_MAX_DIST=64`, `MATCH_RATIO=0.8`, `ORIENT_HIST_BINS=30`, `RANSAC_ITERS=600`, `RANSAC_THRESH_PX=1.5`, `UNDISTORT_ITERS=8` |
| **Fast Simulation** | `SIM_IMG_W=144`, `SIM_IMG_H=108`; `PL_SIM_IMG_W=104`, `PL_SIM_IMG_H=84`; `UNIT_TB_IMG_W=480`, `UNIT_TB_IMG_H=640`; `MATCH_SV_MAX_Q=200` |

> **Warning:** Changing `SIM_IMG_*`, `PL_SIM_IMG_*`, `N_SECT`, `ORIENT_TAN_FRAC`, `PATTERN_USE_OPENCV`, `BRIEF_CMP_LT`, or `FAST_THR` requires regenerating the affected golden `.hex`/`.svh` vectors before simulating.

---

## 4. Hardware & Software Architecture Summary

### 4.1 End-to-End Pipeline
```text
[DDR4 Frame] --DMA0 MM2S (32b AXIS+TLAST)--> vslam_pl_top.u_extractor (orb_extractor_ip)
  -> orb_input_fifo (FWFT 32b->8b) -> orb_image_pyramid (L0 + 3x 5/6 orb_pyr_scaler, 4 clk/stage)
  -> 4x orb_extractor_level:
       orb_window7 (2 clk) -> { orb_fast_core (3 clk) -> orb_nms3x3 (3 clk) }
                           || { orb_gauss7 (>>12, 2 clk, 0 DSP) }
       -> orient_top (16 clk: 37-row BRAM linebuf + adder tree + recursive m00/m10/m01 + Q5.8 TAN_TABLE + BRAM kp_fifo w/ AUX_W=12 score)
       -> shared lb_col tap (Q8.0->Q6.0) + 13-clk SRL delay + 37-col SR -> 8214b patch
  -> orb_frontend_top: 4x 1-deep CE hold regs + aged round-robin arbiter (L0..L3 tie-break)
  -> 1x shared rbrief_fast (2-clk, II=1, 0 DSP, 375-pt 64:1 pre-rotated LUT in rbrief_lut.svh)
  -> orb_record_writer (10x URAM288, 8192 recs, ST_ABORT_LAST) --DMA0 S2MM (64b AXIS Buffer A)--> [DDR4]

[PS Host (sw/host/src/)]
  orb_records.py: parse Buffer-A ("ORBK" 64B hdr + N*40B recs)
  orb_backend.py: OctTree cull (450 kps) -> scale 1.2^lvl -> Brown-Conrady undistort
  orb_records.py: 64x48 grid counting sort -> pack Buffer-B (257 ratio_lim + 5*N_tr + 6*N_q u64 words, Q11.8)

[DDR4 Buffer B] --DMA1 MM2S (64b AXIS)--> vslam_pl_top.u_matcher (orb_match_top)
  -> orb_match_core + 8x orb_lane (40 URAM + 8x RAMB18E2 md_mem, 0 DSP):
       range [lo,hi) + valid + level + Q11.8 window + 256b XOR/popcount + ratio_lim[best2] + 1-to-1 steal + 30-bin rot hist
  --DMA1 S2MM (32b AXIS {dist[15:0], idx[15:0]})--> [PS Host: 8-pt rank-2 cheirality LO-RANSAC + DLT + soft-L1 BA]
```

### 4.2 Critical RTL Invariants & Interfaces
- **Clock & Reset:** Single clock `aclk` in `vslam_pl_top`; 100% synchronous resets (0 async-reset FFs in post-fix synthesis). `orb_*` uses active-high `rst`; `orient_*`, `rbrief_fast`, `orb_match_*`, `orb_extractor_ip`, `vslam_pl_top` use active-low `rst_n`/`aresetn`.
- **AXI4-Lite Register Map (`vslam_pl_top`, 12-bit address, registered 3-state 1-to-2 splitter on `addr[8]`):**
  - `0x000..0x020` (`u_extractor`): `0x00 CTRL` (`W[0]`=start, `W[1]`=abort; `R`=`{tlast_err, arb_ovf, kp_ovf, done_sticky, busy}`), `0x04 THR`, `0x08 FRAME_ID`, `0x0C TS_LO`, `0x10 TS_HI`, `0x14 STATUS` (`{n_dropped[15:0], fifo_level[15:0]}`), `0x18 N_PIXELS`, `0x1C IMG_DIM`, `0x20 ERR_STAT`.
  - `0x100..0x114` (`u_matcher`): `0x00 CTRL` (`W[0]`=start, `W[1]`=abort; `R`=`{clamped, done, busy}`), `0x04 N_TRAIN`, `0x08 N_QUERY`, `0x0C TH_DIST`, `0x10 FLAGS` (`{check_orient, one_to_one}`), `0x14 N_MATCHES`.
- **AXI4-Stream Safety:** `valid` never depends on `ready`; `tdata`/`tlast` held stable while `tvalid && !tready`. Both `orb_extractor_ip`/`orb_record_writer` (`ST_ABORT_LAST`) and `orb_match_core` (`S_ABORT_LAST`) emit a legal closing `tlast=1` beat on SW abort without violating AXI4-Stream rules.
- **Buffer-A Layout (64-bit LE):** `64 B` (`8×u64`) `"ORBK"` header + `N × 40 B` (`5×u64`) records (`w0..w3` = `desc[255:0]`, `w4` = `{res[3:0], angle16[15:0], score[15:0], valid[0], lvl[2:0], y[11:0], x[11:0]}`).
- **Vivado BD Wrapper:** `hw/frontend_top/rtl/vslam_pl_top_bd.v` (Verilog-2001 wrapper with `X_INTERFACE_INFO` attributes and `m_axis_*_tkeep` tie-offs) connects `vslam_pl_top` into `impl/VSLAM/VSLAM.srcs/sources_1/bd/vslam_bd/vslam_bd.bd`.

---

## 5. Verification Status & Honest Gaps

### 5.1 Documented Results (from `docs/integration.md` & `hw/matcher/rtl/README.md`)
- **RTL & PS Simulations:** All 14 test suites documented PASS on Raegrand's baseline (`tb_image_pyramid`, `tb_orb_pyramid_top`, `tb_frontend`, `tb_system_top` `459/459`, `tb_record_writer`, `tb_vslam_pl_top` `103/103`, `tb_frontend_fixes` `6/6`, `tb_sec2_bugs` `10/10`, `tb_orient` `gap=0/40`, `tb_patch` `8/8`, `tb_trig_decoder`/`tb_rbrief`/`tb_rbrief_top`, `tb_orb_match_sv` `69/69`, `tb_ps_bufb_match` `265/265`, `test_backend.py` Tests A–F).
- **Kria K26 Post-Synth OOC (`vslam_pl_top` @ provisional `200 MHz`, Vivado 2026.1):**
  - LUTs: `62,005 / 117,120` (`52.94%`), FFs: `79,207 / 234,240` (`33.81%`), BRAM36 eq.: `52.5 / 144` (`36.46%`), URAM288: `50 / 64` (`78.13%`), DSP48E2: `55 / 1,248` (`4.41%`), `0` latches, `0` async-reset FFs.
  - Pre-route OOC timing: `WNS = +1.138 ns`, `TNS = 0.000 ns` (`0 / 164,221` failing).
- **Standalone Matcher Post-Route OOC (`orb_match_top` @ `300 MHz`, K26):**
  - `11,508` LUTs (`9.8%`), `4,759` FFs (`2.0%`), `10.5` BRAM36 (`7.3%`), `40` URAM (`62.5%`), `0` DSP, `WNS = +0.047 ns`; `1,883/1,883` bit-exact vs ORB-SLAM3 across 5 EuRoC `MH_01` pairs (`0.89 ms` vs `5.0–6.5 ms` CPU).

### 5.2 NOT Yet Verified / Open Risks
1. **Full-chip Vivado P&R (`opt/place/route`), routed timing, and bitstream generation** for `vslam_bd` (`vslam_pl_top` + Zynq US+ PS8 + 2× AXI DMA + SmartConnect) — URAM is already at `78.13%` (`50/64`), so routing congestion & post-route WNS are `UNKNOWN`.
2. **On-board Kria KV260 hardware execution** (Linux/PYNQ/bare-metal DMA driver, DDR4 bandwidth, real-time FPS).
3. **Full `640×480` end-to-end extractor + matcher co-sim** (full-system sims ran at `144×108` and `104×84`; video sims ran at `184×104` / `104×184`).
4. **Undecided system specs:** Physical camera/sensor interface, target FPS, final PL clock frequency (`200 MHz` is provisional), dataset benchmark target (`data/frames/` still empty).
5. **Intentionally excluded algorithmic features:** 8 pyramid levels (`L0..L7`), FAST retry threshold (`thr=7`), and Harris corner score (excluded to fit K26 LUT/BRAM without time-multiplexing).
6. **PS backend pose estimator:** Uses 8-pt rank-2 + cheirality LO-RANSAC (future upgrade: 5-pt Essential + H/F model selection, or full C++ ORB-SLAM3 hookup via `sw/orbslam3/`).

---

## 6. Local Environment & Commands

- **Host OS:** Linux (case-sensitive filesystem, `bash`).
- **Installed locally:** `iverilog` (`-g2012`), `vvp`, `gcc`, `git`, `python3` (`numpy 1.26.4`, `Pillow 12.3.0`, `scipy 1.11.4`, `cv2 4.9.0`, `matplotlib 3.11.2`).
- **Not on default `PATH`:** Vivado / `xsim` (`xvlog`/`xelab`/`xsim`), ModelSim, `graphify` CLI. *(TBs requiring `xsim` — `tb_system_top`, `tb_vslam_pl_top`, `tb_frontend_fixes`, `tb_sec2_bugs` — are run on a Vivado-equipped machine/shell.)*
- **Key Commands (after `Plan.md` consolidation):**
  ```bash
  # Config sync check
  python3 common/model/vslam_cfg.py --check

  # Linux Icarus + PS regression
  bash scripts/run_all.sh

  # PS backend unit & Buffer-B bridge test
  python3 sw/host/test/test_backend.py

  # Compile any single Icarus TB from repo root (run vvp inside the stage's sim/ dir!)
  iverilog -g2012 -Wall -s <tb_top> -o build/<tb>.out -c scripts/rtl.f <path/to/tb.sv>
  ```
- **Compile Order:** Always use `scripts/rtl.f` (`+incdir+hw/orientation/rtl`, `+incdir+hw/rbrief/rtl`, `vslam_cfg_pkg.sv`, `orb_match_pkg.sv`, then all 29 RTL `.sv` files). Never use wildcards.
- **Working Directory Rule for Simulation:** Testbenches and `rbrief.sv` resolve `.hex` paths relative to CWD — always run `vvp` from the corresponding `hw/<stage>/sim/` directory.

---

## 7. Hard Agent Rules

1. **No pushing:** Local push is locked (`no_push`). Never push to GitHub.
2. **Repo hygiene (`README.md`):** Never commit generated files (`build/`, `*.gen/`, `*.pb`, `*.vcd`, `xsim.dir/`), large datasets, videos (`*.mp4`), or PDFs (`*.pdf`). Keep filenames lowercase.
3. **SystemVerilog hygiene (`AGENTS.md`):** `` `default_nettype none `` / `wire`, `logic`, `always_ff` / `always_comb`, named port connections, explicit fixed-point (`Qm.n`) comments, no latches, no `#delays`/`initial` in synthesizable RTL, synchronous resets.
4. **Graphify rule (`.agents/rules/graphify.md`):** After code edits, run `graphify update .` if installed; otherwise note that `graphify-out/` was not updated.
5. **Honesty:** Always report exact commands run, PASS/FAIL counts, what was NOT verified, and open risks.
