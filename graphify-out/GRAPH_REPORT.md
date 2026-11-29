# Graph Report - VslamCihuyy  (2026-11-29)

## Corpus Check
- 132 files · ~360,587 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 152 file(s) not represented in the graph (top: .hex 90, (none) 32, .bin 9)
- WARNING: 152 of 325 files seen (47%) have no supported extractor and are missing from this graph entirely. It may look complete while representing only part of the codebase.

## Summary
- 833 nodes · 1526 edges · 102 communities (48 shown, 54 thin omitted)
- Extraction: 91% EXTRACTED · 9% INFERRED · 0% AMBIGUOUS · INFERRED: 134 edges (avg confidence: 0.85)
- Token cost: 0 input · 0 output

## Graph Freshness
- Built from commit: `e257198d`
- Run `git rev-parse HEAD` and compare to check if the graph is stale.
- Run `graphify update .` after code changes (no API cost).

## Community Hubs (Navigation)
- orient/patch_test.py
- tb_vslam_video
- 2. Module catalog
- tb_orb_match_sv
- orb_image_pyramid
- orb_extractor_level
- orb_records.py
- sim/patch_test.py
- orient/orientation_only.py
- FPGA Development
- os
- VslamCihuyy: FPGA-accelerated VSLAM (SystemVerilog), integration stage
- 1. `orb_pyr_scaler.v` (The Core Engine)
- Python Golden Model (`orb_pyramid_golden.py`) - Detailed Breakdown
- render_overlay_video.py
- Panduan Alur Kerja Sistem Frontend VSLAM (Python & Verilog)
- VslamCihuyy: FPGA-accelerated ORB front-end for VSLAM
- frontend_top/sim/manifest.json
- orient_colsum
- pyramid/sim/manifest.json
- data/README.md
- interfaces.md
- fast — 7x7 Window, FAST-9 Corner Score & 3x3 NMS
- frontend_top — Full PL Integration (`vslam_pl_top`)
- gaussian — 7x7 Binomial Gaussian Blur
- tb_dpi.c
- orientation — Intensity-Centroid Keypoint Orientation (`IC_Angle`)
- kp_match.sv
- orient_moments.sv
- pyramid — Multi-Scale Image Pyramid (`L0..L3`)
- tb_record_writer
- orb_match_top
- vslam_pl_golden.py
- tb_sec2_bugs.sv
- ORB matcher in SystemVerilog
- tb_ps_bufb_match.sv
- orb_lane
- run_hls.sh
- run_rtl.sh
- argparse
- trig_decoder
- TB_Frontend
- tb_system_top
- rbrief
- tb_vslam_pl_top
- tb_frontend_fixes.sv
- orb_extractor_ip
- vslam_cfg.py
- orb_pyramid_top
- host/README.md
- kp_fifo.sv
- common — Shared System Configuration
- constraints — Vivado Timing & Device Constraints
- hw — FPGA Programmable Logic (PL) Hardware Modules
- scripts — Build, Regression & Synthesis Automation
- docs — Architecture, Integration & Notes
- rbrief_python.py
- numpy
- math
- test_backend.py
- export_3d_ply.py
- model/orientation_only.py
- OrientationModule
- OrientationModule
- random
- orient/gen_vectors.py

## God Nodes (most connected - your core abstractions)
1. `2. Module catalog` - 30 edges
2. `main()` - 24 edges
3. `run_video()` - 20 edges
4. `estimate_pose_and_triangulate()` - 18 edges
5. `main()` - 18 edges
6. `parse_frame_bin()` - 16 edges
7. `run_gen()` - 15 edges
8. `_solve_and_cache()` - 14 edges
9. `run_gen()` - 14 edges
10. `tb_orb_match_sv` - 14 edges

## Surprising Connections (you probably didn't know these)
- `6. Known / Open architectural items` --references--> `estimate_pose_and_triangulate()`  [INFERRED]
  docs/integration.md → sw/host/src/orb_backend.py
- `Full Post-Fix Simulation Regression` --references--> `pack_matcher_job_stream()`  [INFERRED]
  docs/integration.md → sw/host/src/orb_records.py
- `Files` --references--> `pack_matcher_job_stream()`  [INFERRED]
  hw/frontend_top/README.md → sw/host/src/orb_records.py
- `2.0 `vslam_cfg_pkg` & `vslam_cfg.py` *(Single Parameter Source)*` --references--> `load_cfg()`  [INFERRED]
  docs/integration.md → common/model/vslam_cfg.py
- `Top-Level & Testbench` --references--> `fast_score()`  [INFERRED]
  docs/notes/frontend_verilog_explanation.md → hw/frontend_top/model/orb_frontend_golden.py

## Import Cycles
- 1-file cycle: `hw/matcher/rtl/orb_match_core.sv -> hw/matcher/rtl/orb_match_core.sv`
- 1-file cycle: `hw/matcher/rtl/orb_match_top.sv -> hw/matcher/rtl/orb_match_top.sv`
- 1-file cycle: `hw/matcher/rtl/orb_lane.sv -> hw/matcher/rtl/orb_lane.sv`

## Communities (102 total, 54 thin omitted)

### Community 0 - "orient/patch_test.py"
Cohesion: 0.19
Nodes (18): cmd_gen(), cmd_plot(), draw_dial(), draw_patch(), exact_img_angle(), img_angle(), load_names(), load_patches() (+10 more)

### Community 1 - "tb_vslam_video"
Cohesion: 0.18
Nodes (8): tb_vslam_video, axil_read, axil_write, write_u64_le, tb_top, axil_read, axil_write, drive_stream

### Community 2 - "2. Module catalog"
Cohesion: 0.05
Nodes (39): 1. Repository layout, 2.10 `pipelined_adder_tree`, 2.11 `orient_linebuf`, 2.12 `orient_colsum`, 2.13 `orient_moments`, 2.14 `orient_quantizer`, 2.15 `orient_core`, 2.16 `kp_fifo` (+31 more)

### Community 3 - "tb_orb_match_sv"
Cohesion: 0.17
Nodes (6): tb_orb_match_sv, axil_read, axil_write, push_query, push_train, run_matcher_job

### Community 4 - "orb_image_pyramid"
Cohesion: 0.22
Nodes (3): orb_image_pyramid, orb_pyr_scaler, TBImagePyramid

### Community 5 - "orb_extractor_level"
Cohesion: 0.08
Nodes (10): orb_fast_core, orb_nms3x3, orb_window7, orb_extractor_level, orb_frontend_level, orb_gauss7, tb_orient, tb_patch (+2 more)

### Community 6 - "orb_records.py"
Cohesion: 0.12
Nodes (13): _pack_and_write(), angle_deg_from_u16(), angle_u16_from_quad_sec(), _check_coord_budget(), FrameHeader, FramePacket, orb_ratio_table(), pack_matcher_buffer_b() (+5 more)

### Community 7 - "sim/patch_test.py"
Cohesion: 0.16
Nodes (20): cmd_gen(), cmd_plot(), cmd_sim(), draw_dial(), draw_patch(), exact_img_angle(), find_tool(), img_angle() (+12 more)

### Community 8 - "orient/orientation_only.py"
Cohesion: 0.18
Nodes (5): brute_force_moments(), check_against_brute_force(), demo_blob(), hw_to_image_angle(), Result

### Community 11 - "FPGA Development"
Cohesion: 0.15
Nodes (12): Advanced Techniques, AXI Protocol Compliance, Clock Domain Crossing, Debugging & Simulation, DMA Integration, FPGA Development, Latency Reduction, Modular Design & Code Organization (+4 more)

### Community 12 - "os"
Cohesion: 0.10
Nodes (16): make_pattern(), Essential Commands (PowerShell), Files, rbrief — Rotated BRIEF-256 Descriptor, _apply_loop_closure(), _compile_xsim(), main(), render_plot() (+8 more)

### Community 13 - "VslamCihuyy: FPGA-accelerated VSLAM (SystemVerilog), integration stage"
Cohesion: 0.17
Nodes (11): Commands (PowerShell), Compact instructions, Current stage, Error checklist (apply on every integration and review), First session: build the integration map, Honesty and boundaries, Integration workflow (in order), SystemVerilog rules (+3 more)

### Community 14 - "1. `orb_pyr_scaler.v` (The Core Engine)"
Cohesion: 0.17
Nodes (11): 1. `orb_pyr_scaler.v` (The Core Engine), 2. `orb_image_pyramid.v` (The Wrapper), 3. `TBImagePyramid.v` (The Testbench), Memory Initialization, Stage 0: Coordinates, Stage 1: The Line Buffer and 2x2 Window, Stage 2 & 3: Weights and Multiply-Accumulate (MAC), Stage 4: Normalization (+3 more)

### Community 15 - "Python Golden Model (`orb_pyramid_golden.py`) - Detailed Breakdown"
Cohesion: 0.25
Nodes (7): 1. Setup and Argument Parsing, 2. Image Loading and Preprocessing, 3. The Core Scaling Function (The Modulo-6 Math), 4. Bilinear Weight Calculation and Accumulation, 5. Normalization, 6. File Export (Hex Generation), Python Golden Model (`orb_pyramid_golden.py`) - Detailed Breakdown

### Community 16 - "render_overlay_video.py"
Cohesion: 0.22
Nodes (11): _close_loop_poses(), _depth_bgr(), main(), _proj_3d_panel(), _render_3d_panel(), _render_left_video(), _render_topdown_panel(), _sample_video_bgr() (+3 more)

### Community 17 - "Panduan Alur Kerja Sistem Frontend VSLAM (Python & Verilog)"
Cohesion: 0.40
Nodes (4): Langkah 1: Menghasilkan Data Referensi (Golden Data) dengan Python, Langkah 2: Kompilasi Sistem Hardware di Verilog, Langkah 3: Menjalankan Simulasi, Panduan Alur Kerja Sistem Frontend VSLAM (Python & Verilog)

### Community 18 - "VslamCihuyy: FPGA-accelerated ORB front-end for VSLAM"
Cohesion: 0.50
Nodes (3): Layout, Rules, VslamCihuyy: FPGA-accelerated ORB front-end for VSLAM

### Community 24 - "fast — 7x7 Window, FAST-9 Corner Score & 3x3 NMS"
Cohesion: 0.50
Nodes (3): Essential Commands (PowerShell), fast — 7x7 Window, FAST-9 Corner Score & 3x3 NMS, Files

### Community 25 - "frontend_top — Full PL Integration (`vslam_pl_top`)"
Cohesion: 0.50
Nodes (3): Essential Commands (PowerShell), Files, frontend_top — Full PL Integration (`vslam_pl_top`)

### Community 26 - "gaussian — 7x7 Binomial Gaussian Blur"
Cohesion: 0.50
Nodes (3): Essential Commands (PowerShell), Files, gaussian — 7x7 Binomial Gaussian Blur

### Community 27 - "tb_dpi.c"
Cohesion: 0.08
Nodes (38): orb_match_hls(), popcount64(), orb_pack_query0(), orb_pack_query1(), orb_pack_train(), orb_ratio_table(), orb_rot_bin(), orb_sext20() (+30 more)

### Community 28 - "orientation — Intensity-Centroid Keypoint Orientation (`IC_Angle`)"
Cohesion: 0.33
Nodes (4): Essential Commands (PowerShell), Files, orientation — Intensity-Centroid Keypoint Orientation (`IC_Angle`), test — Legacy Orientation Archive

### Community 31 - "pyramid — Multi-Scale Image Pyramid (`L0..L3`)"
Cohesion: 0.50
Nodes (3): Essential Commands (PowerShell), Files, pyramid — Multi-Scale Image Pyramid (`L0..L3`)

### Community 32 - "tb_record_writer"
Cohesion: 0.22
Nodes (4): orb_frontend_top, tb_record_writer, collect_a, write_u64_le

### Community 54 - "orb_match_top"
Cohesion: 0.25
Nodes (5): vslam_pl_top, orb_match_core, orb_match_pkg, orb_match_top, orb_match_pkg

### Community 55 - "vslam_pl_golden.py"
Cohesion: 0.05
Nodes (43): Modul Ekstraksi Fitur (Frontend), Modul Image Pyramid, Penjelasan Modul Verilog FPGA VSLAM, Top-Level & Testbench, fast_score(), gaussian7(), load_level(), main() (+35 more)

### Community 56 - "tb_sec2_bugs.sv"
Cohesion: 0.15
Nodes (10): kp4_read, kp4_write, odd_read, odd_write, pl_read, pl_write, pl_write_aw_first, pl_write_w_first (+2 more)

### Community 57 - "ORB matcher in SystemVerilog"
Cohesion: 0.40
Nodes (4): Interfaces, ORB matcher in SystemVerilog, Results (K26, out-of-context place & route, 300 MHz) vs the HLS kernel, Where each algorithm step lives

### Community 63 - "argparse"
Cohesion: 0.17
Nodes (10): build_pyramid(), build_weight_lut(), downscale_5_6(), downscale_5_6_streaming(), load_image(), main(), make_synthetic_image(), normalise() (+2 more)

### Community 64 - "trig_decoder"
Cohesion: 0.18
Nodes (5): rbrief_fast, rbrief_top, trig_decoder, tb_rbrief_top, tb_trig_decoder

### Community 65 - "TB_Frontend"
Cohesion: 0.50
Nodes (3): orb_stream_chk, TB_Frontend, report_level

### Community 68 - "tb_vslam_pl_top"
Cohesion: 0.25
Nodes (6): tb_vslam_pl_top, axil_read, axil_write, axil_write_aw_first, axil_write_w_first, run_extract_frame

### Community 69 - "tb_frontend_fixes.sv"
Cohesion: 0.29
Nodes (6): ip_read, ip_send_frame, ip_write, mat_read, mat_send_word, mat_write

### Community 72 - "orb_extractor_ip"
Cohesion: 0.29
Nodes (3): orb_extractor_ip, orb_record_writer, orb_input_fifo

### Community 76 - "vslam_cfg.py"
Cohesion: 0.13
Nodes (7): load_cfg(), _main(), _parse_sv_literal(), _strip_line_comment(), verify_frontend_sync(), VslamConfig, 2.0 `vslam_cfg_pkg` & `vslam_cfg.py` *(Single Parameter Source)*

### Community 78 - "host/README.md"
Cohesion: 0.15
Nodes (10): src — Legacy Prototype Source, 1. PS Backend Unit Tests, 2. Full Pipeline on a New Video (PL RTL `xsim` -> HTML 3D Map -> Overlay Video), 3. Re-run Only HTML Map or Overlay Video on an Already-Simulated Folder (No `xsim`), Essential Commands (PowerShell, run from repo root), Folder Structure, sw/host — PS Driver, Video Simulation & 3D Visualization, Essential Commands (PowerShell) (+2 more)

### Community 82 - "common — Shared System Configuration"
Cohesion: 0.50
Nodes (3): common — Shared System Configuration, Essential Commands (PowerShell), Files

### Community 83 - "constraints — Vivado Timing & Device Constraints"
Cohesion: 0.50
Nodes (3): constraints — Vivado Timing & Device Constraints, Essential Commands (PowerShell), Files

### Community 84 - "hw — FPGA Programmable Logic (PL) Hardware Modules"
Cohesion: 0.50
Nodes (3): Essential Commands (PowerShell), hw — FPGA Programmable Logic (PL) Hardware Modules, Subfolders & Dataflow

### Community 85 - "scripts — Build, Regression & Synthesis Automation"
Cohesion: 0.50
Nodes (3): Essential Commands (PowerShell), Files, scripts — Build, Regression & Synthesis Automation

### Community 91 - "rbrief_python.py"
Cohesion: 0.11
Nodes (11): check_range(), dump_rbrief_lut_svh(), generate_vectors(), load_image_quantized(), rbrief(), rotate(), s9(), sample_trig_pairs() (+3 more)

### Community 92 - "numpy"
Cohesion: 0.18
Nodes (12): rot_angle_deg(), run_video(), distribute_oct_tree(), match_descriptors(), _prep_frame(), scale_to_level0(), undistort_points(), write_frame_bin() (+4 more)

### Community 93 - "math"
Cohesion: 0.22
Nodes (11): _decompose_cheirality(), _eight_point_essential(), _enforce_essential(), estimate_pose_and_triangulate(), residuals(), _normalize_2d(), _rodrigues(), _rot_to_rvec() (+3 more)

### Community 94 - "test_backend.py"
Cohesion: 0.17
Nodes (8): _load_font(), main(), render_backend_visual(), _render_synthetic_3d_view(), _sample_texture(), test_a_rtl_roundtrip(), test_d_synthetic_3d_pose(), test_e_single_config_propagation()

### Community 95 - "export_3d_ply.py"
Cohesion: 0.20
Nodes (7): main(), _read_ply_xyzrgb(), _sample_video_bgr(), _to_cc(), _write_html_viewer(), _write_ply_xyzrgb(), unpack_matcher_output()

### Community 96 - "model/orientation_only.py"
Cohesion: 0.22
Nodes (5): brute_force_moments(), check_against_brute_force(), demo_blob(), hw_to_image_angle(), Result

### Community 99 - "random"
Cohesion: 0.31
Nodes (4): main(), make_image(), write_tan_table(), run_sim.sh script

### Community 100 - "orient/gen_vectors.py"
Cohesion: 0.32
Nodes (4): main(), make_image(), write_tan_table(), run_sim.sh script

## Knowledge Gaps
- **16 isolated node(s):** `drive_stream`, `kp_match`, `push_query`, `push_train`, `run_matcher_job` (+11 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 435 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **54 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `2. Module catalog` connect `2. Module catalog` to `vslam_cfg.py`?**
  _High betweenness centrality (0.042) - this node is a cross-community bridge._
- **Are the 8 inferred relationships involving `main()` (e.g. with `orb_match_ref_py()` and `make_pattern()`) actually correct?**
  _`main()` has 8 INFERRED edges - model-reasoned connections that need verification._
- **What connects `drive_stream`, `kp_match`, `push_query` to the rest of the system?**
  _16 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `2. Module catalog` be split into smaller, more focused modules?**
  _Cohesion score 0.05 - nodes in this community are weakly interconnected._
- **Why does `estimate_pose_and_triangulate()` connect `math` to `2. Module catalog`, `os`, `render_overlay_video.py`, `numpy`, `export_3d_ply.py`?**
  _High betweenness centrality (0.031) - this node is a cross-community bridge._
- **Should `orb_extractor_level` be split into smaller, more focused modules?**
  _Cohesion score 0.08333333333333333 - nodes in this community are weakly interconnected._
- **Why does `load_cfg()` connect `vslam_cfg.py` to `test_backend.py`?**
  _High betweenness centrality (0.028) - this node is a cross-community bridge._