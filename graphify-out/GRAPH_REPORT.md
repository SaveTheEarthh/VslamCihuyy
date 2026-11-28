# Graph Report - VslamCihuyy  (2026-11-28)

## Corpus Check
- 123 files · ~358,040 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 151 file(s) not represented in the graph (top: .hex 90, (none) 32, .bin 9)
- WARNING: 151 of 313 files seen (48%) have no supported extractor and are missing from this graph entirely. It may look complete while representing only part of the codebase.

## Summary
- 776 nodes · 1530 edges · 77 communities (27 shown, 50 thin omitted)
- Extraction: 95% EXTRACTED · 5% INFERRED · 0% AMBIGUOUS · INFERRED: 79 edges (avg confidence: 0.85)
- Token cost: 0 input · 0 output

## Graph Freshness
- Built from commit: `15ea2e83`
- Run `git rev-parse HEAD` and compare to check if the graph is stale.
- Run `graphify update .` after code changes (no API cost).

## Community Hubs (Navigation)
- os
- tb_orb_match_sv
- 2. Module catalog
- orb_pyramid_golden.py
- orb_frontend_top
- orb_extractor_level
- sim/patch_test.py
- model/orientation_only.py
- test_backend.py
- FPGA Development
- numpy
- VslamCihuyy: FPGA-accelerated VSLAM (SystemVerilog), integration stage
- 1. `orb_pyr_scaler.v` (The Core Engine)
- Python Golden Model (`orb_pyramid_golden.py`) - Detailed Breakdown
- Panduan Alur Kerja Sistem Frontend VSLAM (Python & Verilog)
- VslamCihuyy: FPGA-accelerated ORB front-end for VSLAM
- frontend_top/sim/manifest.json
- orient_colsum
- pyramid/sim/manifest.json
- data/README.md
- interfaces.md
- fast/README.md
- frontend_top/README.md
- gaussian/README.md
- tb_dpi.c
- orientation/README.md
- kp_match.sv
- orient_moments.sv
- pyramid/README.md
- rbrief/README.md
- orb_frontend_golden.py
- vslam_pl_golden.py
- tb_sec2_bugs.sv
- ORB matcher in SystemVerilog
- tb_ps_bufb_match.sv
- orb_lane
- run_hls.sh
- run_rtl.sh
- trig_decoder
- TB_Frontend
- tb_system_top
- rbrief
- math
- tb_frontend_fixes.sv
- Penjelasan Modul Verilog FPGA VSLAM
- vslam_cfg.py
- dump_pattern_rom
- kp_fifo.sv
- decode_trig

## God Nodes (most connected - your core abstractions)
1. `2. Module catalog` - 30 edges
2. `main()` - 25 edges
3. `estimate_pose_and_triangulate()` - 22 edges
4. `parse_frame_bin()` - 21 edges
5. `run_video()` - 20 edges
6. `main()` - 18 edges
7. `distribute_oct_tree()` - 17 edges
8. `pack_matcher_job_stream()` - 16 edges
9. `pack_matcher_buffer_b()` - 15 edges
10. `scale_to_level0()` - 15 edges

## Surprising Connections (you probably didn't know these)
- `Full Post-Fix Simulation Regression` --references--> `pack_matcher_job_stream()`  [INFERRED]
  docs/integration.md → sw/host/orb_records.py
- `6. Known / Open architectural items` --references--> `estimate_pose_and_triangulate()`  [INFERRED]
  docs/integration.md → sw/host/orb_backend.py
- `Top-Level & Testbench` --references--> `fast_score()`  [INFERRED]
  docs/notes/frontend_verilog_explanation.md → hw/frontend_top/model/orb_frontend_golden.py
- `2.0 `vslam_cfg_pkg` & `vslam_cfg.py` *(Single Parameter Source)*` --references--> `load_cfg()`  [INFERRED]
  docs/integration.md → common/model/vslam_cfg.py
- `test_e_single_config_propagation()` --calls--> `load_cfg()`  [INFERRED]
  sw/host/test_backend.py → common/model/vslam_cfg.py

## Import Cycles
- 1-file cycle: `hw/matcher/rtl/orb_match_core.sv -> hw/matcher/rtl/orb_match_core.sv`
- 1-file cycle: `hw/matcher/rtl/orb_match_top.sv -> hw/matcher/rtl/orb_match_top.sv`
- 1-file cycle: `hw/matcher/rtl/orb_lane.sv -> hw/matcher/rtl/orb_lane.sv`

## Communities (77 total, 50 thin omitted)

### Community 0 - "os"
Cohesion: 0.13
Nodes (9): check_range(), dump_rbrief_lut_svh(), generate_vectors(), load_image_quantized(), rbrief(), rotate(), s9(), sample_trig_pairs() (+1 more)

### Community 1 - "tb_orb_match_sv"
Cohesion: 0.06
Nodes (25): vslam_pl_top, tb_vslam_pl_top, axil_read, axil_write, axil_write_aw_first, axil_write_w_first, run_extract_frame, tb_vslam_video (+17 more)

### Community 2 - "2. Module catalog"
Cohesion: 0.05
Nodes (39): 1. Repository layout, 2.10 `pipelined_adder_tree`, 2.11 `orient_linebuf`, 2.12 `orient_colsum`, 2.13 `orient_moments`, 2.14 `orient_quantizer`, 2.15 `orient_core`, 2.16 `kp_fifo` (+31 more)

### Community 3 - "orb_pyramid_golden.py"
Cohesion: 0.20
Nodes (10): build_pyramid(), downscale_stream(), downscale_vectorized(), dump(), load_gray(), main(), normalize(), pixel_weights() (+2 more)

### Community 4 - "orb_frontend_top"
Cohesion: 0.07
Nodes (12): orb_extractor_ip, orb_frontend_top, orb_record_writer, tb_record_writer, collect_a, write_u64_le, orb_image_pyramid, orb_input_fifo (+4 more)

### Community 5 - "orb_extractor_level"
Cohesion: 0.08
Nodes (10): orb_fast_core, orb_nms3x3, orb_window7, orb_extractor_level, orb_frontend_level, orb_gauss7, tb_orient, tb_patch (+2 more)

### Community 7 - "sim/patch_test.py"
Cohesion: 0.09
Nodes (40): cmd_gen(), cmd_plot(), cmd_sim(), draw_dial(), draw_patch(), exact_img_angle(), find_tool(), img_angle() (+32 more)

### Community 8 - "model/orientation_only.py"
Cohesion: 0.07
Nodes (12): brute_force_moments(), check_against_brute_force(), demo_blob(), hw_to_image_angle(), OrientationModule, Result, brute_force_moments(), check_against_brute_force() (+4 more)

### Community 10 - "test_backend.py"
Cohesion: 0.07
Nodes (26): _decompose_cheirality(), _eight_point_essential(), _enforce_essential(), estimate_pose_and_triangulate(), residuals(), match_descriptors(), _normalize_2d(), _rodrigues() (+18 more)

### Community 11 - "FPGA Development"
Cohesion: 0.15
Nodes (12): Advanced Techniques, AXI Protocol Compliance, Clock Domain Crossing, Debugging & Simulation, DMA Integration, FPGA Development, Latency Reduction, Modular Design & Code Organization (+4 more)

### Community 12 - "numpy"
Cohesion: 0.05
Nodes (52): build_pyramid(), build_weight_lut(), downscale_5_6(), downscale_5_6_streaming(), load_image(), main(), make_synthetic_image(), normalise() (+44 more)

### Community 13 - "VslamCihuyy: FPGA-accelerated VSLAM (SystemVerilog), integration stage"
Cohesion: 0.17
Nodes (11): Commands (PowerShell), Compact instructions, Current stage, Error checklist (apply on every integration and review), First session: build the integration map, Honesty and boundaries, Integration workflow (in order), SystemVerilog rules (+3 more)

### Community 14 - "1. `orb_pyr_scaler.v` (The Core Engine)"
Cohesion: 0.17
Nodes (11): 1. `orb_pyr_scaler.v` (The Core Engine), 2. `orb_image_pyramid.v` (The Wrapper), 3. `TBImagePyramid.v` (The Testbench), Memory Initialization, Stage 0: Coordinates, Stage 1: The Line Buffer and 2x2 Window, Stage 2 & 3: Weights and Multiply-Accumulate (MAC), Stage 4: Normalization (+3 more)

### Community 15 - "Python Golden Model (`orb_pyramid_golden.py`) - Detailed Breakdown"
Cohesion: 0.25
Nodes (7): 1. Setup and Argument Parsing, 2. Image Loading and Preprocessing, 3. The Core Scaling Function (The Modulo-6 Math), 4. Bilinear Weight Calculation and Accumulation, 5. Normalization, 6. File Export (Hex Generation), Python Golden Model (`orb_pyramid_golden.py`) - Detailed Breakdown

### Community 17 - "Panduan Alur Kerja Sistem Frontend VSLAM (Python & Verilog)"
Cohesion: 0.40
Nodes (4): Langkah 1: Menghasilkan Data Referensi (Golden Data) dengan Python, Langkah 2: Kompilasi Sistem Hardware di Verilog, Langkah 3: Menjalankan Simulasi, Panduan Alur Kerja Sistem Frontend VSLAM (Python & Verilog)

### Community 18 - "VslamCihuyy: FPGA-accelerated ORB front-end for VSLAM"
Cohesion: 0.50
Nodes (3): Layout, Rules, VslamCihuyy: FPGA-accelerated ORB front-end for VSLAM

### Community 27 - "tb_dpi.c"
Cohesion: 0.09
Nodes (37): orb_match_hls(), popcount64(), orb_pack_query0(), orb_pack_query1(), orb_pack_train(), orb_ratio_table(), orb_rot_bin(), orb_sext20() (+29 more)

### Community 52 - "orb_frontend_golden.py"
Cohesion: 0.14
Nodes (12): fast_score(), gaussian7(), load_level(), main(), nms3x3(), run_gen(), make_pattern(), angle_u16_from_quad_sec() (+4 more)

### Community 55 - "vslam_pl_golden.py"
Cohesion: 0.14
Nodes (14): angle_deg_from_u16(), angle_u16_from_quad_sec(), extract_frame_records(), _load_font(), main(), orb_match_ref_py(), orb_ratio_table(), orb_rot_bin() (+6 more)

### Community 56 - "tb_sec2_bugs.sv"
Cohesion: 0.15
Nodes (10): kp4_read, kp4_write, odd_read, odd_write, pl_read, pl_write, pl_write_aw_first, pl_write_w_first (+2 more)

### Community 57 - "ORB matcher in SystemVerilog"
Cohesion: 0.40
Nodes (4): Interfaces, ORB matcher in SystemVerilog, Results (K26, out-of-context place & route, 300 MHz) vs the HLS kernel, Where each algorithm step lives

### Community 64 - "trig_decoder"
Cohesion: 0.18
Nodes (5): rbrief_fast, rbrief_top, trig_decoder, tb_rbrief_top, tb_trig_decoder

### Community 65 - "TB_Frontend"
Cohesion: 0.50
Nodes (3): orb_stream_chk, TB_Frontend, report_level

### Community 68 - "math"
Cohesion: 0.33
Nodes (5): draw_arrow_kp(), load_font(), main(), read_hex_img(), run_plot()

### Community 69 - "tb_frontend_fixes.sv"
Cohesion: 0.29
Nodes (6): ip_read, ip_send_frame, ip_write, mat_read, mat_send_word, mat_write

### Community 72 - "Penjelasan Modul Verilog FPGA VSLAM"
Cohesion: 0.40
Nodes (4): Modul Ekstraksi Fitur (Frontend), Modul Image Pyramid, Penjelasan Modul Verilog FPGA VSLAM, Top-Level & Testbench

### Community 76 - "vslam_cfg.py"
Cohesion: 0.07
Nodes (16): load_cfg(), _main(), _parse_sv_literal(), _strip_line_comment(), verify_frontend_sync(), VslamConfig, 2.0 `vslam_cfg_pkg` & `vslam_cfg.py` *(Single Parameter Source)*, main() (+8 more)

## Knowledge Gaps
- **17 isolated node(s):** `axil_write_aw_first`, `axil_write_w_first`, `run_extract_frame`, `orb_match_pkg`, `orb_match_pkg` (+12 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 403 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **50 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `2. Module catalog` connect `2. Module catalog` to `vslam_cfg.py`?**
  _High betweenness centrality (0.047) - this node is a cross-community bridge._
- **What connects `axil_write_aw_first`, `axil_write_w_first`, `run_extract_frame` to the rest of the system?**
  _17 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `os` be split into smaller, more focused modules?**
  _Cohesion score 0.12648221343873517 - nodes in this community are weakly interconnected._
- **Why does `estimate_pose_and_triangulate()` connect `test_backend.py` to `2. Module catalog`, `numpy`?**
  _High betweenness centrality (0.037) - this node is a cross-community bridge._
- **Should `tb_orb_match_sv` be split into smaller, more focused modules?**
  _Cohesion score 0.05609756097560976 - nodes in this community are weakly interconnected._
- **Why does `load_cfg()` connect `vslam_cfg.py` to `test_backend.py`?**
  _High betweenness centrality (0.030) - this node is a cross-community bridge._
- **Should `2. Module catalog` be split into smaller, more focused modules?**
  _Cohesion score 0.05 - nodes in this community are weakly interconnected._