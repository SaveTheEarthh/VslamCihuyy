// ============================================================================
// vslam_cfg_pkg.sv
// Single source of truth for tunable VslamCihuyy system parameters.
// Compiled first in scripts/rtl.f and run_modelsim.do, and parsed directly at
// runtime by common/model/vslam_cfg.py for golden models and sw/host backend.
// Keep each parameter as a single-line localparam declaration.
// ============================================================================
`timescale 1ns/1ps
`default_nettype none

package vslam_cfg_pkg;

    // ---- Production Image & Pyramid Frontend -------------------------------
    localparam int  IMG_W            = 640;
    localparam int  IMG_H            = 480;
    localparam int  PYR_LEVELS       = 4;     // RTL pyramid currently fixed to 4 levels L0..L3
    localparam int  PYR_ROUND        = 1;     // 1 = round-half-up, 0 = floor
    localparam real PYR_SCALE_FACTOR = 1.2;
    localparam int  FAST_THR         = 20;    // Q8.0 default FAST-16 corner threshold
    localparam int  PIX_W            = 8;     // Grayscale pixel bit width (Q8.0)
    localparam int  NMS_BORDER       = 3;     // 7x7 window half-border trimmed by FAST/Gauss/NMS
    localparam int  ENABLE_EXTRACTOR = 1;
    localparam int  AXIS_PIX_W       = 32;    // Input DMA AXI4-Stream data width (bits)
    localparam int  IN_FIFO_DEPTH    = 1024;  // Input FIFO depth in AXIS beats

    // ---- Orientation, rBRIEF & Internal FIFOs ------------------------------
    localparam int  N_SECT           = 64;    // Must match trig_decoder.sv & orient_tan_table.svh
    localparam int  PATCH_WIN        = 37;    // Orientation / rBRIEF patch width & height
    localparam int  PATCH_HALF       = 18;    // (PATCH_WIN - 1) / 2 patch radius
    localparam int  ORIENT_TAN_FRAC  = 8;     // Fractional bits in orient_tan_table.svh
    localparam int  BRIEF_BITS       = 256;   // rBRIEF descriptor bit length
    localparam int  BRIEF_PIX_W      = 6;     // Quantized patch intensity bits for rBRIEF (g_pixel[7:2])
    localparam int  BRIEF_SCALE_BITS = 7;     // rBRIEF trig cos/sin scale bits (2^7 = 128)
    localparam int  KP_FIFO_AW       = 10;    // 1024-entry per-level keypoint FIFO
    localparam int  OUT_FIFO_AW      = 6;     // 64-deep per-level arbiter output FIFO
    localparam      PATTERN_FILE     = "vectors/pattern_rom.hex"; // Untyped string localparam for $readmemh
    localparam int  PATTERN_SEED     = 42;
    localparam int  PATTERN_USE_OPENCV = 1;   // 1 = official OpenCV bit_pattern_31_, 0 = seeded random (PATTERN_SEED)
    localparam int  BRIEF_CMP_LT     = 1;   // 1 = OpenCV polarity (pix_a < pix_b), 0 = legacy (pix_a > pix_b)

    // ---- PL-to-PS Record Writer (Buffer-A Wire Protocol) -------------------
    localparam int          REC_AW       = 13;    // 8192-record frame capacity (matches MATCH_MAX_TRAIN/QUERY)
    localparam logic [31:0] MAGIC_ORBK   = 32'h4B42_524F;
    localparam logic [15:0] FMT_VER      = 16'h0001;
    localparam int          HEADER_BYTES = 64;
    localparam int          RECORD_BYTES = 40;

    // ---- PS-to-PL Matcher (Buffer-B) & PS Backend --------------------------
    localparam int  BUF_B_GRID_W          = 64;
    localparam int  BUF_B_GRID_H          = 48;
    localparam int  BUF_B_COORD_INT_BITS  = 11;    // signed Q11.8: 1 sign + 11 int + 8 frac = 20b (orb_match_top)
    localparam int  BUF_B_COORD_FRAC_BITS = 8;
    localparam int  BACKEND_MAX_FEATURES  = 450;
    localparam int  MATCH_MAX_DIST        = 64;
    localparam real MATCH_RATIO           = 0.8;
    localparam int  ORIENT_HIST_BINS      = 30;
    localparam int  RANSAC_ITERS          = 600;
    localparam real RANSAC_THRESH_PX      = 1.5;
    localparam int  UNDISTORT_ITERS       = 8;
    localparam int  MATCH_TH_DIST         = 50;    // PL orb_match_top default TH_LOW
    localparam int  MATCH_WIN_R           = 100;   // SearchForInitialization window radius (px)
    localparam int  MATCH_ONE_TO_ONE      = 1;     // PL orb_match_top unique match flag
    localparam int  MATCH_CHECK_ORIENT    = 1;     // PL orb_match_top 30-bin orientation flag
    localparam real MATCH_INIT_RATIO      = 0.9;   // SearchForInitialization Lowe ratio table
    localparam int  MATCH_LANES           = 8;     // PL orb_match_top parallel compare lanes
    localparam int  MATCH_MAX_TRAIN       = 8192;  // PL matcher max train keypoints
    localparam int  MATCH_MAX_QUERY       = 8192;  // PL matcher max query keypoints
    localparam int  MATCH_DIST_W          = 9;     // PL matcher Hamming distance bit width
    localparam int  MATCH_DIST_NONE       = 511;   // PL matcher sentinel "no candidate" distance
    localparam int  MATCH_LIM_LEN         = 257;   // PL matcher ratio LUT length

    // ---- Fast Simulation Defaults (tb_system_top / tb_record_writer) -------
    localparam int  SIM_IMG_W        = 144;
    localparam int  SIM_IMG_H        = 108;
    localparam int  PL_SIM_IMG_W     = 104;
    localparam int  PL_SIM_IMG_H     = 84;
    localparam int  UNIT_TB_IMG_W    = 480;   // Leaf pyramid/frontend unit TB width
    localparam int  UNIT_TB_IMG_H    = 640;   // Leaf pyramid/frontend unit TB height
    localparam int  RBRIEF_N_TESTS   = 100;   // Leaf rBRIEF unit TB test count
    localparam int  MATCH_SV_MAX_Q   = 200;   // EuRoC SV matcher TB query subset size
    localparam int  SIM_MAX_FEAT     = 1024;
    localparam int  SIM_TIMEOUT_CYC  = 200000;

endpackage

`default_nettype wire
