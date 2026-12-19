// AUTO-GENERATED from common/rtl/vslam_cfg_pkg.sv by sw/orbslam3/gen_cfg_header.py
// DO NOT EDIT BY HAND — re-run `python3 sw/orbslam3/gen_cfg_header.py` after PL pulls.
#pragma once

#include <cstdint>

namespace vslam_cfg {

// ---- Production Image & Pyramid Frontend --------------------------------
constexpr int      IMG_W                 = 640;
constexpr int      IMG_H                 = 480;
constexpr int      PYR_LEVELS            = 4;
constexpr int      PYR_ROUND             = 1;
constexpr double   PYR_SCALE_FACTOR      = 1.200000;
constexpr uint8_t  FAST_THR              = 20;
constexpr int      AXIS_PIX_W            = 32;
constexpr int      IN_FIFO_DEPTH         = 1024;

// ---- Orientation & rBRIEF ----------------------------------------------
constexpr int      N_SECT                = 64;
constexpr int      BRIEF_BITS            = 256;
constexpr int      PATTERN_USE_OPENCV    = 1;
constexpr int      BRIEF_CMP_LT          = 1;

// ---- PL->PS Buffer-A Wire Protocol (orb_record_writer.sv) ---------------
constexpr int      REC_AW                = 13;
constexpr uint32_t MAX_RECORDS           = 1u << REC_AW;
constexpr uint32_t MAGIC_ORBK            = 0x4B42524Fu;
constexpr uint16_t FMT_VER               = 0x0001u;
constexpr uint32_t HEADER_BYTES          = 64u;
constexpr uint32_t RECORD_BYTES          = 40u;
constexpr uint32_t MAX_BUF_A_BYTES       = HEADER_BYTES + MAX_RECORDS * RECORD_BYTES;

// ---- PS->PL Buffer-B & Matcher (orb_match_top.sv) -----------------------
constexpr int      BUF_B_GRID_W          = 64;
constexpr int      BUF_B_GRID_H          = 48;
constexpr int      BUF_B_COORD_INT_BITS  = 11;
constexpr int      BUF_B_COORD_FRAC_BITS = 8;
constexpr int      BACKEND_MAX_FEATURES  = 450;
constexpr int      MATCH_TH_DIST         = 50;
constexpr int      MATCH_WIN_R           = 100;
constexpr int      MATCH_ONE_TO_ONE      = 1;
constexpr int      MATCH_CHECK_ORIENT    = 1;
constexpr float    MATCH_INIT_RATIO      = 0.900000f;
constexpr int      MATCH_LANES           = 8;
constexpr int      MATCH_MAX_TRAIN       = 8192;
constexpr int      MATCH_MAX_QUERY       = 8192;
constexpr int      MATCH_DIST_NONE       = 511;
constexpr int      MATCH_LIM_LEN         = 257;
constexpr int      ORIENT_HIST_BINS      = 30;

constexpr uint32_t MAX_BUF_B_WORDS       = MATCH_LIM_LEN + 5u * MATCH_MAX_TRAIN + 6u * MATCH_MAX_QUERY;
constexpr uint32_t MAX_BUF_B_BYTES       = MAX_BUF_B_WORDS * 8u;
constexpr uint32_t MAX_MATCH_OUT_BYTES   = MATCH_MAX_QUERY * 4u;

}  // namespace vslam_cfg
