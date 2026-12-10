// AUTO-GENERATED from common/rtl/vslam_cfg_pkg.sv by sw/orbslam3/gen_cfg_header.py
// DO NOT EDIT BY HAND — re-run `python3 sw/orbslam3/gen_cfg_header.py` after PL pulls.
#pragma once

#include <cstdint>

namespace vslam_cfg {

// ---- Production Image & Pyramid Frontend --------------------------------
inline constexpr int      IMG_W                 = 640;
inline constexpr int      IMG_H                 = 480;
inline constexpr int      PYR_LEVELS            = 4;
inline constexpr int      PYR_ROUND             = 1;
inline constexpr double   PYR_SCALE_FACTOR      = 1.200000;
inline constexpr uint8_t  FAST_THR              = 20;
inline constexpr int      AXIS_PIX_W            = 32;
inline constexpr int      IN_FIFO_DEPTH         = 1024;

// ---- Orientation & rBRIEF ----------------------------------------------
inline constexpr int      N_SECT                = 64;
inline constexpr int      BRIEF_BITS            = 256;
inline constexpr int      PATTERN_USE_OPENCV    = 1;
inline constexpr int      BRIEF_CMP_LT          = 1;

// ---- PL->PS Buffer-A Wire Protocol (orb_record_writer.sv) ---------------
inline constexpr int      REC_AW                = 13;
inline constexpr uint32_t MAX_RECORDS           = 1u << REC_AW;
inline constexpr uint32_t MAGIC_ORBK            = 0x4B42524Fu;
inline constexpr uint16_t FMT_VER               = 0x0001u;
inline constexpr uint32_t HEADER_BYTES          = 64u;
inline constexpr uint32_t RECORD_BYTES          = 40u;
inline constexpr uint32_t MAX_BUF_A_BYTES       = HEADER_BYTES + MAX_RECORDS * RECORD_BYTES;

// ---- PS->PL Buffer-B & Matcher (orb_match_top.sv) -----------------------
inline constexpr int      BUF_B_GRID_W          = 64;
inline constexpr int      BUF_B_GRID_H          = 48;
inline constexpr int      BUF_B_COORD_INT_BITS  = 11;
inline constexpr int      BUF_B_COORD_FRAC_BITS = 8;
inline constexpr int      BACKEND_MAX_FEATURES  = 450;
inline constexpr int      MATCH_TH_DIST         = 50;
inline constexpr int      MATCH_WIN_R           = 100;
inline constexpr int      MATCH_ONE_TO_ONE      = 1;
inline constexpr int      MATCH_CHECK_ORIENT    = 1;
inline constexpr float    MATCH_INIT_RATIO      = 0.900000f;
inline constexpr int      MATCH_LANES           = 8;
inline constexpr int      MATCH_MAX_TRAIN       = 8192;
inline constexpr int      MATCH_MAX_QUERY       = 8192;
inline constexpr int      MATCH_DIST_NONE       = 511;
inline constexpr int      MATCH_LIM_LEN         = 257;
inline constexpr int      ORIENT_HIST_BINS      = 30;

inline constexpr uint32_t MAX_BUF_B_WORDS       = MATCH_LIM_LEN + 5u * MATCH_MAX_TRAIN + 6u * MATCH_MAX_QUERY;
inline constexpr uint32_t MAX_BUF_B_BYTES       = MAX_BUF_B_WORDS * 8u;
inline constexpr uint32_t MAX_MATCH_OUT_BYTES   = MATCH_MAX_QUERY * 4u;

}  // namespace vslam_cfg
