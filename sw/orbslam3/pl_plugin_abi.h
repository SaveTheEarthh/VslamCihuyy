// ============================================================================
// pl_plugin_abi.h
// Pure C ABI for dlopen-loaded PL accelerator plugins (CUDA GPU / CPU ref).
// Allows libORB_SLAM3.so to offload PL extraction & matching without nvcc
// inside ORB_SLAM3's CMake build and without breaking KR260 FPGA builds.
// ============================================================================
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct VslamPlHandle VslamPlHandle;

const char*    vslam_pl_name(void);
VslamPlHandle* vslam_pl_create(uint16_t width, uint16_t height);
void           vslam_pl_destroy(VslamPlHandle* h);

// tile_cfg matches EXT_REG_TILE_CFG (0x024):
//   bit[16]    = en (0 = legacy bypass, 1 = 32x32 dual-threshold orb_tile_gate)
//   bits[15:12]= max_hi (0 = lenient 32/tile, 1..15 = explicit hard cap)
//   bits[11:8] = max_lo (0..15; secondary low-threshold quota & 2*max_lo ext cap)
//   bits[7:0]  = thr_lo (secondary low FAST threshold)
int vslam_pl_extract(
    VslamPlHandle* h,
    const uint8_t* gray_u8,
    uint16_t       width,
    uint16_t       height,
    uint32_t       frame_id,
    uint64_t       timestamp_ns,
    uint8_t        thr,
    uint32_t       tile_cfg,
    uint8_t*       out_buf_a,
    uint32_t       max_buf_a_bytes,
    uint32_t*      out_rx_bytes,
    uint32_t*      out_n_records,
    uint32_t*      out_n_dropped);

int vslam_pl_match(
    VslamPlHandle*  h,
    const uint64_t* stream_u64,
    uint32_t        stream_words,
    uint32_t        n_train,
    uint32_t        n_query,
    uint32_t        th_dist,
    int             one_to_one,
    int             check_orient,
    uint32_t*       out_words_u32,
    uint32_t*       out_n_matches);

#ifdef __cplusplus
}
#endif
