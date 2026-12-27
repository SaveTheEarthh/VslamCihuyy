// ============================================================================
// cuda_pl_plugin.cu
// Bit-exact NVIDIA CUDA GPU PL plugin implementing pl_plugin_abi.h for
// Stage 2 ORB_SLAM3 on Google Colab (or any Linux machine with CUDA GPU).
//
// Compile:
//   nvcc -O3 -std=c++17 -shared -Xcompiler -fPIC cuda_pl_plugin.cu -o libvslam_cuda_pl.so
// ============================================================================
#include "pl_plugin_abi.h"
#include "vslam_cfg_gen.hpp"
#include "vslam_pl_luts_gen.hpp"

#include <cuda_runtime.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

// Small LUTs fit comfortably in 64 KB __constant__ memory (< 300 B total).
// Large rBRIEF LUTs (4 * 64 * 256 = 64 KB) live in read-only global memory (__ldg).
__constant__ int8_t   c_fast_dx[16];
__constant__ int8_t   c_fast_dy[16];
__constant__ int32_t  c_gauss_k[7];
__constant__ int32_t  c_tan_consts[vslam_pl_luts::ORIENT_N_CMP];
__constant__ uint16_t c_ang_u16[vslam_pl_luts::RBRIEF_N_SECT];

#define CUDA_OK(expr)                                                          \
    do {                                                                       \
        cudaError_t _err = (expr);                                             \
        if (_err != cudaSuccess) {                                             \
            std::fprintf(stderr, "[cuda_pl_plugin] %s:%d: %s\n",               \
                         __FILE__, __LINE__, cudaGetErrorString(_err));        \
            return -10;                                                        \
        }                                                                      \
    } while (0)

inline void writeLe32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

inline void writeLe64(uint8_t* p, uint64_t v) {
    writeLe32(p, static_cast<uint32_t>(v & 0xFFFFFFFFULL));
    writeLe32(p + 4, static_cast<uint32_t>((v >> 32) & 0xFFFFFFFFULL));
}

inline int32_t sext20(uint64_t v) {
    const uint32_t u = static_cast<uint32_t>(v & 0xFFFFFULL);
    return static_cast<int32_t>((u ^ 0x80000u) - 0x80000u);
}

inline int32_t orbRotBin(uint16_t a1, uint16_t a2) {
    const uint32_t rot16 = static_cast<uint32_t>(static_cast<uint16_t>(a1 - a2));
    return static_cast<int32_t>(((rot16 * 12u) + 32768u) >> 16);
}

// ----------------------------------------------------------------------------
// Extractor CUDA Kernels
// ----------------------------------------------------------------------------
__global__ void k_u8_to_i32(const uint8_t* __restrict__ src, int32_t* __restrict__ dst, int n) {
    const int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx < n) {
        dst[idx] = static_cast<int32_t>(src[idx]);
    }
}

__global__ void k_pyr_downscale(
    const int32_t* __restrict__ prev, int prev_w,
    int32_t* __restrict__ out, int out_w, int out_h,
    const int32_t* __restrict__ xs, const int32_t* __restrict__ ys,
    int round_mode)
{
    const int ox = blockIdx.x * blockDim.x + threadIdx.x;
    const int oy = blockIdx.y * blockDim.y + threadIdx.y;
    if (ox >= out_w || oy >= out_h) return;

    const int sx = xs[ox];
    const int sy = ys[oy];
    const int wx1 = sx % 6;
    const int wy1 = sy % 6;
    const int wx0 = 5 - wx1;
    const int wy0 = 5 - wy1;

    const int base0 = sy * prev_w + sx;
    const int base1 = base0 + prev_w;
    const int32_t acc =
        wx0 * wy0 * prev[base0] + wx1 * wy0 * prev[base0 + 1] +
        wx0 * wy1 * prev[base1] + wx1 * wy1 * prev[base1 + 1];
    out[oy * out_w + ox] = round_mode ? ((acc + 12) / 25) : (acc / 25);
}

__global__ void k_gauss7_h(
    const int32_t* __restrict__ im, int W, int H,
    int32_t* __restrict__ gh, int Gw)
{
    const int c = blockIdx.x * blockDim.x + threadIdx.x;
    const int r = blockIdx.y * blockDim.y + threadIdx.y;
    if (c >= Gw || r >= H) return;

    const int32_t* row = im + r * W + c;
    int32_t acc = 0;
    #pragma unroll
    for (int k = 0; k < 7; ++k) {
        acc += c_gauss_k[k] * row[k];
    }
    gh[r * Gw + c] = acc;
}

__global__ void k_gauss7_v(
    const int32_t* __restrict__ gh, int Gw,
    int32_t* __restrict__ g, int Gh)
{
    const int c = blockIdx.x * blockDim.x + threadIdx.x;
    const int r = blockIdx.y * blockDim.y + threadIdx.y;
    if (c >= Gw || r >= Gh) return;

    int32_t acc = 0;
    #pragma unroll
    for (int k = 0; k < 7; ++k) {
        acc += c_gauss_k[k] * gh[(r + k) * Gw + c];
    }
    g[r * Gw + c] = acc >> 12;
}

__global__ void k_fast16_sad(
    const int32_t* __restrict__ im, int W,
    int32_t* __restrict__ score, int Gw, int Gh,
    int thr, int dual_en, int thr_lo)
{
    const int gx = blockIdx.x * blockDim.x + threadIdx.x;
    const int gy = blockIdx.y * blockDim.y + threadIdx.y;
    if (gx >= Gw || gy >= Gh) return;

    const int ix = gx + 3;
    const int iy = gy + 3;
    const int32_t p = im[iy * W + ix];
    uint32_t bri_hi = 0u, dar_hi = 0u;
    uint32_t bri_lo = 0u, dar_lo = 0u;
    int32_t sad = 0;
    #pragma unroll
    for (int k = 0; k < 16; ++k) {
        const int rx = ix + static_cast<int>(c_fast_dx[k]);
        const int ry = iy + static_cast<int>(c_fast_dy[k]);
        const int32_t rv = im[ry * W + rx];
        if (rv > p + thr) bri_hi |= (1u << k);
        if (p > rv + thr) dar_hi |= (1u << k);
        if (dual_en) {
            if (rv > p + thr_lo) bri_lo |= (1u << k);
            if (p > rv + thr_lo) dar_lo |= (1u << k);
        }
        sad += (rv >= p) ? (rv - p) : (p - rv);
    }
    const uint32_t bh2 = bri_hi | (bri_hi << 16);
    const uint32_t dh2 = dar_hi | (dar_hi << 16);
    bool corner_hi = false;
    #pragma unroll
    for (int j = 0; j < 16; ++j) {
        if (((bh2 >> j) & 0x1FFu) == 0x1FFu || ((dh2 >> j) & 0x1FFu) == 0x1FFu) {
            corner_hi = true;
        }
    }
    bool corner_lo = false;
    if (dual_en && !corner_hi) {
        const uint32_t bl2 = bri_lo | (bri_lo << 16);
        const uint32_t dl2 = dar_lo | (dar_lo << 16);
        #pragma unroll
        for (int j = 0; j < 16; ++j) {
            if (((bl2 >> j) & 0x1FFu) == 0x1FFu || ((dl2 >> j) & 0x1FFu) == 0x1FFu) {
                corner_lo = true;
            }
        }
    }
    const bool corner = corner_hi || (dual_en && corner_lo);
    // 13-bit NMS key {is_hi, score[11:0]} matching orb_nms3x3.sv:61
    const int32_t sc12 = (corner ? sad : 0) & 0xFFF;
    score[gy * Gw + gx] = (sc12 != 0) ? ((corner_hi ? (1 << 12) : 0) | sc12) : 0;
}

__global__ void k_nms3x3(
    const int32_t* __restrict__ score, int Gw, int Gh, int half,
    uint8_t* __restrict__ kp_mask)
{
    const int gx = blockIdx.x * blockDim.x + threadIdx.x;
    const int gy = blockIdx.y * blockDim.y + threadIdx.y;
    if (gx >= Gw || gy >= Gh) return;

    uint8_t is_kp = 0;
    if (gx >= half && gx <= Gw - 1 - half && gy >= half && gy <= Gh - 1 - half) {
        const int idx = gy * Gw + gx;
        const int32_t ent = score[idx];
        if ((ent & 0xFFF) > 0) {
            const int32_t ul = score[idx - Gw - 1];
            const int32_t u  = score[idx - Gw];
            const int32_t ur = score[idx - Gw + 1];
            const int32_t l  = score[idx - 1];
            const int32_t r  = score[idx + 1];
            const int32_t dl = score[idx + Gw - 1];
            const int32_t d  = score[idx + Gw];
            const int32_t dr = score[idx + Gw + 1];
            if (ent > ul && ent > u && ent > ur && ent > l &&
                ent >= r && ent >= dl && ent >= d && ent >= dr) {
                is_kp = 1;
            }
        }
    }
    kp_mask[gy * Gw + gx] = is_kp;
}

// 1 thread per independent 32x32 tile; scans in exact raster order matching orb_tile_gate.sv
__global__ void k_tile_gate(
    const int32_t* __restrict__ score,
    uint8_t*       __restrict__ kp_mask,
    int W, int H, int Gw, int half,
    int eff_max_hi, int max_lo)
{
    const int n_tiles_x = (W + 31) >> 5;
    const int n_tiles_y = (H + 31) >> 5;
    const int tx = blockIdx.x * blockDim.x + threadIdx.x;
    const int ty = blockIdx.y * blockDim.y + threadIdx.y;
    if (tx >= n_tiles_x || ty >= n_tiles_y) return;

    const int border = half + 3;
    const int max_x = W - 1 - border;
    const int max_y = H - 1 - border;
    const int lx0 = ((tx << 5) > border) ? (tx << 5) : border;
    const int ly0 = ((ty << 5) > border) ? (ty << 5) : border;
    const int lx1 = (((tx << 5) + 31) < max_x) ? ((tx << 5) + 31) : max_x;
    const int ly1 = (((ty << 5) + 31) < max_y) ? ((ty << 5) + 31) : max_y;
    if (lx0 > lx1 || ly0 > ly1) return;

    const int lo_cap_ext = max_lo << 1;
    int hi_cnt = 0;
    int lo_cnt = 0;
    uint8_t lo_best = 0u;

    for (int ly = ly0; ly <= ly1; ++ly) {
        const int gy = ly - 3;
        const int row_base = gy * Gw;
        for (int lx = lx0; lx <= lx1; ++lx) {
            const int gx = lx - 3;
            const int idx = row_base + gx;
            if (!kp_mask[idx]) continue;

            const int32_t ent = score[idx];
            const bool is_hi = ((ent >> 12) & 1) != 0;
            const uint8_t sc8 = static_cast<uint8_t>((ent >> 4) & 0xFF);
            if (is_hi) {
                if (hi_cnt < eff_max_hi) {
                    ++hi_cnt;
                } else {
                    kp_mask[idx] = 0;
                }
            } else {
                if (hi_cnt < max_lo &&
                    (lo_cnt < max_lo || (sc8 > lo_best && lo_cnt < lo_cap_ext))) {
                    ++lo_cnt;
                    if (sc8 > lo_best) lo_best = sc8;
                } else {
                    kp_mask[idx] = 0;
                }
            }
        }
    }
}

__global__ void k_row_count(const uint8_t* __restrict__ kp_mask, int Gw, int Gh, int32_t* __restrict__ row_cnt) {
    const int gy = blockIdx.x * blockDim.x + threadIdx.x;
    if (gy >= Gh) return;
    const uint8_t* row = kp_mask + gy * Gw;
    int32_t cnt = 0;
    for (int gx = 0; gx < Gw; ++gx) {
        cnt += row[gx];
    }
    row_cnt[gy] = cnt;
}

__global__ void k_row_scatter(
    const uint8_t* __restrict__ kp_mask, int Gw, int Gh,
    const int32_t* __restrict__ row_off,
    int16_t* __restrict__ kp_gx, int16_t* __restrict__ kp_gy)
{
    const int gy = blockIdx.x * blockDim.x + threadIdx.x;
    if (gy >= Gh) return;
    const uint8_t* row = kp_mask + gy * Gw;
    int32_t pos = row_off[gy];
    for (int gx = 0; gx < Gw; ++gx) {
        if (row[gx]) {
            kp_gx[pos] = static_cast<int16_t>(gx);
            kp_gy[pos] = static_cast<int16_t>(gy);
            ++pos;
        }
    }
}

__global__ void k_orient_rbrief(
    const int32_t* __restrict__ g, int Gw,
    const int32_t* __restrict__ score,
    const int16_t* __restrict__ kp_gx, const int16_t* __restrict__ kp_gy,
    int k_count, int lvl, int half,
    const int8_t* __restrict__ d_dx_a, const int8_t* __restrict__ d_dy_a,
    const int8_t* __restrict__ d_dx_b, const int8_t* __restrict__ d_dy_b,
    int cmp_lt,
    uint8_t* __restrict__ out_recs)
{
    const int k = blockIdx.x * blockDim.x + threadIdx.x;
    if (k >= k_count) return;

    const int gx = static_cast<int>(kp_gx[k]);
    const int gy = static_cast<int>(kp_gy[k]);
    const int32_t sc = score[gy * Gw + gx] & 0xFFF;

    // 37x37 IC_Angle moments (x-mirrored hardware frame: m10 = sum(-dx * p), m01 = sum(dy * p))
    int64_t m10 = 0;
    int64_t m01 = 0;
    for (int dy = -half; dy <= half; ++dy) {
        const int32_t* grow = g + (gy + dy) * Gw + gx;
        int64_t row_sum = 0;
        for (int dx = -half; dx <= half; ++dx) {
            const int64_t pv = grow[dx];
            row_sum += pv;
            m10 += static_cast<int64_t>(-dx) * pv;
        }
        m01 += static_cast<int64_t>(dy) * row_sum;
    }

    int quad = 0;
    if (m01 >= 0) quad = (m10 >= 0) ? 0 : 1;
    else          quad = (m10 >= 0) ? 3 : 2;

    const uint64_t a10 = static_cast<uint64_t>(m10 >= 0 ? m10 : -m10);
    const uint64_t a01 = static_cast<uint64_t>(m01 >= 0 ? m01 : -m01);
    const uint64_t rhs = a01 << vslam_pl_luts::ORIENT_FRAC_BITS;
    int sector = vslam_pl_luts::ORIENT_NQ - 1;
    #pragma unroll
    for (int c = 0; c < vslam_pl_luts::ORIENT_N_CMP; ++c) {
        if (a10 * static_cast<uint64_t>(c_tan_consts[c]) > rhs) {
            sector = (c < vslam_pl_luts::ORIENT_NQ) ? c : (vslam_pl_luts::ORIENT_NQ - 1);
            break;
        }
    }
    const int ang_idx = (quad << 4) | sector;
    const int lut_base = ang_idx * vslam_pl_luts::RBRIEF_N_BITS;

    uint64_t desc_w[4] = {0ULL, 0ULL, 0ULL, 0ULL};
    for (int b = 0; b < vslam_pl_luts::RBRIEF_N_BITS; ++b) {
        const int ax = gx + static_cast<int>(__ldg(&d_dx_a[lut_base + b]));
        const int ay = gy + static_cast<int>(__ldg(&d_dy_a[lut_base + b]));
        const int bx = gx + static_cast<int>(__ldg(&d_dx_b[lut_base + b]));
        const int by = gy + static_cast<int>(__ldg(&d_dy_b[lut_base + b]));
        const int32_t va = g[ay * Gw + ax] >> 2;
        const int32_t vb = g[by * Gw + bx] >> 2;
        const bool bit = cmp_lt ? (va < vb) : (va > vb);
        if (bit) {
            desc_w[b >> 6] |= (1ULL << (b & 63));
        }
    }

    const uint32_t lx = static_cast<uint32_t>(gx + 3);
    const uint32_t ly = static_cast<uint32_t>(gy + 3);
    const uint16_t ang16 = c_ang_u16[ang_idx];
    const uint64_t w4 =
        (static_cast<uint64_t>(lx) & 0xFFFULL)
        | ((static_cast<uint64_t>(ly) & 0xFFFULL) << 12)
        | ((static_cast<uint64_t>(lvl) & 0x3ULL) << 24)
        | (1ULL << 27)
        | ((static_cast<uint64_t>(sc) & 0xFFFULL) << 28)
        | (static_cast<uint64_t>(ang16) << 44);

    uint64_t* dst = reinterpret_cast<uint64_t*>(out_recs + static_cast<size_t>(k) * vslam_cfg::RECORD_BYTES);
    dst[0] = desc_w[0];
    dst[1] = desc_w[1];
    dst[2] = desc_w[2];
    dst[3] = desc_w[3];
    dst[4] = w4;
}

// ----------------------------------------------------------------------------
// Matcher CUDA Kernels
// ----------------------------------------------------------------------------
__global__ void k_match_masked_hamming(
    const uint64_t* __restrict__ t_desc,
    const int32_t*  __restrict__ t_x,
    const int32_t*  __restrict__ t_y,
    const uint8_t*  __restrict__ t_lvl,
    const uint8_t*  __restrict__ t_valid,
    uint32_t                     n_train,
    const uint64_t* __restrict__ q_desc,
    const int32_t*  __restrict__ q_x,
    const int32_t*  __restrict__ q_y,
    const int32_t*  __restrict__ q_r,
    const uint32_t* __restrict__ q_lo,
    const uint32_t* __restrict__ q_hi,
    const uint8_t*  __restrict__ q_min_lvl,
    const uint8_t*  __restrict__ q_max_lvl,
    const uint8_t*  __restrict__ q_use_win,
    const uint8_t*  __restrict__ q_valid,
    uint32_t                     n_query,
    int16_t*        __restrict__ dists_out,
    int16_t                      dist_none)
{
    const uint32_t j = blockIdx.x * blockDim.x + threadIdx.x;
    const uint32_t i = blockIdx.y * blockDim.y + threadIdx.y;
    if (j >= n_train || i >= n_query) return;

    int16_t d_out = dist_none;
    if (q_valid[i] && t_valid[j] && j >= q_lo[i] && j < q_hi[i]) {
        const uint8_t tlvl = t_lvl[j];
        if (tlvl >= q_min_lvl[i] && tlvl <= q_max_lvl[i]) {
            bool ok = true;
            if (q_use_win[i]) {
                const int32_t dx = t_x[j] - q_x[i];
                const int32_t dy = t_y[j] - q_y[i];
                const int32_t qr = q_r[i];
                ok = (dx > -qr && dx < qr && dy > -qr && dy < qr);
            }
            if (ok) {
                const uint64_t* qb = q_desc + 4u * i;
                const uint64_t* tb = t_desc + 4u * j;
                const int d =
                    __popcll(qb[0] ^ tb[0]) +
                    __popcll(qb[1] ^ tb[1]) +
                    __popcll(qb[2] ^ tb[2]) +
                    __popcll(qb[3] ^ tb[3]);
                d_out = static_cast<int16_t>(d);
            }
        }
    }
    dists_out[static_cast<size_t>(i) * n_train + j] = d_out;
}

__device__ inline void merge_top2(uint32_t& a1, uint32_t& a2, uint32_t b1, uint32_t b2) {
    uint32_t vals[4] = {a1, a2, b1, b2};
    // Simple 4-element network for smallest 2 unique keys
    if (vals[0] > vals[1]) { uint32_t t = vals[0]; vals[0] = vals[1]; vals[1] = t; }
    if (vals[2] > vals[3]) { uint32_t t = vals[2]; vals[2] = vals[3]; vals[3] = t; }
    if (vals[0] > vals[2]) { uint32_t t = vals[0]; vals[0] = vals[2]; vals[2] = t; }
    if (vals[1] > vals[3]) { uint32_t t = vals[1]; vals[1] = vals[3]; vals[3] = t; }
    if (vals[1] > vals[2]) { uint32_t t = vals[1]; vals[1] = vals[2]; vals[2] = t; }
    a1 = vals[0];
    a2 = vals[1];
}

__global__ void k_match_top2(
    const int16_t* __restrict__ dists,
    uint32_t                    n_train,
    uint32_t                    n_query,
    int16_t                     dist_none,
    uint32_t*      __restrict__ out_top2)
{
    const uint32_t i = blockIdx.x;
    if (i >= n_query) return;

    const uint32_t inf_key = (static_cast<uint32_t>(dist_none) << 16) | 0xFFFFu;
    uint32_t k1 = inf_key;
    uint32_t k2 = inf_key;
    const int16_t* row = dists + static_cast<size_t>(i) * n_train;

    for (uint32_t j = threadIdx.x; j < n_train; j += blockDim.x) {
        const uint32_t d = static_cast<uint32_t>(row[j]);
        const uint32_t key = (d << 16) | (j & 0xFFFFu);
        if (key < k1) {
            k2 = k1;
            k1 = key;
        } else if (key < k2) {
            k2 = key;
        }
    }

    __shared__ uint32_t s_k1[256];
    __shared__ uint32_t s_k2[256];
    s_k1[threadIdx.x] = k1;
    s_k2[threadIdx.x] = k2;
    __syncthreads();

    for (uint32_t stride = blockDim.x >> 1; stride > 0; stride >>= 1) {
        if (threadIdx.x < stride) {
            merge_top2(s_k1[threadIdx.x], s_k2[threadIdx.x],
                       s_k1[threadIdx.x + stride], s_k2[threadIdx.x + stride]);
        }
        __syncthreads();
    }

    if (threadIdx.x == 0) {
        out_top2[2u * i + 0u] = s_k1[0];
        out_top2[2u * i + 1u] = s_k2[0];
    }
}

struct PyrLvlDev {
    int      w = 0;
    int      h = 0;
    int32_t* d_xs = nullptr;
    int32_t* d_ys = nullptr;
};

}  // namespace

struct VslamPlHandle {
    uint16_t width  = 0;
    uint16_t height = 0;

    // LUTs in read-only global device memory
    int8_t*  d_dx_a = nullptr;
    int8_t*  d_dy_a = nullptr;
    int8_t*  d_dx_b = nullptr;
    int8_t*  d_dy_b = nullptr;

    // Extractor resident buffers
    PyrLvlDev levels[vslam_cfg::PYR_LEVELS];
    uint8_t*  d_in_u8   = nullptr;
    int32_t*  d_pyr[vslam_cfg::PYR_LEVELS] = {};
    int32_t*  d_gh      = nullptr;
    int32_t*  d_g       = nullptr;
    int32_t*  d_score   = nullptr;
    uint8_t*  d_kp_mask = nullptr;
    int32_t*  d_row_cnt = nullptr;
    int32_t*  d_row_off = nullptr;
    int16_t*  d_kp_gx   = nullptr;
    int16_t*  d_kp_gy   = nullptr;
    uint8_t*  d_rec_buf = nullptr;

    // Matcher lazily grown device buffers
    size_t    cap_train = 0;
    size_t    cap_query = 0;
    size_t    cap_dists = 0;
    uint64_t* d_t_desc  = nullptr;
    int32_t*  d_t_x     = nullptr;
    int32_t*  d_t_y     = nullptr;
    uint8_t*  d_t_lvl   = nullptr;
    uint8_t*  d_t_valid = nullptr;
    uint64_t* d_q_desc  = nullptr;
    int32_t*  d_q_x     = nullptr;
    int32_t*  d_q_y     = nullptr;
    int32_t*  d_q_r     = nullptr;
    uint32_t* d_q_lo    = nullptr;
    uint32_t* d_q_hi    = nullptr;
    uint8_t*  d_q_minl  = nullptr;
    uint8_t*  d_q_maxl  = nullptr;
    uint8_t*  d_q_usew  = nullptr;
    uint8_t*  d_q_valid = nullptr;
    int16_t*  d_dists   = nullptr;
    uint32_t* d_top2    = nullptr;
};

static int ensure_matcher_caps(VslamPlHandle* h, size_t nt, size_t nq) {
    if (nt > h->cap_train) {
        cudaFree(h->d_t_desc); cudaFree(h->d_t_x); cudaFree(h->d_t_y);
        cudaFree(h->d_t_lvl); cudaFree(h->d_t_valid);
        CUDA_OK(cudaMalloc(&h->d_t_desc, 4u * nt * sizeof(uint64_t)));
        CUDA_OK(cudaMalloc(&h->d_t_x, nt * sizeof(int32_t)));
        CUDA_OK(cudaMalloc(&h->d_t_y, nt * sizeof(int32_t)));
        CUDA_OK(cudaMalloc(&h->d_t_lvl, nt * sizeof(uint8_t)));
        CUDA_OK(cudaMalloc(&h->d_t_valid, nt * sizeof(uint8_t)));
        h->cap_train = nt;
    }
    if (nq > h->cap_query) {
        cudaFree(h->d_q_desc); cudaFree(h->d_q_x); cudaFree(h->d_q_y); cudaFree(h->d_q_r);
        cudaFree(h->d_q_lo); cudaFree(h->d_q_hi); cudaFree(h->d_q_minl); cudaFree(h->d_q_maxl);
        cudaFree(h->d_q_usew); cudaFree(h->d_q_valid); cudaFree(h->d_top2);
        CUDA_OK(cudaMalloc(&h->d_q_desc, 4u * nq * sizeof(uint64_t)));
        CUDA_OK(cudaMalloc(&h->d_q_x, nq * sizeof(int32_t)));
        CUDA_OK(cudaMalloc(&h->d_q_y, nq * sizeof(int32_t)));
        CUDA_OK(cudaMalloc(&h->d_q_r, nq * sizeof(int32_t)));
        CUDA_OK(cudaMalloc(&h->d_q_lo, nq * sizeof(uint32_t)));
        CUDA_OK(cudaMalloc(&h->d_q_hi, nq * sizeof(uint32_t)));
        CUDA_OK(cudaMalloc(&h->d_q_minl, nq * sizeof(uint8_t)));
        CUDA_OK(cudaMalloc(&h->d_q_maxl, nq * sizeof(uint8_t)));
        CUDA_OK(cudaMalloc(&h->d_q_usew, nq * sizeof(uint8_t)));
        CUDA_OK(cudaMalloc(&h->d_q_valid, nq * sizeof(uint8_t)));
        CUDA_OK(cudaMalloc(&h->d_top2, 2u * nq * sizeof(uint32_t)));
        h->cap_query = nq;
    }
    const size_t need_d = nt * nq;
    if (need_d > h->cap_dists) {
        cudaFree(h->d_dists);
        CUDA_OK(cudaMalloc(&h->d_dists, need_d * sizeof(int16_t)));
        h->cap_dists = need_d;
    }
    return 0;
}

extern "C" {

const char* vslam_pl_name(void) {
    return "cuda-gpu-pl";
}

VslamPlHandle* vslam_pl_create(uint16_t width, uint16_t height) {
    if (width < 64 || height < 64) {
        return nullptr;
    }
    int dev_cnt = 0;
    if (cudaGetDeviceCount(&dev_cnt) != cudaSuccess || dev_cnt <= 0) {
        std::fprintf(stderr, "[cuda_pl_plugin] No CUDA GPU detected\n");
        return nullptr;
    }

    auto* h = new VslamPlHandle();
    h->width = width;
    h->height = height;

    // Upload constant LUTs (< 300 B)
    cudaMemcpyToSymbol(c_fast_dx, vslam_pl_luts::FAST_RING_DX, sizeof(vslam_pl_luts::FAST_RING_DX));
    cudaMemcpyToSymbol(c_fast_dy, vslam_pl_luts::FAST_RING_DY, sizeof(vslam_pl_luts::FAST_RING_DY));
    cudaMemcpyToSymbol(c_gauss_k, vslam_pl_luts::GAUSS_KERNEL, sizeof(vslam_pl_luts::GAUSS_KERNEL));
    cudaMemcpyToSymbol(c_tan_consts, vslam_pl_luts::ORIENT_TAN_CONSTS, sizeof(vslam_pl_luts::ORIENT_TAN_CONSTS));
    cudaMemcpyToSymbol(c_ang_u16, vslam_pl_luts::ANGLE_U16_LUT, sizeof(vslam_pl_luts::ANGLE_U16_LUT));

    const size_t lut_bytes =
        static_cast<size_t>(vslam_pl_luts::RBRIEF_N_SECT) * vslam_pl_luts::RBRIEF_N_BITS;
    if (cudaMalloc(&h->d_dx_a, lut_bytes) != cudaSuccess ||
        cudaMalloc(&h->d_dy_a, lut_bytes) != cudaSuccess ||
        cudaMalloc(&h->d_dx_b, lut_bytes) != cudaSuccess ||
        cudaMalloc(&h->d_dy_b, lut_bytes) != cudaSuccess) {
        vslam_pl_destroy(h);
        return nullptr;
    }
    cudaMemcpy(h->d_dx_a, vslam_pl_luts::RBRIEF_DX_A, lut_bytes, cudaMemcpyHostToDevice);
    cudaMemcpy(h->d_dy_a, vslam_pl_luts::RBRIEF_DY_A, lut_bytes, cudaMemcpyHostToDevice);
    cudaMemcpy(h->d_dx_b, vslam_pl_luts::RBRIEF_DX_B, lut_bytes, cudaMemcpyHostToDevice);
    cudaMemcpy(h->d_dy_b, vslam_pl_luts::RBRIEF_DY_B, lut_bytes, cudaMemcpyHostToDevice);

    int cur_w = static_cast<int>(width);
    int cur_h = static_cast<int>(height);
    for (int lvl = 0; lvl < vslam_cfg::PYR_LEVELS; ++lvl) {
        if (lvl > 0) {
            std::vector<int32_t> xs, ys;
            for (int x = 0; x < cur_w - 1; ++x) if (x % 6 != 5) xs.push_back(x);
            for (int y = 0; y < cur_h - 1; ++y) if (y % 6 != 5) ys.push_back(y);
            cur_w = static_cast<int>(xs.size());
            cur_h = static_cast<int>(ys.size());
            cudaMalloc(&h->levels[lvl].d_xs, xs.size() * sizeof(int32_t));
            cudaMalloc(&h->levels[lvl].d_ys, ys.size() * sizeof(int32_t));
            cudaMemcpy(h->levels[lvl].d_xs, xs.data(), xs.size() * sizeof(int32_t), cudaMemcpyHostToDevice);
            cudaMemcpy(h->levels[lvl].d_ys, ys.data(), ys.size() * sizeof(int32_t), cudaMemcpyHostToDevice);
        }
        h->levels[lvl].w = cur_w;
        h->levels[lvl].h = cur_h;
        cudaMalloc(&h->d_pyr[lvl], static_cast<size_t>(cur_w) * cur_h * sizeof(int32_t));
    }

    const size_t max_px = static_cast<size_t>(width) * height;
    cudaMalloc(&h->d_in_u8, max_px);
    cudaMalloc(&h->d_gh, max_px * sizeof(int32_t));
    cudaMalloc(&h->d_g, max_px * sizeof(int32_t));
    cudaMalloc(&h->d_score, max_px * sizeof(int32_t));
    cudaMalloc(&h->d_kp_mask, max_px);
    cudaMalloc(&h->d_row_cnt, static_cast<size_t>(height) * sizeof(int32_t));
    cudaMalloc(&h->d_row_off, static_cast<size_t>(height) * sizeof(int32_t));
    cudaMalloc(&h->d_kp_gx, max_px * sizeof(int16_t));
    cudaMalloc(&h->d_kp_gy, max_px * sizeof(int16_t));
    cudaMalloc(&h->d_rec_buf, static_cast<size_t>(vslam_cfg::MAX_RECORDS) * vslam_cfg::RECORD_BYTES);
    return h;
}

void vslam_pl_destroy(VslamPlHandle* h) {
    if (!h) return;
    cudaFree(h->d_dx_a); cudaFree(h->d_dy_a); cudaFree(h->d_dx_b); cudaFree(h->d_dy_b);
    for (int lvl = 0; lvl < vslam_cfg::PYR_LEVELS; ++lvl) {
        cudaFree(h->levels[lvl].d_xs);
        cudaFree(h->levels[lvl].d_ys);
        cudaFree(h->d_pyr[lvl]);
    }
    cudaFree(h->d_in_u8); cudaFree(h->d_gh); cudaFree(h->d_g);
    cudaFree(h->d_score); cudaFree(h->d_kp_mask);
    cudaFree(h->d_row_cnt); cudaFree(h->d_row_off);
    cudaFree(h->d_kp_gx); cudaFree(h->d_kp_gy); cudaFree(h->d_rec_buf);
    cudaFree(h->d_t_desc); cudaFree(h->d_t_x); cudaFree(h->d_t_y);
    cudaFree(h->d_t_lvl); cudaFree(h->d_t_valid);
    cudaFree(h->d_q_desc); cudaFree(h->d_q_x); cudaFree(h->d_q_y); cudaFree(h->d_q_r);
    cudaFree(h->d_q_lo); cudaFree(h->d_q_hi); cudaFree(h->d_q_minl); cudaFree(h->d_q_maxl);
    cudaFree(h->d_q_usew); cudaFree(h->d_q_valid); cudaFree(h->d_dists); cudaFree(h->d_top2);
    delete h;
}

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
    uint32_t*      out_n_dropped)
{
    if (!h || !gray_u8 || !out_buf_a || !out_rx_bytes || !out_n_records || !out_n_dropped) return -1;
    if (width != h->width || height != h->height) return -2;
    if (max_buf_a_bytes < vslam_cfg::HEADER_BYTES) return -3;

    const int n_px = static_cast<int>(width) * static_cast<int>(height);
    CUDA_OK(cudaMemcpy(h->d_in_u8, gray_u8, static_cast<size_t>(n_px), cudaMemcpyHostToDevice));
    k_u8_to_i32<<<(n_px + 255) / 256, 256>>>(h->d_in_u8, h->d_pyr[0], n_px);
    CUDA_OK(cudaGetLastError());

    const uint32_t max_recs_cap = std::min<uint32_t>(
        vslam_cfg::MAX_RECORDS,
        (max_buf_a_bytes - vslam_cfg::HEADER_BYTES) / vslam_cfg::RECORD_BYTES);

    uint32_t n_total = 0u;
    uint32_t n_kept = 0u;
    uint16_t lvl_cnt[8] = {};
    const int half = vslam_pl_luts::ORIENT_HALF;
    const int tile_en    = ((tile_cfg >> 16) & 1u) ? 1 : 0;
    const int max_hi     = static_cast<int>((tile_cfg >> 12) & 0xFu);
    const int max_lo     = static_cast<int>((tile_cfg >> 8) & 0xFu);
    const int thr_lo     = static_cast<int>(tile_cfg & 0xFFu);
    const int eff_max_hi = (max_hi == 0) ? 32 : max_hi;
    const dim3 blk16(16, 16);

    for (int lvl = 0; lvl < vslam_cfg::PYR_LEVELS; ++lvl) {
        const int W = h->levels[lvl].w;
        const int H = h->levels[lvl].h;
        if (lvl > 0) {
            const dim3 grd_p((W + 15) / 16, (H + 15) / 16);
            k_pyr_downscale<<<grd_p, blk16>>>(
                h->d_pyr[lvl - 1], h->levels[lvl - 1].w,
                h->d_pyr[lvl], W, H,
                h->levels[lvl].d_xs, h->levels[lvl].d_ys,
                vslam_cfg::PYR_ROUND);
            CUDA_OK(cudaGetLastError());
        }
        if (W < 9 || H < 9) continue;
        const int Gw = W - 6;
        const int Gh = H - 6;

        k_gauss7_h<<<dim3((Gw + 15) / 16, (H + 15) / 16), blk16>>>(h->d_pyr[lvl], W, H, h->d_gh, Gw);
        k_gauss7_v<<<dim3((Gw + 15) / 16, (Gh + 15) / 16), blk16>>>(h->d_gh, Gw, h->d_g, Gh);
        k_fast16_sad<<<dim3((Gw + 15) / 16, (Gh + 15) / 16), blk16>>>(
            h->d_pyr[lvl], W, h->d_score, Gw, Gh, static_cast<int>(thr), tile_en, thr_lo);
        k_nms3x3<<<dim3((Gw + 15) / 16, (Gh + 15) / 16), blk16>>>(
            h->d_score, Gw, Gh, half, h->d_kp_mask);
        if (tile_en) {
            const int ntx = (W + 31) >> 5;
            const int nty = (H + 31) >> 5;
            k_tile_gate<<<dim3((ntx + 15) / 16, (nty + 15) / 16), blk16>>>(
                h->d_score, h->d_kp_mask, W, H, Gw, half, eff_max_hi, max_lo);
        }
        k_row_count<<<(Gh + 127) / 128, 128>>>(h->d_kp_mask, Gw, Gh, h->d_row_cnt);
        CUDA_OK(cudaGetLastError());

        std::vector<int32_t> row_cnt(static_cast<size_t>(Gh));
        CUDA_OK(cudaMemcpy(row_cnt.data(), h->d_row_cnt, static_cast<size_t>(Gh) * sizeof(int32_t), cudaMemcpyDeviceToHost));
        std::vector<int32_t> row_off(static_cast<size_t>(Gh));
        int32_t lvl_kps = 0;
        for (int r = 0; r < Gh; ++r) {
            row_off[static_cast<size_t>(r)] = lvl_kps;
            lvl_kps += row_cnt[static_cast<size_t>(r)];
        }
        n_total += static_cast<uint32_t>(lvl_kps);
        if (lvl_kps == 0 || n_kept >= max_recs_cap) continue;

        CUDA_OK(cudaMemcpy(h->d_row_off, row_off.data(), static_cast<size_t>(Gh) * sizeof(int32_t), cudaMemcpyHostToDevice));
        k_row_scatter<<<(Gh + 127) / 128, 128>>>(h->d_kp_mask, Gw, Gh, h->d_row_off, h->d_kp_gx, h->d_kp_gy);

        const uint32_t take = std::min<uint32_t>(static_cast<uint32_t>(lvl_kps), max_recs_cap - n_kept);
        k_orient_rbrief<<<(take + 255u) / 256u, 256>>>(
            h->d_g, Gw, h->d_score, h->d_kp_gx, h->d_kp_gy,
            static_cast<int>(take), lvl, half,
            h->d_dx_a, h->d_dy_a, h->d_dx_b, h->d_dy_b,
            vslam_cfg::BRIEF_CMP_LT,
            h->d_rec_buf + static_cast<size_t>(n_kept) * vslam_cfg::RECORD_BYTES);
        CUDA_OK(cudaGetLastError());

        n_kept += take;
        lvl_cnt[lvl] = static_cast<uint16_t>(take);
    }

    if (n_kept > 0u) {
        CUDA_OK(cudaMemcpy(
            out_buf_a + vslam_cfg::HEADER_BYTES,
            h->d_rec_buf,
            static_cast<size_t>(n_kept) * vslam_cfg::RECORD_BYTES,
            cudaMemcpyDeviceToHost));
    }

    const uint32_t n_dropped = (n_total > n_kept) ? (n_total - n_kept) : 0u;
    const uint64_t h0 = static_cast<uint64_t>(vslam_cfg::MAGIC_ORBK) | (static_cast<uint64_t>(vslam_cfg::FMT_VER) << 32);
    const uint64_t h1 = static_cast<uint64_t>(frame_id) | (static_cast<uint64_t>(n_kept) << 32);
    const uint64_t h2 = timestamp_ns;
    const uint64_t h3 =
        static_cast<uint64_t>(width)
        | (static_cast<uint64_t>(height) << 16)
        | (static_cast<uint64_t>(n_dropped & 0xFFFFu) << 32);
    const uint64_t h4 =
        static_cast<uint64_t>(lvl_cnt[0])
        | (static_cast<uint64_t>(lvl_cnt[1]) << 16)
        | (static_cast<uint64_t>(lvl_cnt[2]) << 32)
        | (static_cast<uint64_t>(lvl_cnt[3]) << 48);

    writeLe64(out_buf_a + 0,  h0);
    writeLe64(out_buf_a + 8,  h1);
    writeLe64(out_buf_a + 16, h2);
    writeLe64(out_buf_a + 24, h3);
    writeLe64(out_buf_a + 32, h4);
    writeLe64(out_buf_a + 40, 0ULL);
    writeLe64(out_buf_a + 48, 0ULL);
    writeLe64(out_buf_a + 56, 0ULL);

    *out_rx_bytes  = vslam_cfg::HEADER_BYTES + n_kept * vslam_cfg::RECORD_BYTES;
    *out_n_records = n_kept;
    *out_n_dropped = n_dropped;
    return 0;
}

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
    uint32_t*       out_n_matches)
{
    if (!h || !stream_u64 || !out_n_matches) return -1;
    if (n_query == 0u) { *out_n_matches = 0u; return 0; }
    if (!out_words_u32) return -1;

    const uint32_t lim_len = static_cast<uint32_t>(vslam_cfg::MATCH_LIM_LEN);
    const uint32_t need_words = lim_len + 5u * n_train + 6u * n_query;
    if (stream_words < need_words) return -2;

    const int dist_none = vslam_cfg::MATCH_DIST_NONE;
    if (n_train == 0u) {
        for (uint32_t i = 0; i < n_query; ++i) {
            out_words_u32[i] = (static_cast<uint32_t>(dist_none) << 16) | 0xFFFFu;
        }
        *out_n_matches = 0u;
        return 0;
    }

    if (ensure_matcher_caps(h, n_train, n_query) != 0) return -10;

    uint16_t ratio_lim[vslam_cfg::MATCH_LIM_LEN];
    for (uint32_t i = 0; i < lim_len; ++i) {
        ratio_lim[i] = static_cast<uint16_t>(stream_u64[i] & 0x1FFULL);
    }

    std::vector<uint64_t> t_desc(4u * n_train);
    std::vector<int32_t>  t_x(n_train), t_y(n_train);
    std::vector<uint16_t> t_ang(n_train);
    std::vector<uint8_t>  t_lvl(n_train), t_valid(n_train);

    for (uint32_t j = 0; j < n_train; ++j) {
        const uint64_t* tb = stream_u64 + lim_len + 5u * j;
        for (int w = 0; w < 4; ++w) t_desc[4u * j + w] = tb[w];
        const uint64_t m = tb[4];
        t_x[j]     = sext20(m);
        t_y[j]     = sext20(m >> 20);
        t_ang[j]   = static_cast<uint16_t>((m >> 40) & 0xFFFFULL);
        t_lvl[j]   = static_cast<uint8_t>((m >> 56) & 0x7ULL);
        t_valid[j] = static_cast<uint8_t>((m >> 63) & 0x1ULL);
    }

    std::vector<uint64_t> q_desc(4u * n_query);
    std::vector<int32_t>  q_x(n_query), q_y(n_query), q_r(n_query);
    std::vector<uint16_t> q_ang(n_query);
    std::vector<uint32_t> q_lo(n_query), q_hi(n_query);
    std::vector<uint8_t>  q_minl(n_query), q_maxl(n_query), q_usew(n_query), q_valid(n_query);

    const uint64_t* q_base = stream_u64 + lim_len + 5u * n_train;
    for (uint32_t i = 0; i < n_query; ++i) {
        const uint64_t* qb = q_base + 6u * i;
        for (int w = 0; w < 4; ++w) q_desc[4u * i + w] = qb[w];
        const uint64_t m0 = qb[4];
        const uint64_t m1 = qb[5];
        q_x[i]     = sext20(m0);
        q_y[i]     = sext20(m0 >> 20);
        q_r[i]     = static_cast<int32_t>((m0 >> 40) & 0xFFFFFULL);
        q_ang[i]   = static_cast<uint16_t>(m1 & 0xFFFFULL);
        q_lo[i]    = static_cast<uint32_t>((m1 >> 16) & 0xFFFFULL);
        q_hi[i]    = std::min<uint32_t>(n_train, static_cast<uint32_t>((m1 >> 32) & 0xFFFFULL));
        q_minl[i]  = static_cast<uint8_t>((m1 >> 48) & 0x7ULL);
        q_maxl[i]  = static_cast<uint8_t>((m1 >> 51) & 0x7ULL);
        q_usew[i]  = static_cast<uint8_t>((m1 >> 62) & 0x1ULL);
        q_valid[i] = static_cast<uint8_t>((m1 >> 63) & 0x1ULL);
    }

    CUDA_OK(cudaMemcpy(h->d_t_desc, t_desc.data(), 4u * n_train * sizeof(uint64_t), cudaMemcpyHostToDevice));
    CUDA_OK(cudaMemcpy(h->d_t_x, t_x.data(), n_train * sizeof(int32_t), cudaMemcpyHostToDevice));
    CUDA_OK(cudaMemcpy(h->d_t_y, t_y.data(), n_train * sizeof(int32_t), cudaMemcpyHostToDevice));
    CUDA_OK(cudaMemcpy(h->d_t_lvl, t_lvl.data(), n_train * sizeof(uint8_t), cudaMemcpyHostToDevice));
    CUDA_OK(cudaMemcpy(h->d_t_valid, t_valid.data(), n_train * sizeof(uint8_t), cudaMemcpyHostToDevice));

    CUDA_OK(cudaMemcpy(h->d_q_desc, q_desc.data(), 4u * n_query * sizeof(uint64_t), cudaMemcpyHostToDevice));
    CUDA_OK(cudaMemcpy(h->d_q_x, q_x.data(), n_query * sizeof(int32_t), cudaMemcpyHostToDevice));
    CUDA_OK(cudaMemcpy(h->d_q_y, q_y.data(), n_query * sizeof(int32_t), cudaMemcpyHostToDevice));
    CUDA_OK(cudaMemcpy(h->d_q_r, q_r.data(), n_query * sizeof(int32_t), cudaMemcpyHostToDevice));
    CUDA_OK(cudaMemcpy(h->d_q_lo, q_lo.data(), n_query * sizeof(uint32_t), cudaMemcpyHostToDevice));
    CUDA_OK(cudaMemcpy(h->d_q_hi, q_hi.data(), n_query * sizeof(uint32_t), cudaMemcpyHostToDevice));
    CUDA_OK(cudaMemcpy(h->d_q_minl, q_minl.data(), n_query * sizeof(uint8_t), cudaMemcpyHostToDevice));
    CUDA_OK(cudaMemcpy(h->d_q_maxl, q_maxl.data(), n_query * sizeof(uint8_t), cudaMemcpyHostToDevice));
    CUDA_OK(cudaMemcpy(h->d_q_usew, q_usew.data(), n_query * sizeof(uint8_t), cudaMemcpyHostToDevice));
    CUDA_OK(cudaMemcpy(h->d_q_valid, q_valid.data(), n_query * sizeof(uint8_t), cudaMemcpyHostToDevice));

    const dim3 blk(32, 8);
    const dim3 grd((n_train + 31u) / 32u, (n_query + 7u) / 8u);
    k_match_masked_hamming<<<grd, blk>>>(
        h->d_t_desc, h->d_t_x, h->d_t_y, h->d_t_lvl, h->d_t_valid, n_train,
        h->d_q_desc, h->d_q_x, h->d_q_y, h->d_q_r, h->d_q_lo, h->d_q_hi,
        h->d_q_minl, h->d_q_maxl, h->d_q_usew, h->d_q_valid, n_query,
        h->d_dists, static_cast<int16_t>(dist_none));
    k_match_top2<<<n_query, 256>>>(h->d_dists, n_train, n_query, static_cast<int16_t>(dist_none), h->d_top2);
    CUDA_OK(cudaGetLastError());

    std::vector<int16_t>  h_dists(static_cast<size_t>(n_query) * n_train);
    std::vector<uint32_t> h_top2(2u * n_query);
    CUDA_OK(cudaMemcpy(h_dists.data(), h->d_dists, h_dists.size() * sizeof(int16_t), cudaMemcpyDeviceToHost));
    CUDA_OK(cudaMemcpy(h_top2.data(), h->d_top2, h_top2.size() * sizeof(uint32_t), cudaMemcpyDeviceToHost));

    // Exact sequential 1-to-1 steal + 30-bin orientation histogram on host
    std::vector<int32_t> matched_dist(n_train, dist_none);
    std::vector<int32_t> matches21(n_train, -1);
    std::vector<int32_t> match_out(n_query, -1);
    std::vector<int32_t> dist_out(n_query, dist_none);
    std::vector<int32_t> qbin(n_query, 0);
    int32_t histo[vslam_cfg::ORIENT_HIST_BINS] = {};
    const int th_i = static_cast<int>(std::min<uint32_t>(th_dist, static_cast<uint32_t>(vslam_cfg::BRIEF_BITS)));

    for (uint32_t i = 0; i < n_query; ++i) {
        if (!q_valid[i] || q_lo[i] >= q_hi[i]) continue;

        const uint32_t k1 = h_top2[2u * i + 0u];
        const uint32_t k2 = h_top2[2u * i + 1u];
        const int32_t d1 = static_cast<int32_t>(k1 >> 16);
        const int32_t j1 = (d1 < dist_none) ? static_cast<int32_t>(k1 & 0xFFFFu) : -1;
        const int32_t d2 = static_cast<int32_t>(k2 >> 16);
        const int32_t j2 = (d2 < dist_none) ? static_cast<int32_t>(k2 & 0xFFFFu) : -1;

        int32_t best = dist_none, best2 = dist_none, best_idx = -1;
        if (!one_to_one || d1 == dist_none ||
            (matched_dist[j1] > d1 && (d2 == dist_none || matched_dist[j2] > d2))) {
            best = d1; best_idx = j1; best2 = d2;
        } else {
            const int16_t* row = h_dists.data() + static_cast<size_t>(i) * n_train;
            for (uint32_t j = q_lo[i]; j < q_hi[i]; ++j) {
                const int32_t d = static_cast<int32_t>(row[j]);
                if (d >= dist_none || matched_dist[j] <= d) continue;
                if (d < best) {
                    best2 = best; best = d; best_idx = static_cast<int32_t>(j);
                } else if (d < best2) {
                    best2 = d;
                }
            }
        }

        dist_out[i] = best;
        if (best > th_i) continue;
        if (best2 != dist_none && !(best < static_cast<int32_t>(ratio_lim[best2]))) continue;

        if (one_to_one) {
            const int32_t prev_q = matches21[best_idx];
            if (prev_q >= 0) match_out[prev_q] = -1;
            matches21[best_idx] = static_cast<int32_t>(i);
            matched_dist[best_idx] = best;
        }
        match_out[i] = best_idx;
        if (check_orient) {
            const int32_t b = orbRotBin(q_ang[i], t_ang[best_idx]);
            qbin[i] = b;
            ++histo[b];
        }
    }

    if (check_orient) {
        int max1 = 0, max2 = 0, max3 = 0;
        int ind1 = -1, ind2 = -1, ind3 = -1;
        for (int b = 0; b < vslam_cfg::ORIENT_HIST_BINS; ++b) {
            const int s = histo[b];
            if (s > max1) { max3 = max2; max2 = max1; max1 = s; ind3 = ind2; ind2 = ind1; ind1 = b; }
            else if (s > max2) { max3 = max2; max2 = s; ind3 = ind2; ind2 = b; }
            else if (s > max3) { max3 = s; ind3 = b; }
        }
        if (10 * max2 < max1) { ind2 = -1; ind3 = -1; }
        else if (10 * max3 < max1) { ind3 = -1; }
        for (uint32_t i = 0; i < n_query; ++i) {
            if (match_out[i] >= 0) {
                const int b = qbin[i];
                if (b != ind1 && b != ind2 && b != ind3) match_out[i] = -1;
            }
        }
    }

    uint32_t nm = 0u;
    for (uint32_t i = 0; i < n_query; ++i) {
        const uint32_t idx_u = (match_out[i] < 0) ? 0xFFFFu : static_cast<uint32_t>(match_out[i]);
        const uint32_t dist_u = static_cast<uint32_t>(dist_out[i]) & 0xFFFFu;
        out_words_u32[i] = (dist_u << 16) | idx_u;
        if (match_out[i] >= 0) ++nm;
    }
    *out_n_matches = nm;
    return 0;
}

}  // extern "C"
