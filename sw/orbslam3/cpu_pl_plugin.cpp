// ============================================================================
// cpu_pl_plugin.cpp
// Bit-exact C++17 CPU reference PL plugin implementing pl_plugin_abi.h.
// Uses the exact same LUTs and integer arithmetic as cuda_pl_plugin.cu and RTL.
// ============================================================================
#include "pl_plugin_abi.h"
#include "vslam_cfg_gen.hpp"
#include "vslam_pl_luts_gen.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace {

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

struct PyrLevelSpec {
    int w = 0;
    int h = 0;
    std::vector<int> xs;
    std::vector<int> ys;
};

}  // namespace

struct VslamPlHandle {
    uint16_t                  width  = 0;
    uint16_t                  height = 0;
    std::vector<PyrLevelSpec> levels;
    std::vector<int32_t>      pyr_buf[vslam_cfg::PYR_LEVELS];
    std::vector<int32_t>      gauss_h;
    std::vector<int32_t>      gauss_v;
    std::vector<int32_t>      score_map;

    // Matcher scratch
    std::vector<uint64_t>     t_desc;
    std::vector<int32_t>      t_x;
    std::vector<int32_t>      t_y;
    std::vector<uint16_t>     t_ang;
    std::vector<uint8_t>      t_lvl;
    std::vector<uint8_t>      t_valid;
};

extern "C" {

const char* vslam_pl_name(void) {
    return "cpu-pl-ref";
}

VslamPlHandle* vslam_pl_create(uint16_t width, uint16_t height) {
    if (width < 64 || height < 64) {
        return nullptr;
    }
    auto* h = new VslamPlHandle();
    h->width = width;
    h->height = height;
    h->levels.resize(vslam_cfg::PYR_LEVELS);

    int cur_w = static_cast<int>(width);
    int cur_h = static_cast<int>(height);
    for (int lvl = 0; lvl < vslam_cfg::PYR_LEVELS; ++lvl) {
        PyrLevelSpec& sp = h->levels[static_cast<size_t>(lvl)];
        if (lvl > 0) {
            sp.xs.reserve(static_cast<size_t>(cur_w));
            sp.ys.reserve(static_cast<size_t>(cur_h));
            for (int x = 0; x < cur_w - 1; ++x) {
                if (x % 6 != 5) sp.xs.push_back(x);
            }
            for (int y = 0; y < cur_h - 1; ++y) {
                if (y % 6 != 5) sp.ys.push_back(y);
            }
            cur_w = static_cast<int>(sp.xs.size());
            cur_h = static_cast<int>(sp.ys.size());
        }
        sp.w = cur_w;
        sp.h = cur_h;
        h->pyr_buf[lvl].resize(static_cast<size_t>(cur_w) * static_cast<size_t>(cur_h));
    }
    const size_t max_px = static_cast<size_t>(width) * static_cast<size_t>(height);
    h->gauss_h.resize(max_px);
    h->gauss_v.resize(max_px);
    h->score_map.resize(max_px);
    return h;
}

void vslam_pl_destroy(VslamPlHandle* h) {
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
    if (!h || !gray_u8 || !out_buf_a || !out_rx_bytes || !out_n_records || !out_n_dropped) {
        return -1;
    }
    if (width != h->width || height != h->height) {
        return -2;
    }
    if (max_buf_a_bytes < vslam_cfg::HEADER_BYTES) {
        return -3;
    }

    const int n_px = static_cast<int>(width) * static_cast<int>(height);
    for (int i = 0; i < n_px; ++i) {
        h->pyr_buf[0][static_cast<size_t>(i)] = static_cast<int32_t>(gray_u8[i]);
    }

    uint32_t n_total = 0;
    uint32_t n_kept = 0;
    uint16_t lvl_cnt[8] = {};
    const uint32_t max_recs_cap = std::min<uint32_t>(
        vslam_cfg::MAX_RECORDS,
        (max_buf_a_bytes - vslam_cfg::HEADER_BYTES) / vslam_cfg::RECORD_BYTES);

    const int half = vslam_pl_luts::ORIENT_HALF;
    const int thr_i = static_cast<int>(thr);
    const bool tile_en = ((tile_cfg >> 16) & 1u) != 0u;
    const int  max_hi  = static_cast<int>((tile_cfg >> 12) & 0xFu);
    const int  max_lo  = static_cast<int>((tile_cfg >> 8) & 0xFu);
    const int  thr_lo_i = static_cast<int>(tile_cfg & 0xFFu);
    const int  eff_max_hi = (max_hi == 0) ? 32 : max_hi;
    const int  lo_cap_ext = max_lo << 1;

    for (int lvl = 0; lvl < vslam_cfg::PYR_LEVELS; ++lvl) {
        const PyrLevelSpec& sp = h->levels[static_cast<size_t>(lvl)];
        const int W = sp.w;
        const int H = sp.h;
        int32_t* im = h->pyr_buf[lvl].data();

        // 1. Pyramid 5/6 bilinear downscale
        if (lvl > 0) {
            const int prev_w = h->levels[static_cast<size_t>(lvl - 1)].w;
            const int32_t* prev = h->pyr_buf[lvl - 1].data();
            for (int oy = 0; oy < H; ++oy) {
                const int sy = sp.ys[static_cast<size_t>(oy)];
                const int y6 = sy % 6;
                const int32_t wy0 = 5 - y6;
                const int32_t wy1 = y6;
                const int32_t* r0 = prev + static_cast<size_t>(sy) * prev_w;
                const int32_t* r1 = prev + static_cast<size_t>(sy + 1) * prev_w;
                int32_t* dst_row = im + static_cast<size_t>(oy) * W;
                for (int ox = 0; ox < W; ++ox) {
                    const int sx = sp.xs[static_cast<size_t>(ox)];
                    const int x6 = sx % 6;
                    const int32_t wx0 = 5 - x6;
                    const int32_t wx1 = x6;
                    const int32_t acc =
                        wx0 * wy0 * r0[sx] + wx1 * wy0 * r0[sx + 1] +
                        wx0 * wy1 * r1[sx] + wx1 * wy1 * r1[sx + 1];
                    dst_row[ox] = (vslam_cfg::PYR_ROUND != 0) ? ((acc + 12) / 25) : (acc / 25);
                }
            }
        }

        if (W < 9 || H < 9) {
            continue;
        }
        const int Gw = W - 6;
        const int Gh = H - 6;

        // 2. 7x7 separable binomial Gaussian (>> 12)
        int32_t* gh_ptr = h->gauss_h.data();
        for (int r = 0; r < H; ++r) {
            const int32_t* row = im + static_cast<size_t>(r) * W;
            int32_t* out_r = gh_ptr + static_cast<size_t>(r) * Gw;
            for (int c = 0; c < Gw; ++c) {
                int32_t acc = 0;
                for (int k = 0; k < 7; ++k) {
                    acc += vslam_pl_luts::GAUSS_KERNEL[k] * row[c + k];
                }
                out_r[c] = acc;
            }
        }
        int32_t* g_ptr = h->gauss_v.data();
        for (int r = 0; r < Gh; ++r) {
            int32_t* out_r = g_ptr + static_cast<size_t>(r) * Gw;
            for (int c = 0; c < Gw; ++c) {
                int32_t acc = 0;
                for (int k = 0; k < 7; ++k) {
                    acc += vslam_pl_luts::GAUSS_KERNEL[k] * gh_ptr[static_cast<size_t>(r + k) * Gw + c];
                }
                out_r[c] = acc >> 12;
            }
        }

        // 3. FAST-16 SAD (single or dual-threshold; stores 13-bit {is_hi, score[11:0]} matching orb_nms3x3.sv)
        int32_t* s_ptr = h->score_map.data();
        for (int gy = 0; gy < Gh; ++gy) {
            const int iy = gy + 3;
            int32_t* s_row = s_ptr + static_cast<size_t>(gy) * Gw;
            for (int gx = 0; gx < Gw; ++gx) {
                const int ix = gx + 3;
                const int32_t p = im[static_cast<size_t>(iy) * W + ix];
                uint32_t bri_hi = 0u, dar_hi = 0u;
                uint32_t bri_lo = 0u, dar_lo = 0u;
                int32_t sad = 0;
                for (int k = 0; k < 16; ++k) {
                    const int rx = ix + vslam_pl_luts::FAST_RING_DX[k];
                    const int ry = iy + vslam_pl_luts::FAST_RING_DY[k];
                    const int32_t rv = im[static_cast<size_t>(ry) * W + rx];
                    if (rv > p + thr_i) bri_hi |= (1u << k);
                    if (p > rv + thr_i) dar_hi |= (1u << k);
                    if (tile_en) {
                        if (rv > p + thr_lo_i) bri_lo |= (1u << k);
                        if (p > rv + thr_lo_i) dar_lo |= (1u << k);
                    }
                    sad += (rv >= p) ? (rv - p) : (p - rv);
                }
                const uint32_t bh2 = bri_hi | (bri_hi << 16);
                const uint32_t dh2 = dar_hi | (dar_hi << 16);
                bool corner_hi = false;
                for (int j = 0; j < 16; ++j) {
                    if (((bh2 >> j) & 0x1FFu) == 0x1FFu || ((dh2 >> j) & 0x1FFu) == 0x1FFu) {
                        corner_hi = true;
                        break;
                    }
                }
                bool corner_lo = false;
                if (tile_en && !corner_hi) {
                    const uint32_t bl2 = bri_lo | (bri_lo << 16);
                    const uint32_t dl2 = dar_lo | (dar_lo << 16);
                    for (int j = 0; j < 16; ++j) {
                        if (((bl2 >> j) & 0x1FFu) == 0x1FFu || ((dl2 >> j) & 0x1FFu) == 0x1FFu) {
                            corner_lo = true;
                            break;
                        }
                    }
                }
                const bool corner = corner_hi || (tile_en && corner_lo);
                const int32_t sc12 = (corner ? sad : 0) & 0xFFF;
                s_row[gx] = (sc12 != 0) ? ((corner_hi ? (1 << 12) : 0) | sc12) : 0;
            }
        }

        // 4. 3x3 NMS (13-bit {is_hi, score}) + 32x32 orb_tile_gate + IC_Angle + steered rBRIEF (raster order)
        const int n_tiles_x = (W + 31) / 32;
        std::vector<int>     hi_cnt(static_cast<size_t>(n_tiles_x), 0);
        std::vector<int>     lo_cnt(static_cast<size_t>(n_tiles_x), 0);
        std::vector<uint8_t> lo_best(static_cast<size_t>(n_tiles_x), 0u);
        int cur_ty = -1;

        for (int gy = half; gy <= Gh - 1 - half; ++gy) {
            const int32_t* sr_m = s_ptr + static_cast<size_t>(gy - 1) * Gw;
            const int32_t* sr_0 = s_ptr + static_cast<size_t>(gy) * Gw;
            const int32_t* sr_p = s_ptr + static_cast<size_t>(gy + 1) * Gw;
            for (int gx = half; gx <= Gw - 1 - half; ++gx) {
                const int32_t ent = sr_0[gx];
                const int32_t sc  = ent & 0xFFF;
                if (sc == 0) continue;
                if (!(ent > sr_m[gx - 1] && ent > sr_m[gx] && ent > sr_m[gx + 1] &&
                      ent > sr_0[gx - 1] &&
                      ent >= sr_0[gx + 1] &&
                      ent >= sr_p[gx - 1] && ent >= sr_p[gx] && ent >= sr_p[gx + 1])) {
                    continue;
                }

                const uint32_t lx = static_cast<uint32_t>(gx + 3);
                const uint32_t ly = static_cast<uint32_t>(gy + 3);
                if (tile_en) {
                    const bool is_hi = ((ent >> 12) & 1) != 0;
                    const uint8_t sc8 = static_cast<uint8_t>((sc >> 4) & 0xFF);
                    const int tx = static_cast<int>(lx >> 5);
                    const int ty = static_cast<int>(ly >> 5);
                    if (ty != cur_ty) {
                        cur_ty = ty;
                        std::fill(hi_cnt.begin(), hi_cnt.end(), 0);
                        std::fill(lo_cnt.begin(), lo_cnt.end(), 0);
                        std::fill(lo_best.begin(), lo_best.end(), 0u);
                    }
                    if (is_hi) {
                        if (hi_cnt[static_cast<size_t>(tx)] >= eff_max_hi) continue;
                        ++hi_cnt[static_cast<size_t>(tx)];
                    } else {
                        const int cur_hi = hi_cnt[static_cast<size_t>(tx)];
                        const int cur_lo = lo_cnt[static_cast<size_t>(tx)];
                        const uint8_t cur_best = lo_best[static_cast<size_t>(tx)];
                        const bool admit_lo =
                            (cur_hi < max_lo) &&
                            ((cur_lo < max_lo) || ((sc8 > cur_best) && (cur_lo < lo_cap_ext)));
                        if (!admit_lo) continue;
                        ++lo_cnt[static_cast<size_t>(tx)];
                        if (sc8 > cur_best) lo_best[static_cast<size_t>(tx)] = sc8;
                    }
                }

                ++n_total;
                if (n_kept >= max_recs_cap) {
                    continue;
                }

                // 37x37 IC_Angle moments (x-mirrored hardware frame: m10 = sum(-dx * p), m01 = sum(dy * p))
                int64_t m10 = 0;
                int64_t m01 = 0;
                for (int dy = -half; dy <= half; ++dy) {
                    const int32_t* grow = g_ptr + static_cast<size_t>(gy + dy) * Gw + gx;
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
                for (int k = 0; k < vslam_pl_luts::ORIENT_N_CMP; ++k) {
                    if (a10 * static_cast<uint64_t>(vslam_pl_luts::ORIENT_TAN_CONSTS[k]) > rhs) {
                        sector = (k < vslam_pl_luts::ORIENT_NQ) ? k : (vslam_pl_luts::ORIENT_NQ - 1);
                        break;
                    }
                }
                const int ang_idx = (quad << 4) | sector;

                // 256-bit steered rBRIEF
                uint64_t desc_w[4] = {0ULL, 0ULL, 0ULL, 0ULL};
                for (int b = 0; b < vslam_pl_luts::RBRIEF_N_BITS; ++b) {
                    const int ax = gx + static_cast<int>(vslam_pl_luts::RBRIEF_DX_A[ang_idx][b]);
                    const int ay = gy + static_cast<int>(vslam_pl_luts::RBRIEF_DY_A[ang_idx][b]);
                    const int bx = gx + static_cast<int>(vslam_pl_luts::RBRIEF_DX_B[ang_idx][b]);
                    const int by = gy + static_cast<int>(vslam_pl_luts::RBRIEF_DY_B[ang_idx][b]);
                    const int32_t va = g_ptr[static_cast<size_t>(ay) * Gw + ax] >> 2;
                    const int32_t vb = g_ptr[static_cast<size_t>(by) * Gw + bx] >> 2;
                    const bool bit = (vslam_cfg::BRIEF_CMP_LT != 0) ? (va < vb) : (va > vb);
                    if (bit) {
                        desc_w[b >> 6] |= (1ULL << (b & 63));
                    }
                }

                const uint16_t ang16 = vslam_pl_luts::ANGLE_U16_LUT[ang_idx];
                const uint64_t w4 =
                    (static_cast<uint64_t>(lx) & 0xFFFULL)
                    | ((static_cast<uint64_t>(ly) & 0xFFFULL) << 12)
                    | ((static_cast<uint64_t>(lvl) & 0x3ULL) << 24)
                    | (1ULL << 27)
                    | ((static_cast<uint64_t>(sc) & 0xFFFULL) << 28)
                    | (static_cast<uint64_t>(ang16) << 44);

                uint8_t* rec_p = out_buf_a + vslam_cfg::HEADER_BYTES + static_cast<size_t>(n_kept) * vslam_cfg::RECORD_BYTES;
                for (int w = 0; w < 4; ++w) {
                    writeLe64(rec_p + 8 * w, desc_w[w]);
                }
                writeLe64(rec_p + 32, w4);

                ++n_kept;
                ++lvl_cnt[lvl];
            }
        }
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
    if (!h || !stream_u64 || !out_n_matches) {
        return -1;
    }
    if (n_query == 0u) {
        *out_n_matches = 0u;
        return 0;
    }
    if (!out_words_u32) {
        return -1;
    }

    const uint32_t lim_len = static_cast<uint32_t>(vslam_cfg::MATCH_LIM_LEN);
    const uint32_t need_words = lim_len + 5u * n_train + 6u * n_query;
    if (stream_words < need_words) {
        return -2;
    }

    const int dist_none = vslam_cfg::MATCH_DIST_NONE;
    if (n_train == 0u) {
        for (uint32_t i = 0; i < n_query; ++i) {
            out_words_u32[i] = (static_cast<uint32_t>(dist_none) << 16) | 0xFFFFu;
        }
        *out_n_matches = 0u;
        return 0;
    }

    uint16_t ratio_lim[vslam_cfg::MATCH_LIM_LEN];
    for (uint32_t i = 0; i < lim_len; ++i) {
        ratio_lim[i] = static_cast<uint16_t>(stream_u64[i] & 0x1FFULL);
    }

    h->t_desc.resize(4u * n_train);
    h->t_x.resize(n_train);
    h->t_y.resize(n_train);
    h->t_ang.resize(n_train);
    h->t_lvl.resize(n_train);
    h->t_valid.resize(n_train);

    for (uint32_t j = 0; j < n_train; ++j) {
        const uint64_t* tb = stream_u64 + lim_len + 5u * j;
        for (int w = 0; w < 4; ++w) h->t_desc[4u * j + w] = tb[w];
        const uint64_t m = tb[4];
        h->t_x[j]     = sext20(m);
        h->t_y[j]     = sext20(m >> 20);
        h->t_ang[j]   = static_cast<uint16_t>((m >> 40) & 0xFFFFULL);
        h->t_lvl[j]   = static_cast<uint8_t>((m >> 56) & 0x7ULL);
        h->t_valid[j] = static_cast<uint8_t>((m >> 63) & 0x1ULL);
    }

    std::vector<int32_t> matched_dist(n_train, dist_none);
    std::vector<int32_t> matches21(n_train, -1);
    std::vector<int32_t> match_out(n_query, -1);
    std::vector<int32_t> dist_out(n_query, dist_none);
    std::vector<int32_t> qbin(n_query, 0);
    int32_t histo[vslam_cfg::ORIENT_HIST_BINS] = {};

    const uint64_t* q_base = stream_u64 + lim_len + 5u * n_train;
    const int th_i = static_cast<int>(std::min<uint32_t>(th_dist, static_cast<uint32_t>(vslam_cfg::BRIEF_BITS)));

    for (uint32_t i = 0; i < n_query; ++i) {
        const uint64_t* qb = q_base + 6u * i;
        const uint64_t m0 = qb[4];
        const uint64_t m1 = qb[5];
        const int32_t qx = sext20(m0);
        const int32_t qy = sext20(m0 >> 20);
        const int32_t qr = static_cast<int32_t>((m0 >> 40) & 0xFFFFFULL);
        const uint16_t q_ang = static_cast<uint16_t>(m1 & 0xFFFFULL);
        const uint32_t lo = static_cast<uint32_t>((m1 >> 16) & 0xFFFFULL);
        const uint32_t hi = std::min<uint32_t>(n_train, static_cast<uint32_t>((m1 >> 32) & 0xFFFFULL));
        const uint8_t min_lvl = static_cast<uint8_t>((m1 >> 48) & 0x7ULL);
        const uint8_t max_lvl = static_cast<uint8_t>((m1 >> 51) & 0x7ULL);
        const bool use_win = ((m1 >> 62) & 0x1ULL) != 0ULL;
        const bool qvalid  = ((m1 >> 63) & 0x1ULL) != 0ULL;

        if (!qvalid || lo >= hi) {
            continue;
        }

        int32_t best = dist_none;
        int32_t best2 = dist_none;
        int32_t best_idx = -1;

        for (uint32_t j = lo; j < hi; ++j) {
            if (!h->t_valid[j]) continue;
            const uint8_t tlvl = h->t_lvl[j];
            if (tlvl < min_lvl || tlvl > max_lvl) continue;
            if (use_win) {
                const int32_t dx = h->t_x[j] - qx;
                const int32_t dy = h->t_y[j] - qy;
                if (!(dx > -qr && dx < qr && dy > -qr && dy < qr)) continue;
            }
            const uint64_t* td = &h->t_desc[4u * j];
            const int32_t d =
                __builtin_popcountll(qb[0] ^ td[0]) +
                __builtin_popcountll(qb[1] ^ td[1]) +
                __builtin_popcountll(qb[2] ^ td[2]) +
                __builtin_popcountll(qb[3] ^ td[3]);
            if (one_to_one && matched_dist[j] <= d) continue;
            if (d < best) {
                best2 = best;
                best = d;
                best_idx = static_cast<int32_t>(j);
            } else if (d < best2) {
                best2 = d;
            }
        }

        dist_out[i] = best;
        if (best > th_i) continue;
        if (best2 != dist_none && !(best < static_cast<int32_t>(ratio_lim[best2]))) continue;

        if (one_to_one) {
            const int32_t prev_q = matches21[static_cast<size_t>(best_idx)];
            if (prev_q >= 0) {
                match_out[static_cast<size_t>(prev_q)] = -1;
            }
            matches21[static_cast<size_t>(best_idx)] = static_cast<int32_t>(i);
            matched_dist[static_cast<size_t>(best_idx)] = best;
        }
        match_out[i] = best_idx;
        if (check_orient) {
            const int32_t b = orbRotBin(q_ang, h->t_ang[static_cast<size_t>(best_idx)]);
            qbin[i] = b;
            ++histo[b];
        }
    }

    if (check_orient) {
        int max1 = 0, max2 = 0, max3 = 0;
        int ind1 = -1, ind2 = -1, ind3 = -1;
        for (int b = 0; b < vslam_cfg::ORIENT_HIST_BINS; ++b) {
            const int s = histo[b];
            if (s > max1) {
                max3 = max2; max2 = max1; max1 = s;
                ind3 = ind2; ind2 = ind1; ind1 = b;
            } else if (s > max2) {
                max3 = max2; max2 = s;
                ind3 = ind2; ind2 = b;
            } else if (s > max3) {
                max3 = s;
                ind3 = b;
            }
        }
        if (10 * max2 < max1) {
            ind2 = -1; ind3 = -1;
        } else if (10 * max3 < max1) {
            ind3 = -1;
        }
        for (uint32_t i = 0; i < n_query; ++i) {
            if (match_out[i] >= 0) {
                const int b = qbin[i];
                if (b != ind1 && b != ind2 && b != ind3) {
                    match_out[i] = -1;
                }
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
