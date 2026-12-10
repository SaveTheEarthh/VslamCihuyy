// ============================================================================
// vslam_ps_fast.cpp
// Zero-dependency C++17 ctypes accelerator for Stage 1 KR260 PYNQ PS backend:
//   - vslam_oct_tree_cull     : bit-exact ORB-SLAM3 QuadTree culling
//   - vslam_undistort_points  : 5-coeff Brown-Conrady undistortion
//   - vslam_parse_and_cull_buf_a : single-pass Buffer-A parse + OctTree + scale + undistort
//   - vslam_pack_matcher_job  : grid counting-sort + signed Q11.8 Buffer-B DMA1 stream pack
// ============================================================================
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace {

constexpr uint32_t kHeaderMagic    = 0x4B42524Fu;  // "ORBK"
constexpr size_t   kHeaderBytes    = 64;
constexpr size_t   kRecordBytes    = 40;
constexpr int32_t  kMatchLimLen    = 257;
constexpr int32_t  kCoordFracBits  = 8;
constexpr int64_t  kCoordHalfRange = 1LL << 19;  // signed 20-bit Q11.8
constexpr int64_t  kRadMax         = 1LL << 20;  // unsigned 20-bit Q12.8

inline int64_t bankers_round_i64(double v) noexcept {
    const double shifted = v + 0.5;
    double r = std::floor(shifted);
    if (shifted == r) {
        const auto ir = static_cast<int64_t>(r);
        if ((ir & 1LL) != 0) {
            r -= 1.0;
        }
    }
    return static_cast<int64_t>(r);
}

inline uint64_t read_le_u64(const uint8_t* p) noexcept {
    uint64_t v = 0;
    std::memcpy(&v, p, sizeof(v));
    return v;
}

inline int32_t pack_signed_q11_8(double val, uint64_t& out_field) noexcept {
    const int64_t q = bankers_round_i64(val * static_cast<double>(1 << kCoordFracBits));
    if (q < -kCoordHalfRange || q >= kCoordHalfRange) {
        return -2;
    }
    out_field = static_cast<uint64_t>(q) & 0xFFFFFULL;
    return 0;
}

struct OctNode {
    double x0;
    double x1;
    double y0;
    double y1;
    std::vector<int32_t> idxs;
};

}  // namespace

extern "C" {

int32_t vslam_oct_tree_cull(
    const double* xs,
    const double* ys,
    const int32_t* scores,
    int32_t n_in,
    int32_t width,
    int32_t height,
    int32_t max_features,
    int32_t* out_indices)
{
    if (n_in < 0 || !out_indices) {
        return -1;
    }
    if (n_in == 0) {
        return 0;
    }
    if (max_features <= 0 || n_in <= max_features) {
        for (int32_t i = 0; i < n_in; ++i) {
            out_indices[i] = i;
        }
        return n_in;
    }
    if (!xs || !ys || !scores) {
        return -1;
    }

    const double ratio_wh = static_cast<double>(width) / static_cast<double>(std::max<int32_t>(1, height));
    const int32_t n_ini = std::max<int32_t>(1, static_cast<int32_t>(bankers_round_i64(ratio_wh)));
    const double h_step = static_cast<double>(width) / static_cast<double>(n_ini);

    std::vector<OctNode> nodes;
    nodes.reserve(static_cast<size_t>(std::max<int32_t>(n_ini, max_features)));
    for (int32_t i = 0; i < n_ini; ++i) {
        const double x0 = static_cast<double>(i) * h_step;
        const double x1 = static_cast<double>(i + 1) * h_step;
        const bool is_last = (i == n_ini - 1);
        std::vector<int32_t> idxs;
        for (int32_t k = 0; k < n_in; ++k) {
            const double x = xs[k];
            if ((x >= x0 && x < x1) || (is_last && x <= x1)) {
                idxs.push_back(k);
            }
        }
        if (!idxs.empty()) {
            nodes.push_back(OctNode{x0, x1, 0.0, static_cast<double>(height), std::move(idxs)});
        }
    }

    std::vector<size_t> splittable;
    std::vector<uint8_t> was_split;
    std::vector<OctNode> new_nodes;
    std::vector<OctNode> next_nodes;

    while (static_cast<int32_t>(nodes.size()) < max_features) {
        splittable.clear();
        for (size_t i = 0; i < nodes.size(); ++i) {
            if (nodes[i].idxs.size() > 1) {
                splittable.push_back(i);
            }
        }
        if (splittable.empty()) {
            break;
        }
        std::stable_sort(splittable.begin(), splittable.end(), [&](size_t a, size_t b) {
            return nodes[a].idxs.size() > nodes[b].idxs.size();
        });

        was_split.assign(nodes.size(), 0);
        new_nodes.clear();
        int32_t budget = max_features - static_cast<int32_t>(nodes.size());

        for (size_t pos : splittable) {
            if (budget <= 0) {
                break;
            }
            const OctNode& n = nodes[pos];
            const double xm = 0.5 * (n.x0 + n.x1);
            const double ym = 0.5 * (n.y0 + n.y1);

            std::vector<int32_t> q[4];
            for (int32_t idx : n.idxs) {
                const int qi = (xs[idx] < xm ? 0 : 1) + (ys[idx] < ym ? 0 : 2);
                q[qi].push_back(idx);
            }
            const double bx0[4] = {n.x0, xm, n.x0, xm};
            const double bx1[4] = {xm, n.x1, xm, n.x1};
            const double by0[4] = {n.y0, n.y0, ym, ym};
            const double by1[4] = {ym, ym, n.y1, n.y1};

            int n_children = 0;
            for (int c = 0; c < 4; ++c) {
                if (!q[c].empty()) {
                    ++n_children;
                }
            }
            if (n_children > 1) {
                was_split[pos] = 1;
                for (int c = 0; c < 4; ++c) {
                    if (!q[c].empty()) {
                        new_nodes.push_back(OctNode{bx0[c], bx1[c], by0[c], by1[c], std::move(q[c])});
                    }
                }
                budget -= (n_children - 1);
            }
        }

        if (new_nodes.empty()) {
            break;
        }
        next_nodes.clear();
        next_nodes.reserve(nodes.size() + new_nodes.size());
        for (size_t i = 0; i < nodes.size(); ++i) {
            if (!was_split[i]) {
                next_nodes.push_back(std::move(nodes[i]));
            }
        }
        for (OctNode& nn : new_nodes) {
            next_nodes.push_back(std::move(nn));
        }
        nodes.swap(next_nodes);
    }

    std::vector<int32_t> kept;
    kept.reserve(nodes.size());
    for (const OctNode& n : nodes) {
        int32_t best_idx = n.idxs[0];
        int32_t best_sc = scores[best_idx];
        for (size_t j = 1; j < n.idxs.size(); ++j) {
            const int32_t idx = n.idxs[j];
            if (scores[idx] > best_sc) {
                best_sc = scores[idx];
                best_idx = idx;
            }
        }
        kept.push_back(best_idx);
    }

    std::sort(kept.begin(), kept.end());
    if (static_cast<int32_t>(kept.size()) > max_features) {
        std::stable_sort(kept.begin(), kept.end(), [&](int32_t a, int32_t b) {
            return scores[a] > scores[b];
        });
        kept.resize(static_cast<size_t>(max_features));
        std::sort(kept.begin(), kept.end());
    }

    const int32_t n_kept = static_cast<int32_t>(kept.size());
    std::memcpy(out_indices, kept.data(), static_cast<size_t>(n_kept) * sizeof(int32_t));
    return n_kept;
}

void vslam_undistort_points(
    const double* pts_xy,
    int32_t n,
    double fx,
    double fy,
    double cx,
    double cy,
    const double* dist5,
    int32_t iters,
    double* out_xy)
{
    if (n <= 0 || !pts_xy || !out_xy) {
        return;
    }
    const double k1 = dist5 ? dist5[0] : 0.0;
    const double k2 = dist5 ? dist5[1] : 0.0;
    const double p1 = dist5 ? dist5[2] : 0.0;
    const double p2 = dist5 ? dist5[3] : 0.0;
    const double k3 = dist5 ? dist5[4] : 0.0;
    if (k1 == 0.0 && k2 == 0.0 && p1 == 0.0 && p2 == 0.0 && k3 == 0.0) {
        std::memcpy(out_xy, pts_xy, static_cast<size_t>(n) * 2 * sizeof(double));
        return;
    }

    for (int32_t i = 0; i < n; ++i) {
        const double xd = (pts_xy[2 * i] - cx) / fx;
        const double yd = (pts_xy[2 * i + 1] - cy) / fy;
        double x = xd;
        double y = yd;
        for (int32_t it = 0; it < iters; ++it) {
            const double r2 = x * x + y * y;
            const double rad = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
            const double dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
            const double dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
            x = (xd - dx) / rad;
            y = (yd - dy) / rad;
        }
        out_xy[2 * i]     = x * fx + cx;
        out_xy[2 * i + 1] = y * fy + cy;
    }
}

int32_t vslam_parse_and_cull_buf_a(
    const uint8_t* data,
    uint64_t data_len,
    int32_t max_features,
    double scale_factor,
    int32_t use_undistort,
    double fx,
    double fy,
    double cx,
    double cy,
    const double* dist5,
    int32_t undistort_iters,
    uint32_t* out_hdr_u32,         // [version, frame_id, n_records, width, height, n_dropped, status] (7)
    uint64_t* out_timestamp_ns,    // (1)
    uint16_t* out_level_counts,    // (8)
    double* out_x,                 // >= out_cap
    double* out_y,
    double* out_x_l0,
    double* out_y_l0,
    double* out_scale,
    int32_t* out_lvl,
    int32_t* out_valid,
    int32_t* out_score,
    int32_t* out_angle_u16,
    uint8_t* out_descs,            // out_cap * 32
    int32_t out_cap)
{
    if (!data || data_len < kHeaderBytes || !out_hdr_u32 || !out_timestamp_ns || !out_level_counts) {
        return -1;
    }

    const uint64_t h0 = read_le_u64(data + 0);
    const uint64_t h1 = read_le_u64(data + 8);
    const uint64_t h2 = read_le_u64(data + 16);
    const uint64_t h3 = read_le_u64(data + 24);
    const uint64_t h4 = read_le_u64(data + 32);
    const uint64_t h5 = read_le_u64(data + 40);

    const uint32_t magic = static_cast<uint32_t>(h0 & 0xFFFFFFFFULL);
    if (magic != kHeaderMagic) {
        return -2;
    }
    const uint32_t version   = static_cast<uint32_t>((h0 >> 32) & 0xFFFFULL);
    const uint32_t frame_id  = static_cast<uint32_t>(h1 & 0xFFFFFFFFULL);
    const uint32_t n_records = static_cast<uint32_t>((h1 >> 32) & 0xFFFFFFFFULL);
    const uint32_t width     = static_cast<uint32_t>(h3 & 0xFFFFULL);
    const uint32_t height    = static_cast<uint32_t>((h3 >> 16) & 0xFFFFULL);
    const uint32_t n_dropped = static_cast<uint32_t>((h3 >> 32) & 0xFFFFULL);
    const uint32_t status    = static_cast<uint32_t>((h3 >> 48) & 0xFFFFULL);

    const uint64_t expected_bytes = kHeaderBytes + static_cast<uint64_t>(n_records) * kRecordBytes;
    if (data_len != expected_bytes) {
        return -3;
    }

    out_hdr_u32[0] = version;
    out_hdr_u32[1] = frame_id;
    out_hdr_u32[2] = n_records;
    out_hdr_u32[3] = width;
    out_hdr_u32[4] = height;
    out_hdr_u32[5] = n_dropped;
    out_hdr_u32[6] = status;
    *out_timestamp_ns = h2;

    for (int i = 0; i < 4; ++i) {
        out_level_counts[i]     = static_cast<uint16_t>((h4 >> (16 * i)) & 0xFFFFULL);
        out_level_counts[i + 4] = static_cast<uint16_t>((h5 >> (16 * i)) & 0xFFFFULL);
    }

    if (n_records == 0) {
        return 0;
    }

    const int32_t n_in = static_cast<int32_t>(n_records);
    std::vector<double> xs(static_cast<size_t>(n_in));
    std::vector<double> ys(static_cast<size_t>(n_in));
    std::vector<int32_t> lvls(static_cast<size_t>(n_in));
    std::vector<int32_t> valids(static_cast<size_t>(n_in));
    std::vector<int32_t> scores(static_cast<size_t>(n_in));
    std::vector<int32_t> angles(static_cast<size_t>(n_in));

    for (int32_t i = 0; i < n_in; ++i) {
        const uint8_t* rec = data + kHeaderBytes + static_cast<size_t>(i) * kRecordBytes;
        const uint64_t w4 = read_le_u64(rec + 32);
        xs[static_cast<size_t>(i)]     = static_cast<double>(w4 & 0xFFFULL);
        ys[static_cast<size_t>(i)]     = static_cast<double>((w4 >> 12) & 0xFFFULL);
        lvls[static_cast<size_t>(i)]   = static_cast<int32_t>((w4 >> 24) & 0x7ULL);
        valids[static_cast<size_t>(i)] = ((w4 >> 27) & 0x1ULL) ? 1 : 0;
        scores[static_cast<size_t>(i)] = static_cast<int32_t>((w4 >> 28) & 0xFFFFULL);
        angles[static_cast<size_t>(i)] = static_cast<int32_t>((w4 >> 44) & 0xFFFFULL);
    }

    std::vector<int32_t> kept_idx(static_cast<size_t>(n_in));
    int32_t n_kept = vslam_oct_tree_cull(
        xs.data(),
        ys.data(),
        scores.data(),
        n_in,
        static_cast<int32_t>(width),
        static_cast<int32_t>(height),
        max_features,
        kept_idx.data());
    if (n_kept < 0) {
        return -4;
    }
    if (n_kept > out_cap) {
        return -5;
    }

    double lvl_pow[8];
    lvl_pow[0] = 1.0;
    for (int l = 1; l < 8; ++l) {
        lvl_pow[l] = std::pow(scale_factor, l);
    }

    std::vector<double> xy_l0;
    if (use_undistort != 0 && dist5 != nullptr) {
        xy_l0.resize(static_cast<size_t>(n_kept) * 2);
    }

    for (int32_t k = 0; k < n_kept; ++k) {
        const int32_t src_i = kept_idx[static_cast<size_t>(k)];
        const uint8_t* rec = data + kHeaderBytes + static_cast<size_t>(src_i) * kRecordBytes;
        const int32_t lvl = lvls[static_cast<size_t>(src_i)];
        const double sc = lvl_pow[lvl & 0x7];
        const double x_val = xs[static_cast<size_t>(src_i)];
        const double y_val = ys[static_cast<size_t>(src_i)];
        const double xl0 = x_val * sc;
        const double yl0 = y_val * sc;

        out_x[k]         = x_val;
        out_y[k]         = y_val;
        out_x_l0[k]      = xl0;
        out_y_l0[k]      = yl0;
        out_scale[k]     = sc;
        out_lvl[k]       = lvl;
        out_valid[k]     = valids[static_cast<size_t>(src_i)];
        out_score[k]     = scores[static_cast<size_t>(src_i)];
        out_angle_u16[k] = angles[static_cast<size_t>(src_i)];
        if (!xy_l0.empty()) {
            xy_l0[static_cast<size_t>(2 * k)]     = xl0;
            xy_l0[static_cast<size_t>(2 * k + 1)] = yl0;
        }
        std::memcpy(out_descs + static_cast<size_t>(k) * 32, rec, 32);
    }

    if (!xy_l0.empty()) {
        std::vector<double> xy_un(xy_l0.size());
        vslam_undistort_points(xy_l0.data(), n_kept, fx, fy, cx, cy, dist5, undistort_iters, xy_un.data());
        for (int32_t k = 0; k < n_kept; ++k) {
            out_x_l0[k] = xy_un[static_cast<size_t>(2 * k)];
            out_y_l0[k] = xy_un[static_cast<size_t>(2 * k + 1)];
        }
    }

    return n_kept;
}

int32_t vslam_pack_matcher_job(
    const double* train_x,
    const double* train_y,
    const int32_t* train_ang_u16,
    const int32_t* train_lvl,
    const uint8_t* train_descs,
    int32_t n_train,
    const double* query_x,
    const double* query_y,
    const int32_t* query_ang_u16,
    const int32_t* query_lvl,
    const uint8_t* query_descs,
    int32_t n_query,
    int32_t width,
    int32_t height,
    int32_t grid_w,
    int32_t grid_h,
    float ratio_f32,
    double win_r,
    int32_t same_level_only,
    int32_t use_window,
    int32_t pyr_levels,
    uint64_t* out_stream_u64,
    int32_t* out_sorted_idx,
    uint64_t* out_train_meta,
    uint64_t* out_query_m0,
    uint64_t* out_query_m1,
    uint8_t* out_train_descs_sorted)
{
    if (!out_stream_u64 || n_train < 0 || n_query < 0 || grid_w <= 0 || grid_h <= 0) {
        return -1;
    }

    // 1. Ratio LUT[257] in exact float32 matching orb_ratio_table()
    for (int32_t s = 0; s < kMatchLimLen; ++s) {
        int32_t n = 0;
        const float thresh = static_cast<float>(s) * ratio_f32;
        while (n <= 256 && (ratio_f32 <= 0.0f || static_cast<float>(n) < thresh)) {
            ++n;
        }
        out_stream_u64[s] = static_cast<uint64_t>(n);
    }

    // 2. Grid counting-sort on train keypoints: sort key = (cx, cy, orig_idx)
    struct CellItem {
        int32_t cx;
        int32_t cy;
        int32_t orig_idx;
    };
    std::vector<CellItem> items;
    items.reserve(static_cast<size_t>(n_train));
    const int32_t safe_w = std::max<int32_t>(1, width);
    const int32_t safe_h = std::max<int32_t>(1, height);
    for (int32_t i = 0; i < n_train; ++i) {
        int32_t cx = static_cast<int32_t>(train_x[i] * static_cast<double>(grid_w) / static_cast<double>(safe_w));
        int32_t cy = static_cast<int32_t>(train_y[i] * static_cast<double>(grid_h) / static_cast<double>(safe_h));
        cx = std::min(grid_w - 1, std::max(0, cx));
        cy = std::min(grid_h - 1, std::max(0, cy));
        items.push_back(CellItem{cx, cy, i});
    }
    std::sort(items.begin(), items.end(), [](const CellItem& a, const CellItem& b) {
        if (a.cx != b.cx) return a.cx < b.cx;
        if (a.cy != b.cy) return a.cy < b.cy;
        return a.orig_idx < b.orig_idx;
    });

    for (int32_t pos = 0; pos < n_train; ++pos) {
        const int32_t orig_idx = items[static_cast<size_t>(pos)].orig_idx;
        out_sorted_idx[pos] = orig_idx;

        uint64_t xf = 0, yf = 0;
        if (pack_signed_q11_8(train_x[orig_idx], xf) != 0 || pack_signed_q11_8(train_y[orig_idx], yf) != 0) {
            return -2;
        }
        const uint64_t meta =
            xf
            | (yf << 20)
            | ((static_cast<uint64_t>(train_ang_u16[orig_idx]) & 0xFFFFULL) << 40)
            | ((static_cast<uint64_t>(train_lvl[orig_idx]) & 0x7ULL) << 56)
            | (1ULL << 63);
        out_train_meta[pos] = meta;

        const uint8_t* src_desc = train_descs + static_cast<size_t>(orig_idx) * 32;
        uint8_t* dst_desc = out_train_descs_sorted + static_cast<size_t>(pos) * 32;
        std::memcpy(dst_desc, src_desc, 32);

        uint64_t* t_blk = out_stream_u64 + kMatchLimLen + static_cast<size_t>(pos) * 5;
        std::memcpy(t_blk, src_desc, 32);
        t_blk[4] = meta;
    }

    // 3. Query packing
    const int64_t rq_i64 = bankers_round_i64(win_r * static_cast<double>(1 << kCoordFracBits));
    if (rq_i64 < 0 || rq_i64 >= kRadMax) {
        return -3;
    }
    const uint64_t rq = static_cast<uint64_t>(rq_i64);
    const int32_t max_lvl_default = std::max<int32_t>(0, pyr_levels - 1);

    for (int32_t i = 0; i < n_query; ++i) {
        uint64_t xf = 0, yf = 0;
        if (pack_signed_q11_8(query_x[i], xf) != 0 || pack_signed_q11_8(query_y[i], yf) != 0) {
            return -2;
        }
        const int32_t lvl = query_lvl[i];
        const int32_t min_lvl = same_level_only ? lvl : 0;
        const int32_t max_lvl = same_level_only ? lvl : max_lvl_default;

        const uint64_t m0 = xf | (yf << 20) | (rq << 40);
        const uint64_t m1 =
            (static_cast<uint64_t>(query_ang_u16[i]) & 0xFFFFULL)
            | (0ULL << 16)
            | ((static_cast<uint64_t>(n_train) & 0xFFFFULL) << 32)
            | ((static_cast<uint64_t>(min_lvl) & 0x7ULL) << 48)
            | ((static_cast<uint64_t>(max_lvl) & 0x7ULL) << 51)
            | ((use_window ? 1ULL : 0ULL) << 62)
            | (1ULL << 63);

        out_query_m0[i] = m0;
        out_query_m1[i] = m1;

        uint64_t* q_blk = out_stream_u64 + kMatchLimLen + static_cast<size_t>(n_train) * 5 + static_cast<size_t>(i) * 6;
        std::memcpy(q_blk, query_descs + static_cast<size_t>(i) * 32, 32);
        q_blk[4] = m0;
        q_blk[5] = m1;
    }

    return 0;
}

}  // extern "C"
