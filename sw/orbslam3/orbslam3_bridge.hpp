// ============================================================================
// orbslam3_bridge.hpp
// Clean C++ bridge helpers connecting `vslam_ps::FpgaVslamDriver` to ORB-SLAM3
// (`ORBextractor.cc` and `ORBmatcher.cc`) without touching upstream ORB-SLAM3
// core until building on the KR260 / container with OpenCV & ORB-SLAM3.
//
// Compile with `-DHAVE_OPENCV` when OpenCV4 headers are available.
// ============================================================================
#pragma once

#include "fpga_vslam_driver.hpp"
#include "fpga_orbslam3_runtime.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <vector>

#ifdef HAVE_OPENCV
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace vslam_ps {

/**
 * Extract ORB features on the KR260 PL (`DMA0` -> `orb_extractor_ip`) and format
 * them identically to `ORB_SLAM3::ORBextractor::operator()`.
 *
 * CRITICAL PRE-FLIGHT CHECK (DBoW2 Vocabulary Compatibility):
 *   Before relying on DBoW2 relocalization / Loop Closing (`ORBvoc.txt`), verify
 *   that PL descriptor bytes match `ORBextractor::computeOrbDescriptor` on the same
 *   image patch (confirming `orient_moments.sv` mirrored `m10` + `trig_decoder.sv`
 *   yields identical orientation sign, not 180-deg inverted angles).
 *
 * Exact ORB-SLAM3 Hook Location (`ORB_SLAM3/src/ORBextractor.cc`):
 *   Inside `ORBextractor::operator()(InputArray _image, InputArray _mask,
 *   std::vector<cv::KeyPoint>& _keypoints, OutputArray _descriptors, ...)`:
 *     #ifdef USE_KR260_FPGA
 *       return vslam_ps::fpgaExtractToOrbSlam3(
 *           getGlobalFpgaDriver(), _image.getMat(), frame_id++, ts_ns,
 *           nFeatures, _keypoints, _descriptors.getMatRef());
 *     #endif
 */
inline int fpgaExtractToOrbSlam3(
    FpgaVslamDriver& drv,
    const cv::Mat& image,
    uint32_t frame_id,
    uint64_t timestamp_ns,
    int max_features,
    std::vector<cv::KeyPoint>& out_kps,
    cv::Mat& out_descs,
    uint8_t fast_thr = vslam_cfg::FAST_THR,
    bool allow_resize = false,
    ExtractStats* stats_out = nullptr,
    AdaptiveFastController* adaptive = nullptr,
    uint8_t min_fast_thr = 8u,
    uint8_t max_fast_thr = 35u,
    uint32_t tile_cfg = 0u,
    bool harris_rescore = false)
{
    cv::Mat gray;
    if (image.channels() == 1) {
        gray = image;
    } else if (image.channels() == 3) {
        cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    } else if (image.channels() == 4) {
        cv::cvtColor(image, gray, cv::COLOR_BGRA2GRAY);
    } else {
        throw std::invalid_argument("fpgaExtractToOrbSlam3: unsupported channel count");
    }

    const int src_w = gray.cols;
    const int src_h = gray.rows;
    const int pl_w = drv.imgWidth();
    const int pl_h = drv.imgHeight();
    if (src_w != pl_w || src_h != pl_h) {
        if (!allow_resize) {
            throw std::invalid_argument("fpgaExtractToOrbSlam3: image dimensions do not match PL IMG_DIM");
        }
        cv::resize(gray, gray, cv::Size(pl_w, pl_h), 0.0, 0.0, cv::INTER_AREA);
    }
    const float sx = static_cast<float>(src_w) / static_cast<float>(pl_w);
    const float sy = static_cast<float>(src_h) / static_cast<float>(pl_h);
    if (!gray.isContinuous()) {
        gray = gray.clone();
    }

    ExtractStats final_st{};
    uint8_t thr1 = fast_thr;
    uint8_t eff_min = fast_thr;
    uint8_t eff_max = fast_thr;
    if (adaptive != nullptr) {
        eff_min = std::min(min_fast_thr, fast_thr);
        eff_max = std::max(max_fast_thr, fast_thr);
        thr1 = adaptive->selectThr(fast_thr, eff_min, eff_max);
    }

    FramePacket pkt = drv.extractFrame(
        gray.data,
        static_cast<uint16_t>(pl_w),
        static_cast<uint16_t>(pl_h),
        frame_id,
        timestamp_ns,
        thr1,
        &final_st,
        tile_cfg);
    if (harris_rescore) {
        applySparseHarrisRescore(gray.data, pkt.header.width, pkt.header.height, pkt.keypoints);
    }

    std::vector<KeypointRecord> kept = distributeOctTree(
        pkt.keypoints,
        pkt.header.width,
        pkt.header.height,
        static_cast<size_t>(std::max(0, max_features)));
    uint32_t final_raw_kps = static_cast<uint32_t>(pkt.keypoints.size());

    if (adaptive != nullptr &&
        adaptive->shouldRetryLow(static_cast<int>(kept.size()), max_features, thr1, eff_min)) {
        adaptive->recordRetry();
        ExtractStats retry_st{};
        FramePacket pkt2 = drv.extractFrame(
            gray.data,
            static_cast<uint16_t>(pl_w),
            static_cast<uint16_t>(pl_h),
            frame_id,
            timestamp_ns,
            eff_min,
            &retry_st,
            tile_cfg);
        if (harris_rescore) {
            applySparseHarrisRescore(gray.data, pkt2.header.width, pkt2.header.height, pkt2.keypoints);
        }
        std::vector<KeypointRecord> kept2 = distributeOctTree(
            pkt2.keypoints,
            pkt2.header.width,
            pkt2.header.height,
            static_cast<size_t>(std::max(0, max_features)));
        const double total_ms = final_st.elapsed_ms + retry_st.elapsed_ms;
        if (kept2.size() > kept.size()) {
            kept = std::move(kept2);
            final_raw_kps = static_cast<uint32_t>(pkt2.keypoints.size());
            final_st = retry_st;
        }
        final_st.elapsed_ms = total_ms;
    }

    if (adaptive != nullptr) {
        adaptive->updateAfterFrame(
            final_raw_kps,
            static_cast<int>(kept.size()),
            max_features,
            final_st,
            fast_thr,
            eff_min,
            eff_max);
    }
    if (stats_out != nullptr) {
        *stats_out = final_st;
    }

    const size_t n = kept.size();
    out_kps.clear();
    out_kps.reserve(n);
    if (n == 0) {
        out_descs.release();
        return 0;
    }

    out_descs.create(static_cast<int>(n), 32, CV_8U);
    float scale_lut[8];
    scale_lut[0] = 1.0f;
    for (int l = 1; l < 8; ++l) {
        scale_lut[l] = static_cast<float>(scale_lut[l - 1] * vslam_cfg::PYR_SCALE_FACTOR);
    }
    const float s_avg = 0.5f * (sx + sy);
    for (size_t i = 0; i < n; ++i) {
        const KeypointRecord& r = kept[i];
        const float scale = scale_lut[r.level & 0x7u];
        cv::KeyPoint kp;
        kp.pt.x     = r.x * scale * sx;
        kp.pt.y     = r.y * scale * sy;
        kp.size     = 31.0f * scale * s_avg;
        kp.angle    = angleDegFromU16(r.angle_u16);
        kp.response = static_cast<float>(r.score);
        kp.octave   = static_cast<int>(r.level);
        out_kps.push_back(kp);
        std::memcpy(out_descs.ptr<uint8_t>(static_cast<int>(i)), r.desc.data(), 32);
    }
    return static_cast<int>(n);
}

/**
 * Offload `ORB_SLAM3::ORBmatcher::SearchForInitialization()` to the KR260 PL
 * 8-lane matcher (`DMA1` -> `orb_match_top`).
 *
 * Exact ORB-SLAM3 Hook Location (`ORB_SLAM3/src/ORBmatcher.cc`):
 *   At top of `ORBmatcher::SearchForInitialization(Frame& F1, Frame& F2,
 *   std::vector<cv::Point2f>& vbPrevMatched, std::vector<int>& vnMatches12, int windowSize)`:
 *     #ifdef USE_KR260_FPGA
 *       return vslam_ps::fpgaMatchSearchForInit(...);
 *     #endif
 */
inline int fpgaMatchSearchForInit(
    FpgaVslamDriver& drv,
    const std::vector<cv::KeyPoint>& f1_kps_un,
    const cv::Mat& f1_descs,
    const std::vector<cv::KeyPoint>& f2_kps_un,
    const cv::Mat& f2_descs,
    const std::vector<std::pair<int32_t, int32_t>>& f2_cells,  // (-1,-1) if outside Frame::mGrid
    std::vector<cv::Point2f>& vb_prev_matched,
    std::vector<int>& vn_matches12,
    int window_size,
    float mf_ratio = vslam_cfg::MATCH_INIT_RATIO,
    bool check_orient = (vslam_cfg::MATCH_CHECK_ORIENT != 0),
    float min_x = 0.0f,
    float min_y = 0.0f,
    float grid_w_inv = 0.0f,
    float grid_h_inv = 0.0f,
    int grid_cols = 64,
    int grid_rows = 48,
    MatchStats* stats_out = nullptr)
{
    const size_t n1_total = f1_kps_un.size();
    const size_t n1 = std::min(n1_total, vb_prev_matched.size());
    const size_t n2 = f2_kps_un.size();
    vn_matches12.assign(n1_total, -1);
    if (n1 == 0 || n2 == 0 ||
        f1_descs.empty() || f2_descs.empty() ||
        f1_descs.cols < 32 || f2_descs.cols < 32 ||
        static_cast<size_t>(f1_descs.rows) < n1 ||
        static_cast<size_t>(f2_descs.rows) < n2) {
        return 0;
    }

    std::vector<MatcherFeature> train_feats;
    std::vector<size_t> train_orig_idx;
    train_feats.reserve(n2);
    train_orig_idx.reserve(n2);
    for (size_t j = 0; j < n2; ++j) {
        if (f2_kps_un[j].octave != 0) {
            continue;
        }
        MatcherFeature f;
        f.x         = f2_kps_un[j].pt.x;
        f.y         = f2_kps_un[j].pt.y;
        f.angle_u16 = angleU16FromDeg(f2_kps_un[j].angle);
        f.level     = 0u;
        f.valid     = true;
        if (j < f2_cells.size()) {
            f.cell_x = f2_cells[j].first;
            f.cell_y = f2_cells[j].second;
        }
        std::memcpy(f.desc.data(), f2_descs.ptr<uint8_t>(static_cast<int>(j)), 32);
        train_feats.push_back(f);
        train_orig_idx.push_back(j);
    }

    std::vector<MatcherFeature> query_feats;
    std::vector<size_t> query_orig_idx;
    query_feats.reserve(n1);
    query_orig_idx.reserve(n1);
    for (size_t i = 0; i < n1; ++i) {
        if (f1_kps_un[i].octave != 0) {  // SearchForInitialization searches level 0
            continue;
        }
        MatcherFeature q;
        q.x         = vb_prev_matched[i].x;
        q.y         = vb_prev_matched[i].y;
        q.angle_u16 = angleU16FromDeg(f1_kps_un[i].angle);
        q.level     = 0u;
        q.valid     = true;
        std::memcpy(q.desc.data(), f1_descs.ptr<uint8_t>(static_cast<int>(i)), 32);
        query_feats.push_back(q);
        query_orig_idx.push_back(i);
    }

    if (train_feats.empty() || query_feats.empty()) {
        return 0;
    }
    if (train_feats.size() > static_cast<size_t>(vslam_cfg::MATCH_MAX_TRAIN) ||
        query_feats.size() > static_cast<size_t>(vslam_cfg::MATCH_MAX_QUERY)) {
        return -1;
    }

    MatcherGridConfig gcfg;
    gcfg.img_w           = drv.imgWidth();
    gcfg.img_h           = drv.imgHeight();
    gcfg.grid_cols       = grid_cols;
    gcfg.grid_rows       = grid_rows;
    gcfg.min_x           = min_x;
    gcfg.min_y           = min_y;
    gcfg.grid_w_inv      = grid_w_inv;
    gcfg.grid_h_inv      = grid_h_inv;
    gcfg.use_grid_ranges = true;
    gcfg.require_in_grid = !f2_cells.empty();

    const MatcherJob job = packMatcherJob(
        train_feats,
        query_feats,
        gcfg,
        mf_ratio,
        static_cast<float>(window_size),
        static_cast<uint32_t>(vslam_cfg::MATCH_TH_DIST),
        true,
        check_orient,
        true,
        true);

    const std::vector<MatchResult> res = drv.matchJob(job, true, stats_out);
    int n_matches = 0;
    for (size_t qi = 0; qi < query_feats.size(); ++qi) {
        if (res[qi].train_idx >= 0) {
            const size_t t_orig = train_orig_idx[static_cast<size_t>(res[qi].train_idx)];
            const size_t q_orig = query_orig_idx[qi];
            vn_matches12[q_orig] = static_cast<int>(t_orig);
            vb_prev_matched[q_orig] = f2_kps_un[t_orig].pt;
            ++n_matches;
        }
    }
    return n_matches;
}

}  // namespace vslam_ps
#endif  // HAVE_OPENCV
