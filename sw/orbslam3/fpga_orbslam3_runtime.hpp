// ============================================================================
// fpga_orbslam3_runtime.hpp
// Header-only runtime configuration, lazy FpgaVslamDriver singleton, and
// lightweight telemetry for toggling CPU vs KR260 FPGA paths inside ORB-SLAM3
// via environment variables (no recompilation needed between CPU & FPGA runs):
//   VSLAM_USE_FPGA=0|1          (master switch; default 0 = CPU)
//   VSLAM_USE_FPGA_EXTRACT=0|1  (optional per-stage override for DMA0)
//   VSLAM_USE_FPGA_MATCH=0|1    (optional per-stage override for DMA1)
//   VSLAM_ADAPTIVE_THR=0|1      (adaptive FAST threshold; default 0 = fixed iniThFAST)
//   VSLAM_ADAPTIVE_MIN_THR=8    (floor for adaptive FAST threshold, [5..25])
//   VSLAM_ADAPTIVE_MAX_THR=35   (ceiling for adaptive FAST threshold, [15..60])
//   VSLAM_TILE_GATE=0|1         (32x32 dual-threshold tile gate; default 0 = bypass)
//   VSLAM_TILE_THR_LO=7         (secondary low FAST threshold for dark tiles, [1..255])
//   VSLAM_TILE_MAX_LO=2         (max low-threshold keypoints per 32x32 tile, [0..15])
//   VSLAM_TILE_MAX_HI=0         (max primary keypoints per 32x32 tile, 0=lenient 32/tile, [1..15]=explicit cap)
//   VSLAM_HARRIS_RESCORE=0|1    (sparse 5x5 Harris cornerness re-score before octree; defaults to VSLAM_TILE_GATE)
//   VSLAM_FPGA_STATS=0|1        (print telemetry summary on exit)
// ============================================================================
#pragma once

#include "fpga_vslam_driver.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>

namespace vslam_ps {

namespace detail {

inline bool parseEnvBool(const char* raw, bool default_val) {
    if (!raw || !*raw) {
        return default_val;
    }
    std::string s(raw);
    for (char& ch : s) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    if (s == "1" || s == "true" || s == "yes" || s == "on") {
        return true;
    }
    if (s == "0" || s == "false" || s == "no" || s == "off") {
        return false;
    }
    return default_val;
}

inline uint8_t parseEnvU8(const char* raw, uint8_t default_val, uint8_t lo, uint8_t hi) {
    if (!raw || !*raw) {
        return default_val;
    }
    char* end = nullptr;
    const long v = std::strtol(raw, &end, 10);
    if (end == raw) {
        return default_val;
    }
    if (v < static_cast<long>(lo)) return lo;
    if (v > static_cast<long>(hi)) return hi;
    return static_cast<uint8_t>(v);
}

}  // namespace detail

struct FpgaRuntimeFlags {
    bool     use_extract      = false;
    bool     use_match        = false;
    bool     log_stats        = false;
    bool     adaptive_thr     = false;
    uint8_t  adaptive_min_thr = 8u;
    uint8_t  adaptive_max_thr = vslam_cfg::FAST_THR;
    bool     tile_gate        = false;
    uint8_t  tile_thr_lo      = 7u;
    uint8_t  tile_max_lo      = 2u;
    uint8_t  tile_max_hi      = 0u;
    bool     harris_rescore   = false;
    uint32_t tile_cfg         = 0u;

    static FpgaRuntimeFlags fromEnv() {
        FpgaRuntimeFlags flags;
        const bool master      = detail::parseEnvBool(std::getenv("VSLAM_USE_FPGA"), false);
        flags.use_extract      = detail::parseEnvBool(std::getenv("VSLAM_USE_FPGA_EXTRACT"), master);
        flags.use_match        = detail::parseEnvBool(std::getenv("VSLAM_USE_FPGA_MATCH"), master);
        flags.log_stats        = detail::parseEnvBool(std::getenv("VSLAM_FPGA_STATS"), master);
        flags.adaptive_thr     = detail::parseEnvBool(std::getenv("VSLAM_ADAPTIVE_THR"), false);
        flags.adaptive_min_thr = detail::parseEnvU8(std::getenv("VSLAM_ADAPTIVE_MIN_THR"), 8u, 5u, 25u);
        flags.adaptive_max_thr = detail::parseEnvU8(
            std::getenv("VSLAM_ADAPTIVE_MAX_THR"), vslam_cfg::FAST_THR, 15u, 60u);
        if (flags.adaptive_max_thr < flags.adaptive_min_thr) {
            flags.adaptive_max_thr = flags.adaptive_min_thr;
        }
        flags.tile_gate   = detail::parseEnvBool(std::getenv("VSLAM_TILE_GATE"), false);
        flags.tile_thr_lo = detail::parseEnvU8(std::getenv("VSLAM_TILE_THR_LO"), 7u, 1u, 255u);
        flags.tile_max_lo = detail::parseEnvU8(std::getenv("VSLAM_TILE_MAX_LO"), 2u, 0u, 15u);
        flags.tile_max_hi = detail::parseEnvU8(std::getenv("VSLAM_TILE_MAX_HI"), 0u, 0u, 15u);
        flags.harris_rescore = detail::parseEnvBool(std::getenv("VSLAM_HARRIS_RESCORE"), flags.tile_gate);
        flags.tile_cfg    = vslam_pl::packTileCfg(
            flags.tile_gate, flags.tile_max_hi, flags.tile_max_lo, flags.tile_thr_lo);
        return flags;
    }
};

class FpgaTelemetry {
public:
    void recordExtract(double elapsed_ms, int n_kps, const ExtractStats& st) {
        std::lock_guard<std::mutex> lk(mu_);
        ++extract_calls_;
        extract_ms_sum_  += elapsed_ms;
        extract_kps_sum_ += static_cast<uint64_t>(n_kps > 0 ? n_kps : 0);
        if (st.n_dropped > 0 || st.kp_ovf_mask != 0 || st.arb_ovf_mask != 0 || st.tlast_err) {
            ++extract_hw_errs_;
        }
    }

    void recordMatch(double elapsed_ms, int n_matches) {
        std::lock_guard<std::mutex> lk(mu_);
        ++match_calls_;
        match_ms_sum_    += elapsed_ms;
        match_pairs_sum_ += static_cast<uint64_t>(n_matches > 0 ? n_matches : 0);
    }

    void recordAdaptiveState(uint64_t retries, uint8_t last_thr) {
        std::lock_guard<std::mutex> lk(mu_);
        adaptive_reported_ = true;
        adaptive_retries_  = retries;
        adaptive_last_thr_ = last_thr;
    }

    void reset() {
        std::lock_guard<std::mutex> lk(mu_);
        extract_calls_      = 0;
        extract_ms_sum_     = 0.0;
        extract_kps_sum_    = 0;
        extract_hw_errs_    = 0;
        match_calls_        = 0;
        match_ms_sum_       = 0.0;
        match_pairs_sum_    = 0;
        adaptive_reported_  = false;
        adaptive_retries_   = 0;
        adaptive_last_thr_  = vslam_cfg::FAST_THR;
    }

    uint64_t extractCalls() const {
        std::lock_guard<std::mutex> lk(mu_);
        return extract_calls_;
    }

    uint64_t extractHwErrs() const {
        std::lock_guard<std::mutex> lk(mu_);
        return extract_hw_errs_;
    }

    uint64_t matchCalls() const {
        std::lock_guard<std::mutex> lk(mu_);
        return match_calls_;
    }

    std::string formatSummary() const {
        std::lock_guard<std::mutex> lk(mu_);
        std::ostringstream os;
        const double ext_avg = extract_calls_ > 0 ? (extract_ms_sum_ / static_cast<double>(extract_calls_)) : 0.0;
        const double mat_avg = match_calls_ > 0 ? (match_ms_sum_ / static_cast<double>(match_calls_)) : 0.0;
        os << "[KR260_ORBSLAM3_STATS] extract_calls=" << extract_calls_
           << " avg_ext_ms=" << ext_avg
           << " total_kept_kps=" << extract_kps_sum_
           << " hw_errs=" << extract_hw_errs_
           << " | match_calls=" << match_calls_
           << " avg_mat_ms=" << mat_avg
           << " total_init_matches=" << match_pairs_sum_;
        if (adaptive_reported_) {
            os << " | retries=" << adaptive_retries_
               << " last_thr=" << static_cast<unsigned>(adaptive_last_thr_);
        }
        return os.str();
    }

private:
    mutable std::mutex mu_;
    uint64_t extract_calls_      = 0;
    double   extract_ms_sum_     = 0.0;
    uint64_t extract_kps_sum_    = 0;
    uint64_t extract_hw_errs_    = 0;
    uint64_t match_calls_        = 0;
    double   match_ms_sum_       = 0.0;
    uint64_t match_pairs_sum_    = 0;
    bool     adaptive_reported_  = false;
    uint64_t adaptive_retries_   = 0;
    uint8_t  adaptive_last_thr_  = vslam_cfg::FAST_THR;
};

/**
 * Stateless emergency blur-rescue controller for PL `EXT_REG_THR` (0x04).
 * Runs Pass 1 at `ini_thr` (20) for frame-to-frame repeatability and only retries
 * at `min_thr` (8) when kept keypoints drop below the severe-blur floor.
 */
class AdaptiveFastController {
public:
    static int rescueFloor(int max_features) {
        if (max_features <= 0) return 0;
        return std::min((max_features * 35) / 100, 420);
    }

    uint8_t selectThr(uint8_t ini_thr, uint8_t min_thr, uint8_t max_thr) {
        std::lock_guard<std::mutex> lk(mu_);
        cur_thr_ = clampU8(ini_thr, min_thr, max_thr);
        return cur_thr_;
    }

    bool shouldRetryLow(int kept_kps, int max_features, uint8_t used_thr, uint8_t min_thr) const {
        return used_thr > min_thr && kept_kps < rescueFloor(max_features);
    }

    void recordRetry() {
        std::lock_guard<std::mutex> lk(mu_);
        ++retries_;
    }

    uint8_t updateAfterFrame(
        uint32_t raw_kps,
        int kept_kps,
        int max_features,
        const ExtractStats& st,
        uint8_t ini_thr,
        uint8_t min_thr,
        uint8_t max_thr)
    {
        (void)raw_kps;
        (void)kept_kps;
        (void)max_features;
        (void)st;
        std::lock_guard<std::mutex> lk(mu_);
        cur_thr_ = clampU8(ini_thr, min_thr, max_thr);
        return cur_thr_;
    }

    uint8_t currentThr() const {
        std::lock_guard<std::mutex> lk(mu_);
        return cur_thr_;
    }

    uint64_t retries() const {
        std::lock_guard<std::mutex> lk(mu_);
        return retries_;
    }

    void reset() {
        std::lock_guard<std::mutex> lk(mu_);
        cur_thr_ = vslam_cfg::FAST_THR;
        retries_ = 0;
    }

private:
    static uint8_t clampU8(uint8_t v, uint8_t lo, uint8_t hi) {
        return std::max(lo, std::min(hi, v));
    }

    mutable std::mutex mu_;
    uint8_t  cur_thr_ = vslam_cfg::FAST_THR;
    uint64_t retries_ = 0;
};

inline const FpgaRuntimeFlags& getFpgaRuntimeFlags() {
    static const FpgaRuntimeFlags flags = FpgaRuntimeFlags::fromEnv();
    return flags;
}

inline bool isFpgaExtractEnabled() {
    return getFpgaRuntimeFlags().use_extract;
}

inline bool isFpgaMatchEnabled() {
    return getFpgaRuntimeFlags().use_match;
}

inline bool isFpgaAdaptiveThrEnabled() {
    return getFpgaRuntimeFlags().adaptive_thr;
}

inline uint32_t getFpgaTileCfg() {
    return getFpgaRuntimeFlags().tile_cfg;
}

inline AdaptiveFastController& getGlobalAdaptiveFast() {
    static AdaptiveFastController ctrl;
    return ctrl;
}

inline FpgaTelemetry& getGlobalFpgaTelemetry() {
    static FpgaTelemetry tel;
    return tel;
}

inline FpgaVslamDriver& getGlobalFpgaDriver() {
    struct Holder {
        std::unique_ptr<FpgaVslamDriver> drv;
        Holder() {
            auto cfg = vslam_pl::FpgaDriverConfig::fromEnv();
            // Default to /dev/mem + XRT CMA on stock KR260 if no explicit env override was set.
            if (!std::getenv("VSLAM_USE_DEVMEM")) {
                cfg.use_devmem = true;
            }
            if (!std::getenv("VSLAM_CMA_BACKEND")) {
                cfg.cma_backend = "xrt";
            }
            drv = std::make_unique<FpgaVslamDriver>(cfg);
            const ProbeInfo info = drv->probe();
            if (getFpgaRuntimeFlags().log_stats) {
                std::cerr << "[KR260_ORBSLAM3] Initialized FPGA driver: IMG_DIM="
                          << info.width << "x" << info.height << "\n";
            }
        }
        ~Holder() {
            if (getFpgaRuntimeFlags().log_stats) {
                std::cerr << getGlobalFpgaTelemetry().formatSummary() << "\n";
            }
        }
    };
    static Holder holder;
    return *holder.drv;
}

inline uint32_t nextFpgaFrameId() {
    static std::atomic<uint32_t> fid{0};
    return fid.fetch_add(1, std::memory_order_relaxed);
}

}  // namespace vslam_ps
