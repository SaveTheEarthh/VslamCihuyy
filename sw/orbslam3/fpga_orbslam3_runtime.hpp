// ============================================================================
// fpga_orbslam3_runtime.hpp
// Header-only runtime configuration, lazy FpgaVslamDriver singleton, and
// lightweight telemetry for toggling CPU vs KR260 FPGA paths inside ORB-SLAM3
// via environment variables (no recompilation needed between CPU & FPGA runs):
//   VSLAM_USE_FPGA=0|1          (master switch; default 0 = CPU)
//   VSLAM_USE_FPGA_EXTRACT=0|1  (optional per-stage override for DMA0)
//   VSLAM_USE_FPGA_MATCH=0|1    (optional per-stage override for DMA1)
//   VSLAM_FPGA_STATS=0|1        (print telemetry summary on exit)
// ============================================================================
#pragma once

#include "fpga_vslam_driver.hpp"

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

}  // namespace detail

struct FpgaRuntimeFlags {
    bool use_extract = false;
    bool use_match   = false;
    bool log_stats   = false;

    static FpgaRuntimeFlags fromEnv() {
        FpgaRuntimeFlags flags;
        const bool master = detail::parseEnvBool(std::getenv("VSLAM_USE_FPGA"), false);
        flags.use_extract = detail::parseEnvBool(std::getenv("VSLAM_USE_FPGA_EXTRACT"), master);
        flags.use_match   = detail::parseEnvBool(std::getenv("VSLAM_USE_FPGA_MATCH"), master);
        flags.log_stats   = detail::parseEnvBool(std::getenv("VSLAM_FPGA_STATS"), master);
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

    void reset() {
        std::lock_guard<std::mutex> lk(mu_);
        extract_calls_   = 0;
        extract_ms_sum_  = 0.0;
        extract_kps_sum_ = 0;
        extract_hw_errs_ = 0;
        match_calls_     = 0;
        match_ms_sum_    = 0.0;
        match_pairs_sum_ = 0;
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
        return os.str();
    }

private:
    mutable std::mutex mu_;
    uint64_t extract_calls_   = 0;
    double   extract_ms_sum_  = 0.0;
    uint64_t extract_kps_sum_ = 0;
    uint64_t extract_hw_errs_ = 0;
    uint64_t match_calls_     = 0;
    double   match_ms_sum_    = 0.0;
    uint64_t match_pairs_sum_ = 0;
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
