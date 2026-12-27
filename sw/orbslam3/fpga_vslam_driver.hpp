// ============================================================================
// fpga_vslam_driver.hpp
// Thread-safe C++17 PS driver & Buffer-A/B codecs for Kria KR260 / K26 SOM.
// Zero external dependencies (C++17 STL + POSIX open/mmap/close only).
// ============================================================================
#pragma once

#include "pl_interface_contract.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace vslam_ps {

// ---- Core Protocol Data Types ----------------------------------------------

struct KeypointRecord {
    float                   x         = 0.0f;
    float                   y         = 0.0f;
    uint8_t                 level     = 0;
    bool                    valid     = true;
    uint16_t                score     = 0;
    uint16_t                angle_u16 = 0;  // 65536 == 360 deg
    std::array<uint8_t, 32> desc{};         // 256-bit rBRIEF (little-endian bytes)
};

struct FrameHeader {
    uint16_t                version      = vslam_cfg::FMT_VER;
    uint32_t                frame_id     = 0;
    uint32_t                n_records    = 0;
    uint64_t                timestamp_ns = 0;
    uint16_t                width        = 0;
    uint16_t                height       = 0;
    uint16_t                n_dropped    = 0;
    uint16_t                status       = 0;
    std::array<uint16_t, 8> level_counts{};
};

struct FramePacket {
    FrameHeader                 header;
    std::vector<KeypointRecord> keypoints;
};

struct ProbeInfo {
    uint16_t width    = 0;
    uint16_t height   = 0;
    uint32_t ext_ctrl = 0;
    uint32_t mat_ctrl = 0;
};

struct ExtractStats {
    double   elapsed_ms   = 0.0;
    uint32_t rx_bytes     = 0;
    uint32_t n_records    = 0;
    uint32_t n_dropped    = 0;
    uint32_t n_pixels     = 0;
    uint8_t  kp_ovf_mask  = 0;
    uint8_t  arb_ovf_mask = 0;
    bool     tlast_err    = false;
};

struct MatchResult {
    int32_t  train_idx = -1;  // -1 when raw PL index == 0xFFFF
    uint16_t dist      = static_cast<uint16_t>(vslam_cfg::MATCH_DIST_NONE);
};

struct MatchStats {
    double   elapsed_ms = 0.0;
    uint32_t n_train    = 0;
    uint32_t n_query    = 0;
    uint32_t n_matches  = 0;
    bool     cfg_clamp  = false;
};

struct MatcherFeature {
    float                   x         = 0.0f;
    float                   y         = 0.0f;
    uint16_t                angle_u16 = 0;
    uint8_t                 level     = 0;
    uint8_t                 min_level = 0;
    uint8_t                 max_level = 0;
    bool                    valid     = true;
    int32_t                 cell_x    = -1;  // -1 => auto from width/grid_cols (or skip if require_in_grid)
    int32_t                 cell_y    = -1;
    std::array<uint8_t, 32> desc{};
};

struct MatcherGridConfig {
    uint16_t img_w           = vslam_cfg::IMG_W;
    uint16_t img_h           = vslam_cfg::IMG_H;
    int32_t  grid_cols       = vslam_cfg::BUF_B_GRID_W;
    int32_t  grid_rows       = vslam_cfg::BUF_B_GRID_H;
    float    min_x           = 0.0f;
    float    min_y           = 0.0f;
    float    grid_w_inv      = 0.0f;  // 0 => auto grid_cols / img_w
    float    grid_h_inv      = 0.0f;  // 0 => auto grid_rows / img_h
    bool     use_grid_ranges = true;
    bool     require_in_grid = false;
};

struct MatcherJob {
    uint32_t              n_train      = 0;
    uint32_t              n_query      = 0;
    uint32_t              th_dist      = vslam_cfg::MATCH_TH_DIST;
    bool                  one_to_one   = (vslam_cfg::MATCH_ONE_TO_ONE != 0);
    bool                  check_orient = (vslam_cfg::MATCH_CHECK_ORIENT != 0);
    std::vector<uint64_t> stream_u64;
    std::vector<int32_t>  sorted_train_indices;
};

// ---- Abstract Hardware Transport Interfaces (Injectable for Testing) -------

class IMmio {
public:
    virtual ~IMmio() = default;
    virtual uint32_t read32(uint32_t offset) = 0;
    virtual void     write32(uint32_t offset, uint32_t value) = 0;
};

class IDmaBuffer {
public:
    virtual ~IDmaBuffer() = default;
    virtual uint8_t* data() = 0;
    virtual uint64_t physAddr() const = 0;
    virtual size_t   size() const = 0;
};

class UioMmio final : public IMmio {
public:
    UioMmio(const std::string& dev_path, size_t map_size);
    ~UioMmio() override;
    UioMmio(const UioMmio&) = delete;
    UioMmio& operator=(const UioMmio&) = delete;

    uint32_t read32(uint32_t offset) override;
    void     write32(uint32_t offset, uint32_t value) override;

private:
    int     fd_       = -1;
    void*   map_base_ = nullptr;
    size_t  map_size_ = 0;
};

class DevMemMmio final : public IMmio {
public:
    DevMemMmio(uint64_t phys_addr, size_t map_size);
    ~DevMemMmio() override;
    DevMemMmio(const DevMemMmio&) = delete;
    DevMemMmio& operator=(const DevMemMmio&) = delete;

    uint32_t read32(uint32_t offset) override;
    void     write32(uint32_t offset, uint32_t value) override;

private:
    int     fd_       = -1;
    void*   map_base_ = nullptr;
    size_t  map_len_  = 0;
    size_t  page_off_ = 0;
    size_t  map_size_ = 0;
};

class UdmaBuf final : public IDmaBuffer {
public:
    explicit UdmaBuf(const std::string& name);
    ~UdmaBuf() override;
    UdmaBuf(const UdmaBuf&) = delete;
    UdmaBuf& operator=(const UdmaBuf&) = delete;

    uint8_t* data() override { return static_cast<uint8_t*>(map_base_); }
    uint64_t physAddr() const override { return phys_addr_; }
    size_t   size() const override { return size_; }

private:
    int      fd_        = -1;
    void*    map_base_  = nullptr;
    size_t   size_      = 0;
    uint64_t phys_addr_ = 0;
};

class XrtDmaBuf final : public IDmaBuffer {
public:
    explicit XrtDmaBuf(
        size_t size_bytes = 4u * 1024u * 1024u,
        uint32_t device_idx = 0u,
        uint32_t flags = 0u,
        const char* lib_override = nullptr);
    ~XrtDmaBuf() override;
    XrtDmaBuf(const XrtDmaBuf&) = delete;
    XrtDmaBuf& operator=(const XrtDmaBuf&) = delete;

    uint8_t* data() override { return static_cast<uint8_t*>(map_base_); }
    uint64_t physAddr() const override { return phys_addr_; }
    size_t   size() const override { return size_; }

private:
    void cleanup() noexcept;

    void*    dl_handle_ = nullptr;
    void*    xrt_dev_   = nullptr;
    void*    map_base_  = nullptr;
    uint32_t bo_handle_ = 0xFFFFFFFFu;
    size_t   size_      = 0;
    uint64_t phys_addr_ = 0;

    void*    fn_close_    = nullptr;
    void*    fn_free_bo_  = nullptr;
    void*    fn_unmap_bo_ = nullptr;
};

// ---- Pure Protocol Codecs & PS Feature Helpers -----------------------------

bool parseBufferA(const uint8_t* data, size_t len, FramePacket& out, std::string* err = nullptr);
std::vector<uint8_t> serializeBufferA(const FramePacket& pkt);

std::vector<KeypointRecord> distributeOctTree(
    const std::vector<KeypointRecord>& in,
    uint16_t width,
    uint16_t height,
    size_t max_features);

void applySparseHarrisRescore(
    const uint8_t* gray,
    uint16_t width,
    uint16_t height,
    std::vector<KeypointRecord>& keypoints);

std::array<uint16_t, vslam_cfg::MATCH_LIM_LEN> buildRatioTable(float ratio);

bool tryPackSignedQ11_8(float val, uint32_t& out);
uint32_t packSignedQ11_8(float val);
uint32_t packUnsignedQ12_8(float val);

inline uint16_t angleU16FromDeg(float deg) {
    if (!std::isfinite(deg)) return 0u;
    float scaled = deg * (65536.0f / 360.0f);
    int32_t v = static_cast<int32_t>(scaled < 0.0f ? (scaled - 0.5f) : (scaled + 0.5f));
    return static_cast<uint16_t>(v & 0xFFFF);
}

inline float angleDegFromU16(uint16_t angle_u16) {
    return (static_cast<float>(angle_u16) * 360.0f) / 65536.0f;
}

MatcherJob packMatcherJob(
    const std::vector<MatcherFeature>& train_feats,
    const std::vector<MatcherFeature>& query_feats,
    const MatcherGridConfig& grid,
    float ratio = vslam_cfg::MATCH_INIT_RATIO,
    float win_r = static_cast<float>(vslam_cfg::MATCH_WIN_R),
    uint32_t th_dist = vslam_cfg::MATCH_TH_DIST,
    bool one_to_one = (vslam_cfg::MATCH_ONE_TO_ONE != 0),
    bool check_orient = (vslam_cfg::MATCH_CHECK_ORIENT != 0),
    bool use_window = true,
    bool same_level_only = true);

// ---- KR260 PL Hardware Driver ----------------------------------------------

class FpgaVslamDriver {
public:
    explicit FpgaVslamDriver(const vslam_pl::FpgaDriverConfig& cfg = vslam_pl::FpgaDriverConfig::fromEnv());
    FpgaVslamDriver(
        std::unique_ptr<IMmio> pl,
        std::unique_ptr<IMmio> dma0,
        std::unique_ptr<IMmio> dma1,
        std::unique_ptr<IDmaBuffer> dma_buf,
        bool addr_32bit_only = true,
        uint32_t timeout_ms = 2000u);
    ~FpgaVslamDriver();

    FpgaVslamDriver(const FpgaVslamDriver&) = delete;
    FpgaVslamDriver& operator=(const FpgaVslamDriver&) = delete;

    uint16_t imgWidth() const { return img_w_; }
    uint16_t imgHeight() const { return img_h_; }
    uint64_t dmaPhysBase() const { return dma_buf_ ? dma_buf_->physAddr() : 0ULL; }
    size_t   dmaSize() const { return dma_buf_ ? dma_buf_->size() : 0u; }

    ProbeInfo probe();

    FramePacket extractFrame(
        const uint8_t* gray_u8,
        uint16_t width,
        uint16_t height,
        uint32_t frame_id = 0,
        uint64_t timestamp_ns = 0,
        uint8_t thr = vslam_cfg::FAST_THR,
        ExtractStats* stats_out = nullptr,
        uint32_t tile_cfg = 0u);

    std::vector<MatchResult> matchJob(
        const MatcherJob& job,
        bool unmap_train = true,
        MatchStats* stats_out = nullptr);

    void abortAll();

private:
    struct DmaSlice {
        uint8_t* ptr  = nullptr;
        uint64_t phys = 0;
        size_t   size = 0;
    };

    void initAndPartition();
    void checkDmaRange(uint64_t phys, size_t nbytes, const char* who) const;
    void resetDma(IMmio& dma, const char* name);
    bool abortEngineAndResetDma(
        uint32_t ctrl_reg,
        uint32_t abort_bit,
        uint32_t busy_mask,
        IMmio& dma,
        const DmaSlice& scratch_s2mm,
        const char* dma_name,
        bool throw_on_timeout);
    void armS2mm(IMmio& dma, const DmaSlice& dst, uint32_t max_bytes, const char* name);
    void startMm2s(IMmio& dma, const DmaSlice& src, uint32_t nbytes, const char* name);
    void waitMm2s(IMmio& dma, const char* name);
    uint32_t waitS2mm(IMmio& dma, const char* name);

    std::unique_ptr<IMmio>      pl_;
    std::unique_ptr<IMmio>      dma0_;
    std::unique_ptr<IMmio>      dma1_;
    std::unique_ptr<IDmaBuffer> dma_buf_;

    bool     addr_32bit_only_ = true;
    uint32_t timeout_ms_      = 2000u;
    uint16_t img_w_           = 0;
    uint16_t img_h_           = 0;
    uint32_t last_tile_cfg_   = 0u;

    DmaSlice slice_pix_{};
    DmaSlice slice_buf_a_{};
    DmaSlice slice_buf_b_{};
    DmaSlice slice_match_{};

    struct PlPluginState;
    std::unique_ptr<PlPluginState> plugin_;

    std::mutex dma0_mtx_;
    std::mutex dma1_mtx_;
};

}  // namespace vslam_ps
