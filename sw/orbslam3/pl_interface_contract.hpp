// ============================================================================
// pl_interface_contract.hpp
// Single C++ header encoding the PS<->PL register & DMA ABI derived from:
//   - impl/VSLAM/VSLAM.srcs/sources_1/bd/vslam_bd/vslam_bd.bd
//   - hw/frontend_top/rtl/vslam_pl_top.sv
//   - hw/frontend_top/rtl/orb_extractor_ip.sv
//   - hw/matcher/rtl/orb_match_top.sv
//   - common/rtl/vslam_cfg_pkg.sv (via vslam_cfg_gen.hpp)
// ============================================================================
#pragma once

#include "vslam_cfg_gen.hpp"

#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <string>

namespace vslam_pl {

// ---- Default Vivado Block Design Physical Base Addresses -------------------
constexpr uint64_t DEFAULT_DMA0_BASE = 0xA0000000ULL;
constexpr uint64_t DEFAULT_DMA1_BASE = 0xA0010000ULL;
constexpr uint64_t DEFAULT_PL_BASE   = 0xA0020000ULL;
constexpr uint64_t DDR_LOW_32B_LIMIT = 0x80000000ULL;  // 2 GB boundary for 32-bit DMA

// ---- Extractor AXI4-Lite Register Offsets (orb_extractor_ip.sv @ +0x000) ---
constexpr uint32_t EXT_REG_CTRL     = 0x000u;
constexpr uint32_t EXT_REG_THR      = 0x004u;
constexpr uint32_t EXT_REG_FRAME_ID = 0x008u;
constexpr uint32_t EXT_REG_TS_LO    = 0x00Cu;
constexpr uint32_t EXT_REG_TS_HI    = 0x010u;
constexpr uint32_t EXT_REG_STATUS   = 0x014u;
constexpr uint32_t EXT_REG_N_PIXELS = 0x018u;
constexpr uint32_t EXT_REG_IMG_DIM  = 0x01Cu;
constexpr uint32_t EXT_REG_ERR_STAT = 0x020u;
constexpr uint32_t EXT_REG_TILE_CFG = 0x024u;

constexpr uint32_t EXT_CTRL_START     = 1u << 0;
constexpr uint32_t EXT_CTRL_ABORT     = 1u << 1;
constexpr uint32_t EXT_STAT_BUSY      = 1u << 0;
constexpr uint32_t EXT_STAT_DONE      = 1u << 1;
constexpr uint32_t EXT_STAT_KP_OVF    = 1u << 2;
constexpr uint32_t EXT_STAT_ARB_OVF   = 1u << 3;
constexpr uint32_t EXT_STAT_TLAST_ERR = 1u << 4;
constexpr uint32_t EXT_TILE_CFG_EN    = 1u << 16;

inline uint32_t packTileCfg(bool en, uint8_t max_hi, uint8_t max_lo, uint8_t thr_lo) {
    if (!en) return 0u;
    return EXT_TILE_CFG_EN
         | (static_cast<uint32_t>(max_hi & 0xFu) << 12)
         | (static_cast<uint32_t>(max_lo & 0xFu) << 8)
         | static_cast<uint32_t>(thr_lo);
}

// ---- Matcher AXI4-Lite Register Offsets (orb_match_top.sv @ +0x100) -------
constexpr uint32_t MAT_REG_CTRL      = 0x100u;
constexpr uint32_t MAT_REG_N_TRAIN   = 0x104u;
constexpr uint32_t MAT_REG_N_QUERY   = 0x108u;
constexpr uint32_t MAT_REG_TH_DIST   = 0x10Cu;
constexpr uint32_t MAT_REG_FLAGS     = 0x110u;
constexpr uint32_t MAT_REG_N_MATCHES = 0x114u;

constexpr uint32_t MAT_CTRL_START     = 1u << 0;
constexpr uint32_t MAT_CTRL_ABORT     = 1u << 1;
constexpr uint32_t MAT_STAT_BUSY      = 1u << 0;
constexpr uint32_t MAT_STAT_DONE      = 1u << 1;
constexpr uint32_t MAT_STAT_CFG_CLAMP = 1u << 2;
constexpr uint32_t MAT_FLAG_ONE2ONE   = 1u << 0;
constexpr uint32_t MAT_FLAG_ORIENT    = 1u << 1;

// ---- Xilinx AXI DMA v7.1 Simple Mode Register Offsets (PG021) --------------
constexpr uint32_t DMA_MM2S_DMACR  = 0x00u;
constexpr uint32_t DMA_MM2S_DMASR  = 0x04u;
constexpr uint32_t DMA_MM2S_SA     = 0x18u;
constexpr uint32_t DMA_MM2S_SA_MSB = 0x1Cu;
constexpr uint32_t DMA_MM2S_LENGTH = 0x28u;

constexpr uint32_t DMA_S2MM_DMACR  = 0x30u;
constexpr uint32_t DMA_S2MM_DMASR  = 0x34u;
constexpr uint32_t DMA_S2MM_DA     = 0x48u;
constexpr uint32_t DMA_S2MM_DA_MSB = 0x4Cu;
constexpr uint32_t DMA_S2MM_LENGTH = 0x58u;

constexpr uint32_t DMA_CR_RUNSTOP  = 1u << 0;
constexpr uint32_t DMA_CR_RESET    = 1u << 2;
constexpr uint32_t DMA_SR_HALTED   = 1u << 0;
constexpr uint32_t DMA_SR_IDLE     = 1u << 1;
constexpr uint32_t DMA_SR_ERR_MASK = (1u << 4) | (1u << 5) | (1u << 6);
constexpr uint32_t DMA_SR_IOC_IRQ  = 1u << 12;
constexpr uint32_t DMA_SR_ERR_IRQ  = 1u << 14;

// ---- Runtime Driver Configuration (overridable via env vars or CLI) --------
struct FpgaDriverConfig {
    std::string pl_uio          = "/dev/uio2";
    std::string dma0_uio        = "/dev/uio0";
    std::string dma1_uio        = "/dev/uio1";
    std::string udmabuf_name    = "udmabuf0";
    std::string cma_backend     = "auto";              // "auto" (udmabuf if present, else xrt), "xrt", "udmabuf"
    size_t      cma_size_bytes  = 4u * 1024u * 1024u;  // 4 MiB default for XrtDmaBuf
    uint32_t    xrt_device_idx  = 0u;
    bool        use_devmem      = false;
    uint64_t    pl_phys_addr    = DEFAULT_PL_BASE;
    uint64_t    dma0_phys_addr  = DEFAULT_DMA0_BASE;
    uint64_t    dma1_phys_addr  = DEFAULT_DMA1_BASE;
    bool        addr_32bit_only = true;
    uint32_t    timeout_ms      = 2000u;
    std::string pl_backend      = "fpga";  // "fpga" | "cuda" | "cpu"
    std::string pl_lib_path     = "";      // explicit path to libvslam_cuda_pl.so / libvslam_cpu_pl.so
    uint16_t    pl_width        = static_cast<uint16_t>(vslam_cfg::IMG_W);
    uint16_t    pl_height       = static_cast<uint16_t>(vslam_cfg::IMG_H);

    static FpgaDriverConfig fromEnv() {
        FpgaDriverConfig cfg;
        auto parseBool = [](const char* v) -> bool {
            std::string s(v);
            for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            return (s == "1" || s == "true" || s == "yes" || s == "on");
        };
        if (const char* v = std::getenv("VSLAM_PL_UIO"))    { if (*v) cfg.pl_uio = v; }
        if (const char* v = std::getenv("VSLAM_DMA0_UIO"))  { if (*v) cfg.dma0_uio = v; }
        if (const char* v = std::getenv("VSLAM_DMA1_UIO"))  { if (*v) cfg.dma1_uio = v; }
        if (const char* v = std::getenv("VSLAM_UDMABUF"))     { if (*v) cfg.udmabuf_name = v; }
        if (const char* v = std::getenv("VSLAM_CMA_BACKEND")) {
            if (*v) {
                std::string s(v);
                for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
                cfg.cma_backend = s;
            }
        }
        if (const char* v = std::getenv("VSLAM_CMA_BYTES"))   { if (*v) cfg.cma_size_bytes = static_cast<size_t>(std::stoull(v, nullptr, 0)); }
        if (const char* v = std::getenv("VSLAM_XRT_DEV"))     { if (*v) cfg.xrt_device_idx = static_cast<uint32_t>(std::stoul(v, nullptr, 0)); }
        if (const char* v = std::getenv("VSLAM_USE_DEVMEM"))  { if (*v) cfg.use_devmem = parseBool(v); }
        if (const char* v = std::getenv("VSLAM_PL_PHYS"))   { if (*v) cfg.pl_phys_addr = std::stoull(v, nullptr, 0); }
        if (const char* v = std::getenv("VSLAM_DMA0_PHYS")) { if (*v) cfg.dma0_phys_addr = std::stoull(v, nullptr, 0); }
        if (const char* v = std::getenv("VSLAM_DMA1_PHYS")) { if (*v) cfg.dma1_phys_addr = std::stoull(v, nullptr, 0); }
        if (const char* v = std::getenv("VSLAM_DMA_32BIT")) { if (*v) cfg.addr_32bit_only = parseBool(v); }
        if (const char* v = std::getenv("VSLAM_PL_BACKEND")) {
            if (*v) {
                std::string s(v);
                for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
                cfg.pl_backend = s;
            }
        }
        if (const char* v = std::getenv("VSLAM_PL_LIB")) { if (*v) cfg.pl_lib_path = v; }
        if (const char* v = std::getenv("VSLAM_PL_W"))   { if (*v) cfg.pl_width  = static_cast<uint16_t>(std::stoul(v, nullptr, 0)); }
        if (const char* v = std::getenv("VSLAM_PL_H"))   { if (*v) cfg.pl_height = static_cast<uint16_t>(std::stoul(v, nullptr, 0)); }
        return cfg;
    }
};

}  // namespace vslam_pl
