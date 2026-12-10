// ============================================================================
// kr260_hw_smoke.cpp
// Standalone C++17 on-board hardware smoke-test & latency benchmark CLI for
// the Kria KR260 PL (`vslam_pl_top_bd` via `/dev/mem` or UIO + XRT/`u-dma-buf`).
// ============================================================================

#include "fpga_vslam_driver.hpp"

extern "C" {
#include "orb_host.h"
#include "orb_match.h"
}

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

void printUsage(const char* argv0) {
    std::cout
        << "Usage: " << argv0 << " [mode] [options]\n"
        << "\nModes (pick one or more; default --probe):\n"
        << "  --probe                         Read PL IMG_DIM, EXT_CTRL, MAT_CTRL\n"
        << "  --extract-bench                 Run N frames through DMA0 + orb_extractor_ip\n"
        << "  --match-euroc <pair.bin>        Run EuRoC pair through DMA1 + orb_match_top (bit-exact check)\n"
        << "  --abort-test                    Issue CTRL[1] abortAll() and verify clean frame recovery\n"
        << "  --help                          Show this message and exit 0\n"
        << "\nOptions:\n"
        << "  --devmem                        Map PL/DMAs via /dev/mem (no .dtbo needed; requires sudo)\n"
        << "  --pl-phys <hex>                 PL base phys addr   (default 0xA0020000)\n"
        << "  --dma0-phys <hex>               DMA0 base phys addr (default 0xA0000000)\n"
        << "  --dma1-phys <hex>               DMA1 base phys addr (default 0xA0010000)\n"
        << "  --pl-uio <path>                 AXI-Lite UIO device (default env VSLAM_PL_UIO or /dev/uio2)\n"
        << "  --dma0-uio <path>               DMA0 UIO device     (default env VSLAM_DMA0_UIO or /dev/uio0)\n"
        << "  --dma1-uio <path>               DMA1 UIO device     (default env VSLAM_DMA1_UIO or /dev/uio1)\n"
        << "  --udmabuf <name>                u-dma-buf node name (default env VSLAM_UDMABUF or udmabuf0)\n"
        << "  --cma <auto|xrt|udmabuf>        CMA backend (default auto: udmabuf if present, else XRT)\n"
        << "  --cma-bytes <N>                 XRT CMA BO size in bytes (default 4194304)\n"
        << "  --xrt-dev <idx>                 XRT device index (default 0)\n"
        << "  --allow-64bit                   Disable <2 GB 32-bit DDR_LOW address guard\n"
        << "  --iters <N>                     Iterations for --extract-bench / --match-euroc (default 10)\n"
        << "  --thr <T>                       FAST threshold for --extract-bench (default vslam_cfg::FAST_THR)\n"
        << "  --dump <out.bin>                Save Buffer-A .bin from last --extract-bench frame\n";
}

std::vector<uint8_t> makeTexturedFrame(uint16_t w, uint16_t h) {
    std::vector<uint8_t> img(static_cast<size_t>(w) * h, 0u);
    for (uint16_t y = 0; y < h; ++y) {
        for (uint16_t x = 0; x < w; ++x) {
            const uint32_t cell = ((x / 12u) + (y / 12u)) & 1u;
            const uint32_t diag = ((x + y) / 7u) & 1u;
            const uint32_t grad = (static_cast<uint32_t>(x) * 3u + static_cast<uint32_t>(y) * 5u) & 0x3Fu;
            const uint32_t val = (cell ? 180u : 40u) + (diag ? 20u : 0u) + (grad >> 1);
            img[static_cast<size_t>(y) * w + x] = static_cast<uint8_t>(std::min<uint32_t>(255u, val));
        }
    }
    return img;
}

void printLatencySummary(const char* label, std::vector<double> ms) {
    if (ms.empty()) return;
    std::sort(ms.begin(), ms.end());
    const double sum = std::accumulate(ms.begin(), ms.end(), 0.0);
    const double mean = sum / static_cast<double>(ms.size());
    const double med = ms[ms.size() / 2u];
    const double fps = (med > 0.0) ? (1000.0 / med) : 0.0;
    std::cout << std::fixed << std::setprecision(3)
              << label << ": n=" << ms.size()
              << " min=" << ms.front() << " ms"
              << " med=" << med << " ms (" << std::setprecision(1) << fps << " FPS)"
              << std::setprecision(3)
              << " mean=" << mean << " ms"
              << " max=" << ms.back() << " ms\n";
}

}  // namespace

int main(int argc, char** argv) {
    vslam_pl::FpgaDriverConfig cfg = vslam_pl::FpgaDriverConfig::fromEnv();
    bool do_probe   = false;
    bool do_extract = false;
    bool do_match   = false;
    bool do_abort   = false;
    int  iters      = 10;
    int  thr        = vslam_cfg::FAST_THR;
    std::string euroc_bin;
    std::string dump_bin;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto needVal = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) {
                throw std::invalid_argument(std::string("Missing value for ") + flag);
            }
            return argv[++i];
        };
        if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        } else if (arg == "--probe") {
            do_probe = true;
        } else if (arg == "--extract-bench") {
            do_extract = true;
        } else if (arg == "--match-euroc") {
            do_match = true;
            euroc_bin = needVal("--match-euroc");
        } else if (arg == "--abort-test") {
            do_abort = true;
        } else if (arg == "--devmem") {
            cfg.use_devmem = true;
        } else if (arg == "--pl-phys") {
            cfg.pl_phys_addr = std::stoull(needVal("--pl-phys"), nullptr, 0);
        } else if (arg == "--dma0-phys") {
            cfg.dma0_phys_addr = std::stoull(needVal("--dma0-phys"), nullptr, 0);
        } else if (arg == "--dma1-phys") {
            cfg.dma1_phys_addr = std::stoull(needVal("--dma1-phys"), nullptr, 0);
        } else if (arg == "--pl-uio") {
            cfg.pl_uio = needVal("--pl-uio");
        } else if (arg == "--dma0-uio") {
            cfg.dma0_uio = needVal("--dma0-uio");
        } else if (arg == "--dma1-uio") {
            cfg.dma1_uio = needVal("--dma1-uio");
        } else if (arg == "--udmabuf") {
            cfg.udmabuf_name = needVal("--udmabuf");
        } else if (arg == "--cma") {
            cfg.cma_backend = needVal("--cma");
        } else if (arg == "--cma-bytes") {
            cfg.cma_size_bytes = static_cast<size_t>(std::stoull(needVal("--cma-bytes"), nullptr, 0));
        } else if (arg == "--xrt-dev") {
            cfg.xrt_device_idx = static_cast<uint32_t>(std::stoul(needVal("--xrt-dev"), nullptr, 0));
        } else if (arg == "--allow-64bit") {
            cfg.addr_32bit_only = false;
        } else if (arg == "--iters") {
            iters = std::max(1, std::stoi(needVal("--iters")));
        } else if (arg == "--thr") {
            thr = std::max(1, std::min(255, std::stoi(needVal("--thr"))));
        } else if (arg == "--dump") {
            dump_bin = needVal("--dump");
        } else {
            std::cerr << "Unknown argument: " << arg << "\n";
            printUsage(argv[0]);
            return 2;
        }
    }

    if (!do_probe && !do_extract && !do_match && !do_abort) {
        do_probe = true;
    }

    try {
        vslam_ps::FpgaVslamDriver drv(cfg);
        const vslam_ps::ProbeInfo info = drv.probe();

        if (do_probe) {
            std::cout << "[PROBE] IMG_DIM=" << info.width << "x" << info.height
                      << " ext_ctrl=0x" << std::hex << info.ext_ctrl
                      << " mat_ctrl=0x" << info.mat_ctrl
                      << " cma_phys=0x" << drv.dmaPhysBase() << std::dec
                      << " cma_bytes=" << drv.dmaSize() << "\n";
        }

        if (do_extract) {
            const std::vector<uint8_t> img = makeTexturedFrame(info.width, info.height);
            std::vector<double> times_ms;
            times_ms.reserve(static_cast<size_t>(iters));
            vslam_ps::FramePacket last_pkt;
            vslam_ps::ExtractStats st{};
            for (int k = 0; k < iters; ++k) {
                last_pkt = drv.extractFrame(
                    img.data(), info.width, info.height,
                    static_cast<uint32_t>(k), static_cast<uint64_t>(k) * 33333333ULL,
                    static_cast<uint8_t>(thr), &st);
                if (st.tlast_err || st.kp_ovf_mask != 0 || st.arb_ovf_mask != 0) {
                    throw std::runtime_error("Extractor error/overflow flags non-zero!");
                }
                times_ms.push_back(st.elapsed_ms);
            }
            printLatencySummary("[EXTRACT_BENCH]", times_ms);
            std::cout << "[EXTRACT_BENCH] last frame records=" << last_pkt.header.n_records
                      << " dropped=" << st.n_dropped
                      << " rx_bytes=" << st.rx_bytes << "\n";
            if (!dump_bin.empty()) {
                const std::vector<uint8_t> blob = vslam_ps::serializeBufferA(last_pkt);
                std::ofstream ofs(dump_bin, std::ios::binary);
                ofs.write(reinterpret_cast<const char*>(blob.data()),
                          static_cast<std::streamsize>(blob.size()));
                std::cout << "[EXTRACT_BENCH] wrote " << blob.size() << " B to " << dump_bin << "\n";
            }
        }

        if (do_match) {
            orb_pair p{};
            if (orb_pair_load(euroc_bin.c_str(), &p) != 0) {
                throw std::runtime_error("Failed to load EuRoC pair: " + euroc_bin);
            }
            std::vector<vslam_ps::MatcherFeature> train_feats(static_cast<size_t>(p.n2));
            for (int j = 0; j < p.n2; ++j) {
                vslam_ps::MatcherFeature f;
                f.x         = p.f2[j].x;
                f.y         = p.f2[j].y;
                f.angle_u16 = vslam_ps::angleU16FromDeg(p.f2[j].angle);
                f.level     = static_cast<uint8_t>(p.f2[j].octave);
                f.valid     = true;
                f.cell_x    = p.f2[j].cell_x;
                f.cell_y    = p.f2[j].cell_y;
                std::memcpy(f.desc.data(), p.f2[j].desc, 32);
                train_feats[static_cast<size_t>(j)] = f;
            }
            std::vector<vslam_ps::MatcherFeature> query_feats(static_cast<size_t>(p.n1));
            for (int i = 0; i < p.n1; ++i) {
                vslam_ps::MatcherFeature q;
                q.x         = p.prev[2 * i];
                q.y         = p.prev[2 * i + 1];
                q.angle_u16 = vslam_ps::angleU16FromDeg(p.f1[i].angle);
                q.level     = 0;
                q.valid     = (p.f1[i].octave == 0);
                std::memcpy(q.desc.data(), p.f1[i].desc, 32);
                query_feats[static_cast<size_t>(i)] = q;
            }
            vslam_ps::MatcherGridConfig gcfg;
            gcfg.grid_cols       = p.grid_cols;
            gcfg.grid_rows       = p.grid_rows;
            gcfg.min_x           = p.min_x;
            gcfg.min_y           = p.min_y;
            gcfg.grid_w_inv      = p.grid_w_inv;
            gcfg.grid_h_inv      = p.grid_h_inv;
            gcfg.use_grid_ranges = true;
            gcfg.require_in_grid = true;

            const vslam_ps::MatcherJob job = vslam_ps::packMatcherJob(
                train_feats, query_feats, gcfg,
                0.9f, static_cast<float>(p.window), ORB_TH_LOW, true, true, true, true);

            std::vector<double> times_ms;
            times_ms.reserve(static_cast<size_t>(iters));
            for (int k = 0; k < iters; ++k) {
                vslam_ps::MatchStats mst{};
                const auto res = drv.matchJob(job, true, &mst);
                if (static_cast<int>(mst.n_matches) != p.nm_orbslam) {
                    orb_pair_free(&p);
                    throw std::runtime_error("HW n_matches mismatch vs ORB-SLAM3!");
                }
                for (int i = 0; i < p.n1; ++i) {
                    if (res[static_cast<size_t>(i)].train_idx != p.m12[i]) {
                        orb_pair_free(&p);
                        throw std::runtime_error("HW match index mismatch vs ORB-SLAM3!");
                    }
                }
                times_ms.push_back(mst.elapsed_ms);
            }
            const int exp_nm = p.nm_orbslam;
            orb_pair_free(&p);
            printLatencySummary("[MATCH_EUROC]", times_ms);
            std::cout << "EUROC_HW_MATCH: PASS (" << exp_nm << "/" << exp_nm << " bit-exact)\n";
        }

        if (do_abort) {
            drv.abortAll();
            const auto post_info = drv.probe();
            const std::vector<uint8_t> img = makeTexturedFrame(post_info.width, post_info.height);
            vslam_ps::ExtractStats st{};
            (void)drv.extractFrame(img.data(), post_info.width, post_info.height, 999u, 999ULL,
                                   static_cast<uint8_t>(thr), &st);
            if (st.tlast_err) {
                throw std::runtime_error("Post-abort extractFrame reported tlast_err!");
            }
            std::cout << "[ABORT_TEST] PASS (recovered cleanly, records=" << st.n_records << ")\n";
        }
    } catch (const std::exception& e) {
        std::cerr << "KR260_HW_SMOKE ERROR: " << e.what() << "\n";
        return 1;
    }
    return 0;
}
