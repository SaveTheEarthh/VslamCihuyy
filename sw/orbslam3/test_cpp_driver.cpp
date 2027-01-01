// ============================================================================
// test_cpp_driver.cpp
// Self-checking C++17 verification suite (Tests 1-5) for the Track-2 KR260
// PS driver, Buffer-A/B codecs, OctTree culling, and EuRoC bit-exact parity.
// ============================================================================

#include "fpga_orbslam3_runtime.hpp"
#include "fpga_vslam_driver.hpp"

extern "C" {
#include "orb_host.h"
#include "orb_match.h"
}

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

std::vector<uint8_t> readBinaryFile(const std::string& path) {
    std::ifstream ifs(path, std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) {
        throw std::runtime_error("Failed to open binary file: " + path);
    }
    const auto sz = ifs.tellg();
    ifs.seekg(0, std::ios::beg);
    std::vector<uint8_t> buf(static_cast<size_t>(sz));
    if (sz > 0 && !ifs.read(reinterpret_cast<char*>(buf.data()), sz)) {
        throw std::runtime_error("Failed to read binary file: " + path);
    }
    return buf;
}

std::string descToBigEndianHex(const std::array<uint8_t, 32>& desc_le) {
    static const char kHex[] = "0123456789abcdef";
    std::string out(64, '0');
    for (size_t i = 0; i < 32; ++i) {
        const uint8_t b = desc_le[31u - i];
        out[2u * i]      = kHex[(b >> 4) & 0xFu];
        out[2u * i + 1u] = kHex[b & 0xFu];
    }
    return out;
}

uint16_t angleU16FromQuadSec(int quad, int sector, int n_sect = vslam_cfg::N_SECT) {
    int sec_bits = 0;
    int tmp = std::max(4, n_sect) / 4;
    while (tmp > 1) {
        tmp >>= 1;
        ++sec_bits;
    }
    const int sec_mask = (1 << sec_bits) - 1;
    const int shift    = 14 - sec_bits;
    const int half     = (shift > 0) ? (1 << (shift - 1)) : 0;
    const int q        = quad & 0x3;
    const int s        = sector & sec_mask;
    int bin_idx        = 0;
    if (q == 1)      bin_idx = (0 << sec_bits) | s;
    else if (q == 0) bin_idx = (1 << sec_bits) | ((~s) & sec_mask);
    else if (q == 3) bin_idx = (2 << sec_bits) | s;
    else             bin_idx = (3 << sec_bits) | ((~s) & sec_mask);
    return static_cast<uint16_t>((bin_idx << shift) | half);
}

// ---- Test 1: Auto-generated vslam_cfg_gen.hpp Parity -----------------------
void test1ConfigParity() {
    assert(vslam_cfg::MAGIC_ORBK == 0x4B42524Fu);
    assert(vslam_cfg::FMT_VER == 0x0001u);
    assert(vslam_cfg::HEADER_BYTES == 64u);
    assert(vslam_cfg::RECORD_BYTES == 40u);
    assert(vslam_cfg::BUF_B_COORD_INT_BITS == 11);
    assert(vslam_cfg::BUF_B_COORD_FRAC_BITS == 8);
    assert(vslam_cfg::REC_AW == 13);
    assert(vslam_cfg::MAX_RECORDS == 8192u);
    assert(vslam_cfg::PYR_LEVELS == 4);
    const vslam_pl::FpgaDriverConfig dcfg;
    assert(!dcfg.use_devmem);
    assert(dcfg.cma_backend == "auto");
    assert(dcfg.cma_size_bytes == 4u * 1024u * 1024u);
    assert(dcfg.xrt_device_idx == 0u);
    assert(dcfg.pl_phys_addr == 0xA0020000ULL);
    assert(dcfg.dma0_phys_addr == 0xA0000000ULL);
    assert(dcfg.dma1_phys_addr == 0xA0010000ULL);
    std::cout << "[PASS] Test 1: vslam_cfg_gen.hpp constants match SV/RTL contract\n";
}

// ---- Test 2: Buffer-A Parse & Round-Trip vs Real RTL -----------------------
void test2BufferARoundTrip() {
    const std::string bin_path = "../host/data/frame0_rtl.bin";
    const std::string txt_path = "../../hw/frontend_top/sim/hw_sys_features.txt";

    const std::vector<uint8_t> raw = readBinaryFile(bin_path);
    vslam_ps::FramePacket pkt;
    std::string err;
    const bool ok = vslam_ps::parseBufferA(raw.data(), raw.size(), pkt, &err);
    assert(ok && err.empty());
    assert(pkt.header.n_records == 459u);
    assert(pkt.header.n_dropped == 0u);

    std::ifstream ifs(txt_path);
    assert(ifs.is_open());
    struct TxtRow { int lvl, x, y, sc, q, sec; std::string dhex; };
    std::vector<TxtRow> rows;
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        std::istringstream iss(line);
        TxtRow r{};
        if (iss >> r.lvl >> r.x >> r.y >> r.sc >> r.q >> r.sec >> r.dhex) {
            for (char& c : r.dhex) {
                c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            }
            rows.push_back(r);
        }
    }
    assert(rows.size() == pkt.keypoints.size());

    for (size_t i = 0; i < rows.size(); ++i) {
        const auto& kp = pkt.keypoints[i];
        const auto& r  = rows[i];
        assert(kp.valid);
        assert(kp.level == r.lvl);
        assert(static_cast<int>(kp.x) == r.x);
        assert(static_cast<int>(kp.y) == r.y);
        assert(kp.score == r.sc);
        assert(kp.angle_u16 == angleU16FromQuadSec(r.q, r.sec));
        assert(descToBigEndianHex(kp.desc) == r.dhex);
    }

    // Re-serialize and confirm byte-for-byte identical to frame0_rtl.bin
    const std::vector<uint8_t> re = vslam_ps::serializeBufferA(pkt);
    assert(re == raw);

    // Negative tests: bad magic & truncated buffer
    std::vector<uint8_t> bad_magic = raw;
    bad_magic[0] ^= 0xFFu;
    vslam_ps::FramePacket dummy;
    assert(!vslam_ps::parseBufferA(bad_magic.data(), bad_magic.size(), dummy, &err));
    assert(!vslam_ps::parseBufferA(raw.data(), 32u, dummy, &err));
    assert(!vslam_ps::parseBufferA(raw.data(), raw.size() - 8u, dummy, &err));

    std::cout << "[PASS] Test 2: Buffer-A parse & round-trip bit-exact vs frame0_rtl.bin (459 records)\n";
}

// ---- Test 3: Buffer-B Packing & EuRoC MH_01 Bit-Exact Match Parity ---------
void test3EurocBufferBParity() {
    orb_pair p{};
    const char* pair_path = "../../hw/matcher/sim/data/mh01_300_1.bin";
    assert(orb_pair_load(pair_path, &p) == 0);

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

    // Unpack wire stream_u64 and feed directly into golden C orb_match_ref()
    const size_t lim_len = static_cast<size_t>(vslam_cfg::MATCH_LIM_LEN);
    std::vector<uint16_t> ratio_lim(lim_len);
    for (size_t i = 0; i < lim_len; ++i) {
        ratio_lim[i] = static_cast<uint16_t>(job.stream_u64[i] & 0x1FFULL);
    }

    std::vector<uint64_t> t_desc(4u * job.n_train);
    std::vector<uint64_t> t_meta(job.n_train);
    for (uint32_t j = 0; j < job.n_train; ++j) {
        const size_t base = lim_len + 5u * j;
        for (int w = 0; w < 4; ++w) t_desc[4u * j + w] = job.stream_u64[base + w];
        t_meta[j] = job.stream_u64[base + 4u];
    }

    std::vector<uint64_t> q_desc(4u * job.n_query);
    std::vector<uint64_t> q_meta(2u * job.n_query);
    for (uint32_t i = 0; i < job.n_query; ++i) {
        const size_t base = lim_len + 5u * job.n_train + 6u * i;
        for (int w = 0; w < 4; ++w) q_desc[4u * i + w] = job.stream_u64[base + w];
        q_meta[2u * i]      = job.stream_u64[base + 4u];
        q_meta[2u * i + 1u] = job.stream_u64[base + 5u];
    }

    std::vector<int32_t> match_out(job.n_query, -1);
    std::vector<int32_t> dist_out(job.n_query, ORB_DIST_NONE);
    const int nm = orb_match_ref(
        t_desc.data(), t_meta.data(), static_cast<int>(job.n_train),
        q_desc.data(), q_meta.data(), static_cast<int>(job.n_query),
        static_cast<int>(job.th_dist), ratio_lim.data(), 1, 1,
        match_out.data(), dist_out.data());

    assert(nm == p.nm_orbslam);
    for (int i = 0; i < p.n1; ++i) {
        const int32_t mapped = (match_out[static_cast<size_t>(i)] < 0)
            ? -1
            : job.sorted_train_indices[static_cast<size_t>(match_out[static_cast<size_t>(i)])];
        assert(mapped == p.m12[i]);
    }
    orb_pair_free(&p);
    std::cout << "[PASS] Test 3: C++ Buffer-B packing bit-exact vs EuRoC MH_01 (" << nm << "/" << nm << " matches)\n";
}

// ---- Test 4: Fake-MMIO/DMA Hardware Protocol Proof -------------------------
struct WriteOp {
    std::string who;
    uint32_t    off;
    uint32_t    val;
};

class HeapDmaBuf final : public vslam_ps::IDmaBuffer {
public:
    HeapDmaBuf(size_t sz, uint64_t phys) : buf_(sz, 0), phys_(phys) {}
    uint8_t* data() override { return buf_.data(); }
    uint64_t physAddr() const override { return phys_; }
    size_t   size() const override { return buf_.size(); }
    void     setPhys(uint64_t p) { phys_ = p; }

private:
    std::vector<uint8_t> buf_;
    uint64_t             phys_;
};

class FakeMmio final : public vslam_ps::IMmio {
public:
    FakeMmio(
        std::string name,
        std::vector<WriteOp>* log,
        HeapDmaBuf* dma_buf,
        FakeMmio* pl_peer,
        std::vector<uint8_t> fake_buf_a,
        std::vector<uint8_t> fake_match_bytes)
        : name_(std::move(name)),
          log_(log),
          dma_buf_(dma_buf),
          pl_peer_(pl_peer),
          fake_buf_a_(std::move(fake_buf_a)),
          fake_match_bytes_(std::move(fake_match_bytes)) {}

    std::map<uint32_t, uint32_t> regs;
    FakeMmio* dma0_peer           = nullptr;
    FakeMmio* dma1_peer           = nullptr;
    bool      enforce_busy_abort   = false;
    int       ext_abort_polls      = 0;
    int       mat_abort_polls      = 0;
    bool      ext_abort_written    = false;
    bool      mat_abort_written    = false;
    int       stale_mm2s_polls     = 0;
    int       stale_s2mm_polls     = 0;
    bool      inject_mm2s_err_once = false;
    bool      inject_s2mm_err_once = false;

    uint32_t read32(uint32_t offset) override {
        if (name_ == "dma0" || name_ == "dma1") {
            if (offset == vslam_pl::DMA_MM2S_DMASR && stale_mm2s_polls > 0) {
                --stale_mm2s_polls;
                if (stale_mm2s_polls == 0) {
                    regs[vslam_pl::DMA_MM2S_DMASR] |= vslam_pl::DMA_SR_IOC_IRQ;
                }
            } else if (offset == vslam_pl::DMA_S2MM_DMASR && stale_s2mm_polls > 0) {
                --stale_s2mm_polls;
                if (stale_s2mm_polls == 0) {
                    if (name_ == "dma0") {
                        completeDma0();
                    } else {
                        completeDma1();
                    }
                }
            }
        } else if (name_ == "pl") {
            if (offset == vslam_pl::EXT_REG_CTRL && ext_abort_written && ext_abort_polls > 0) {
                assert(dma0_peer != nullptr);
                assert((dma0_peer->regs[vslam_pl::DMA_S2MM_DMACR] & vslam_pl::DMA_CR_RUNSTOP) != 0u);
                assert(dma0_peer->regs[vslam_pl::DMA_S2MM_LENGTH] > 0u);
                assert((dma0_peer->regs[vslam_pl::DMA_S2MM_DMASR] & vslam_pl::DMA_SR_IDLE) == 0u);
                --ext_abort_polls;
                if (ext_abort_polls == 0) {
                    ext_abort_written = false;
                    regs[vslam_pl::EXT_REG_CTRL] = vslam_pl::EXT_STAT_DONE;
                    dma0_peer->regs[vslam_pl::DMA_S2MM_DMASR] =
                        vslam_pl::DMA_SR_IDLE | vslam_pl::DMA_SR_IOC_IRQ;
                }
            } else if (offset == vslam_pl::MAT_REG_CTRL && mat_abort_written && mat_abort_polls > 0) {
                assert(dma1_peer != nullptr);
                assert((dma1_peer->regs[vslam_pl::DMA_S2MM_DMACR] & vslam_pl::DMA_CR_RUNSTOP) != 0u);
                assert(dma1_peer->regs[vslam_pl::DMA_S2MM_LENGTH] > 0u);
                assert((dma1_peer->regs[vslam_pl::DMA_S2MM_DMASR] & vslam_pl::DMA_SR_IDLE) == 0u);
                --mat_abort_polls;
                if (mat_abort_polls == 0) {
                    mat_abort_written = false;
                    regs[vslam_pl::MAT_REG_CTRL] = vslam_pl::MAT_STAT_DONE;
                    dma1_peer->regs[vslam_pl::DMA_S2MM_DMASR] =
                        vslam_pl::DMA_SR_IDLE | vslam_pl::DMA_SR_IOC_IRQ;
                }
            }
        }
        auto it = regs.find(offset);
        return (it == regs.end()) ? 0u : it->second;
    }

    void write32(uint32_t offset, uint32_t value) override {
        log_->push_back(WriteOp{name_, offset, value});
        if (name_.rfind("dma", 0) == 0) {
            if ((offset == vslam_pl::DMA_MM2S_DMACR || offset == vslam_pl::DMA_S2MM_DMACR) &&
                (value & vslam_pl::DMA_CR_RESET)) {
                const bool s2mm_errored = (regs[vslam_pl::DMA_S2MM_DMASR] & vslam_pl::DMA_SR_ERR_MASK) != 0u;
                if (enforce_busy_abort && pl_peer_ != nullptr && !s2mm_errored) {
                    if (name_ == "dma0") {
                        assert((pl_peer_->regs[vslam_pl::EXT_REG_CTRL] & vslam_pl::EXT_STAT_BUSY) == 0u);
                    } else if (name_ == "dma1") {
                        assert((pl_peer_->regs[vslam_pl::MAT_REG_CTRL] & vslam_pl::MAT_STAT_BUSY) == 0u);
                    }
                }
                regs[offset] = 0u;
                if (offset == vslam_pl::DMA_MM2S_DMACR) {
                    regs[vslam_pl::DMA_MM2S_DMASR] = vslam_pl::DMA_SR_IDLE;
                } else {
                    regs[vslam_pl::DMA_S2MM_DMASR] = vslam_pl::DMA_SR_IDLE;
                }
                return;
            }
            if (offset == vslam_pl::DMA_MM2S_DMASR || offset == vslam_pl::DMA_S2MM_DMASR) {
                regs[offset] &= ~value;
                return;
            }
        }
        regs[offset] = value;

        if (name_ == "pl" && offset == vslam_pl::EXT_REG_CTRL && (value & vslam_pl::EXT_CTRL_ABORT)) {
            if (ext_abort_polls > 0) {
                ext_abort_written = true;
                regs[offset] = value | vslam_pl::EXT_STAT_BUSY;
            }
        } else if (name_ == "pl" && offset == vslam_pl::MAT_REG_CTRL && (value & vslam_pl::MAT_CTRL_ABORT)) {
            if (mat_abort_polls > 0) {
                mat_abort_written = true;
                regs[offset] = value | vslam_pl::MAT_STAT_BUSY;
            }
        } else if (name_.rfind("dma", 0) == 0 && offset == vslam_pl::DMA_S2MM_LENGTH) {
            regs[vslam_pl::DMA_S2MM_DMASR] &= ~vslam_pl::DMA_SR_IDLE;
        } else if (name_ == "dma0" && offset == vslam_pl::DMA_MM2S_LENGTH) {
            if (inject_mm2s_err_once) {
                inject_mm2s_err_once = false;
                regs[vslam_pl::DMA_MM2S_DMASR] = vslam_pl::DMA_SR_ERR_MASK | vslam_pl::DMA_SR_ERR_IRQ;
                pl_peer_->regs[vslam_pl::EXT_REG_CTRL] = vslam_pl::EXT_STAT_BUSY;
                return;
            }
            if (inject_s2mm_err_once) {
                inject_s2mm_err_once = false;
                regs[vslam_pl::DMA_MM2S_DMASR] = vslam_pl::DMA_SR_IDLE | vslam_pl::DMA_SR_IOC_IRQ;
                regs[vslam_pl::DMA_S2MM_DMASR] =
                    vslam_pl::DMA_SR_HALTED | vslam_pl::DMA_SR_ERR_MASK | vslam_pl::DMA_SR_ERR_IRQ;
                pl_peer_->regs[vslam_pl::EXT_REG_CTRL] = vslam_pl::EXT_STAT_BUSY;
                return;
            }
            if (stale_mm2s_polls > 0 || stale_s2mm_polls > 0) {
                regs[vslam_pl::DMA_MM2S_DMASR] = vslam_pl::DMA_SR_IDLE;
                regs[vslam_pl::DMA_S2MM_DMASR] = vslam_pl::DMA_SR_IDLE;
                if (stale_mm2s_polls == 0) {
                    regs[vslam_pl::DMA_MM2S_DMASR] |= vslam_pl::DMA_SR_IOC_IRQ;
                }
                return;
            }
            completeDma0();
        } else if (name_ == "dma1" && offset == vslam_pl::DMA_MM2S_LENGTH) {
            if (stale_mm2s_polls > 0 || stale_s2mm_polls > 0) {
                regs[vslam_pl::DMA_MM2S_DMASR] = vslam_pl::DMA_SR_IDLE;
                regs[vslam_pl::DMA_S2MM_DMASR] = vslam_pl::DMA_SR_IDLE;
                if (stale_mm2s_polls == 0) {
                    regs[vslam_pl::DMA_MM2S_DMASR] |= vslam_pl::DMA_SR_IOC_IRQ;
                }
                return;
            }
            completeDma1();
        }
    }

private:
    void completeDma0() {
        const uint64_t s2mm_da = static_cast<uint64_t>(regs[vslam_pl::DMA_S2MM_DA])
                               | (static_cast<uint64_t>(regs[vslam_pl::DMA_S2MM_DA_MSB]) << 32);
        const size_t dst_off = static_cast<size_t>(s2mm_da - dma_buf_->physAddr());
        std::memcpy(dma_buf_->data() + dst_off, fake_buf_a_.data(), fake_buf_a_.size());
        regs[vslam_pl::DMA_MM2S_DMASR] = vslam_pl::DMA_SR_IDLE | vslam_pl::DMA_SR_IOC_IRQ;
        regs[vslam_pl::DMA_S2MM_DMASR] = vslam_pl::DMA_SR_IDLE | vslam_pl::DMA_SR_IOC_IRQ;
        regs[vslam_pl::DMA_S2MM_LENGTH] = static_cast<uint32_t>(fake_buf_a_.size());
        pl_peer_->regs[vslam_pl::EXT_REG_CTRL]     = vslam_pl::EXT_STAT_DONE;
        pl_peer_->regs[vslam_pl::EXT_REG_N_PIXELS] = 320u * 240u;
        pl_peer_->regs[vslam_pl::EXT_REG_STATUS]   = 0u;
        pl_peer_->regs[vslam_pl::EXT_REG_ERR_STAT] = 0u;
    }

    void completeDma1() {
        const uint64_t s2mm_da = static_cast<uint64_t>(regs[vslam_pl::DMA_S2MM_DA])
                               | (static_cast<uint64_t>(regs[vslam_pl::DMA_S2MM_DA_MSB]) << 32);
        const size_t dst_off = static_cast<size_t>(s2mm_da - dma_buf_->physAddr());
        std::memcpy(dma_buf_->data() + dst_off, fake_match_bytes_.data(), fake_match_bytes_.size());
        regs[vslam_pl::DMA_MM2S_DMASR] = vslam_pl::DMA_SR_IDLE | vslam_pl::DMA_SR_IOC_IRQ;
        regs[vslam_pl::DMA_S2MM_DMASR] = vslam_pl::DMA_SR_IDLE | vslam_pl::DMA_SR_IOC_IRQ;
        regs[vslam_pl::DMA_S2MM_LENGTH] = static_cast<uint32_t>(fake_match_bytes_.size());
        pl_peer_->regs[vslam_pl::MAT_REG_CTRL]      = vslam_pl::MAT_STAT_DONE;
        pl_peer_->regs[vslam_pl::MAT_REG_N_MATCHES] = 1u;
    }

    std::string          name_;
    std::vector<WriteOp>* log_;
    HeapDmaBuf*          dma_buf_;
    FakeMmio*            pl_peer_;
    std::vector<uint8_t> fake_buf_a_;
    std::vector<uint8_t> fake_match_bytes_;
};

int findWriteIdx(const std::vector<WriteOp>& log, const std::string& who, uint32_t off, uint32_t* val_out = nullptr) {
    for (size_t i = 0; i < log.size(); ++i) {
        if (log[i].who == who && log[i].off == off) {
            if (val_out) *val_out = log[i].val;
            return static_cast<int>(i);
        }
    }
    return -1;
}

int findWriteValIdx(const std::vector<WriteOp>& log, const std::string& who, uint32_t off, uint32_t val) {
    for (size_t i = 0; i < log.size(); ++i) {
        if (log[i].who == who && log[i].off == off && log[i].val == val) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

void test4HardwareProtocol() {
    // Prepare synthetic 320x240 Buffer-A packet (tests non-default runtime IMG_DIM)
    vslam_ps::FramePacket fake_pkt;
    fake_pkt.header.version      = vslam_cfg::FMT_VER;
    fake_pkt.header.frame_id     = 17u;
    fake_pkt.header.timestamp_ns = 0x1122334455667788ULL;
    fake_pkt.header.width        = 320u;
    fake_pkt.header.height       = 240u;
    vslam_ps::KeypointRecord kp;
    kp.x = 123.0f; kp.y = 45.0f; kp.level = 1; kp.valid = true; kp.score = 210; kp.angle_u16 = 4096;
    kp.desc.fill(0x5Au);
    fake_pkt.keypoints.push_back(kp);
    const std::vector<uint8_t> fake_buf_a = vslam_ps::serializeBufferA(fake_pkt);

    // 2 match results: query0 -> sorted_idx 0 (dist 14), query1 -> unmatched 0xFFFF (dist 511)
    std::vector<uint8_t> fake_match(8, 0);
    const uint32_t w0 = (14u << 16) | 0u;
    const uint32_t w1 = (511u << 16) | 0xFFFFu;
    std::memcpy(fake_match.data() + 0, &w0, 4);
    std::memcpy(fake_match.data() + 4, &w1, 4);

    std::vector<WriteOp> log;
    auto dma_buf = std::make_unique<HeapDmaBuf>(4u * 1024u * 1024u, 0x10000000ULL);
    HeapDmaBuf* raw_buf = dma_buf.get();

    auto pl = std::make_unique<FakeMmio>("pl", &log, raw_buf, nullptr, std::vector<uint8_t>{}, std::vector<uint8_t>{});
    FakeMmio* raw_pl = pl.get();
    raw_pl->regs[vslam_pl::EXT_REG_IMG_DIM] = (240u << 16) | 320u;

    auto dma0 = std::make_unique<FakeMmio>("dma0", &log, raw_buf, raw_pl, fake_buf_a, std::vector<uint8_t>{});
    auto dma1 = std::make_unique<FakeMmio>("dma1", &log, raw_buf, raw_pl, std::vector<uint8_t>{}, fake_match);

    vslam_ps::FpgaVslamDriver drv(
        std::move(pl), std::move(dma0), std::move(dma1), std::move(dma_buf), true, 1000u);
    assert(drv.imgWidth() == 320u && drv.imgHeight() == 240u);
    assert(drv.dmaPhysBase() == 0x10000000ULL && drv.dmaSize() == 4u * 1024u * 1024u);

    // Verify extractFrame register writes & S2MM -> CTRL.start -> MM2S ordering
    log.clear();
    std::vector<uint8_t> img(320u * 240u, 128u);
    vslam_ps::ExtractStats est{};
    const auto pkt = drv.extractFrame(img.data(), 320u, 240u, 17u, 0x1122334455667788ULL, 24u, &est);
    assert(pkt.keypoints.size() == 1u);
    assert(pkt.keypoints[0].x == 123.0f && pkt.keypoints[0].y == 45.0f && pkt.keypoints[0].score == 210);
    assert(est.n_pixels == 320u * 240u && !est.tlast_err);

    const int i_s2mm  = findWriteIdx(log, "dma0", vslam_pl::DMA_S2MM_LENGTH);
    const int i_start = findWriteIdx(log, "pl",   vslam_pl::EXT_REG_CTRL);
    const int i_mm2s  = findWriteIdx(log, "dma0", vslam_pl::DMA_MM2S_LENGTH);
    assert(i_s2mm >= 0 && i_start > i_s2mm && i_mm2s > i_start);

    uint32_t v = 0;
    assert(findWriteIdx(log, "pl", vslam_pl::EXT_REG_THR, &v) >= 0 && v == 24u);
    assert(findWriteIdx(log, "pl", vslam_pl::EXT_REG_FRAME_ID, &v) >= 0 && v == 17u);
    assert(findWriteIdx(log, "pl", vslam_pl::EXT_REG_TS_LO, &v) >= 0 && v == 0x55667788u);
    assert(findWriteIdx(log, "pl", vslam_pl::EXT_REG_TS_HI, &v) >= 0 && v == 0x11223344u);

    // Verify matchJob ordering, train index unmapping, and empty-run safe bypass
    log.clear();
    vslam_ps::MatcherJob job;
    job.n_train = 1u;
    job.n_query = 2u;
    job.th_dist = 50u;
    job.one_to_one = true;
    job.check_orient = true;
    job.sorted_train_indices = {9};
    job.stream_u64.assign(vslam_cfg::MATCH_LIM_LEN + 5u + 12u, 0ULL);

    vslam_ps::MatchStats mst{};
    const auto mres = drv.matchJob(job, true, &mst);
    assert(mres.size() == 2u);
    assert(mres[0].train_idx == 9 && mres[0].dist == 14u);
    assert(mres[1].train_idx == -1 && mres[1].dist == 511u);

    const int im_s2mm  = findWriteIdx(log, "dma1", vslam_pl::DMA_S2MM_LENGTH);
    const int im_start = findWriteIdx(log, "pl",   vslam_pl::MAT_REG_CTRL);
    const int im_mm2s  = findWriteIdx(log, "dma1", vslam_pl::DMA_MM2S_LENGTH);
    assert(im_s2mm >= 0 && im_start > im_s2mm && im_mm2s > im_start);

    log.clear();
    vslam_ps::MatcherJob empty_q = job;
    empty_q.n_query = 0u;
    assert(drv.matchJob(empty_q).empty() && log.empty());
    vslam_ps::MatcherJob empty_t = job;
    empty_t.n_train = 0u;
    const auto mt = drv.matchJob(empty_t);
    assert(mt.size() == 2u && mt[0].train_idx == -1 && log.empty());

    // Verify abortAll writes CTRL[1] on both extractor & matcher
    log.clear();
    drv.abortAll();
    assert(findWriteIdx(log, "pl", vslam_pl::EXT_REG_CTRL, &v) >= 0 && v == vslam_pl::EXT_CTRL_ABORT);
    assert(findWriteIdx(log, "pl", vslam_pl::MAT_REG_CTRL, &v) >= 0 && v == vslam_pl::MAT_CTRL_ABORT);

    // Verify 32-bit DDR_LOW guard rejects physAddr >= 2 GB at initAndPartition() time
    auto hi_buf = std::make_unique<HeapDmaBuf>(4u * 1024u * 1024u, 0x80000000ULL);
    HeapDmaBuf* raw_hi = hi_buf.get();
    auto hi_pl = std::make_unique<FakeMmio>("pl", &log, raw_hi, nullptr, std::vector<uint8_t>{}, std::vector<uint8_t>{});
    FakeMmio* raw_hi_pl = hi_pl.get();
    raw_hi_pl->regs[vslam_pl::EXT_REG_IMG_DIM] = (240u << 16) | 320u;
    auto hi_dma0 = std::make_unique<FakeMmio>("dma0", &log, raw_hi, raw_hi_pl, fake_buf_a, std::vector<uint8_t>{});
    auto hi_dma1 = std::make_unique<FakeMmio>("dma1", &log, raw_hi, raw_hi_pl, std::vector<uint8_t>{}, fake_match);
    bool threw_2gb = false;
    try {
        vslam_ps::FpgaVslamDriver hi_drv(
            std::move(hi_pl), std::move(hi_dma0), std::move(hi_dma1), std::move(hi_buf), true, 1000u);
    } catch (const std::runtime_error&) {
        threw_2gb = true;
    }
    assert(threw_2gb);

    // Verify XrtDmaBuf reports a clean exception when libxrt_core cannot be loaded
    bool threw_xrt_dl = false;
    try {
        vslam_ps::XrtDmaBuf bad_xrt(4096u, 0u, 0u, "libnonexistent_xrt_unit_test.so");
    } catch (const std::runtime_error&) {
        threw_xrt_dl = true;
    }
    assert(threw_xrt_dl);

    std::cout << "[PASS] Test 4: FpgaVslamDriver protocol ordering, dynamic IMG_DIM, abortAll & >2GB guard\n";
}

// ---- Test 5: C++ distributeOctTree -----------------------------------------
void test5OctTree() {
    const std::vector<uint8_t> raw = readBinaryFile("../host/data/frame0_rtl.bin");
    vslam_ps::FramePacket pkt;
    assert(vslam_ps::parseBufferA(raw.data(), raw.size(), pkt));
    const auto kept = vslam_ps::distributeOctTree(pkt.keypoints, pkt.header.width, pkt.header.height, 180u);
    assert(kept.size() >= 120u && kept.size() <= 180u);
    for (const auto& kp : kept) {
        assert(kp.valid);
    }
    std::cout << "[PASS] Test 5: C++ distributeOctTree (" << pkt.keypoints.size()
              << " -> " << kept.size() << " keypoints)\n";
}

// ---- Test 6: ORB_SLAM3 Runtime Flags & Telemetry -------------------------
void test6RuntimeFlagsAndTelemetry() {
    unsetenv("VSLAM_USE_FPGA");
    unsetenv("VSLAM_USE_FPGA_EXTRACT");
    unsetenv("VSLAM_USE_FPGA_MATCH");
    unsetenv("VSLAM_FPGA_STATS");

    auto f0 = vslam_ps::FpgaRuntimeFlags::fromEnv();
    assert(!f0.use_extract && !f0.use_match && !f0.log_stats);

    setenv("VSLAM_USE_FPGA", "1", 1);
    auto f1 = vslam_ps::FpgaRuntimeFlags::fromEnv();
    assert(f1.use_extract && f1.use_match && f1.log_stats);

    // Explicit per-stage override: extract=1, match=0
    setenv("VSLAM_USE_FPGA_MATCH", "0", 1);
    auto f2 = vslam_ps::FpgaRuntimeFlags::fromEnv();
    assert(f2.use_extract && !f2.use_match && f2.log_stats);

    unsetenv("VSLAM_USE_FPGA");
    unsetenv("VSLAM_USE_FPGA_EXTRACT");
    unsetenv("VSLAM_USE_FPGA_MATCH");
    unsetenv("VSLAM_FPGA_STATS");

    vslam_ps::FpgaTelemetry tel;
    vslam_ps::ExtractStats est1{};
    est1.elapsed_ms = 4.2;
    tel.recordExtract(est1.elapsed_ms, 850, est1);

    vslam_ps::ExtractStats est2{};
    est2.elapsed_ms = 5.8;
    est2.kp_ovf_mask = 0x1;
    tel.recordExtract(est2.elapsed_ms, 900, est2);

    tel.recordMatch(3.5, 210);
    assert(tel.extractCalls() == 2u);
    assert(tel.extractHwErrs() == 1u);
    assert(tel.matchCalls() == 1u);
    const std::string sum = tel.formatSummary();
    assert(sum.find("extract_calls=2") != std::string::npos);
    assert(sum.find("hw_errs=1") != std::string::npos);
    assert(sum.find("match_calls=1") != std::string::npos);
    assert(sum.find("total_init_matches=210") != std::string::npos);

    std::cout << "[PASS] Test 6: ORB_SLAM3 runtime env flags & FpgaTelemetry verified\n";
}

// ---- Test 7: ORB_SLAM3 Bridge Invariants ----------------------------------
void test7OrbSlam3BridgeInvariants() {
    // Angle u16 <-> degrees round-trip within <= 360/65536 = 0.0055 deg
    for (int deg = 0; deg < 360; deg += 15) {
        const uint16_t u = vslam_ps::angleU16FromDeg(static_cast<float>(deg) + 0.37f);
        const float back = vslam_ps::angleDegFromU16(u);
        const float target = static_cast<float>(deg) + 0.37f;
        float diff = std::abs(back - target);
        if (diff > 180.0f) diff = 360.0f - diff;
        assert(diff <= 0.006f);
    }

    // SearchForInitialization grid mapping + level-0 filtering parity
    std::vector<vslam_ps::MatcherFeature> tr(3);
    for (int i = 0; i < 3; ++i) {
        tr[i].x = 50.0f + 40.0f * static_cast<float>(i);
        tr[i].y = 100.0f;
        tr[i].level = 0;
        tr[i].valid = true;
        tr[i].cell_x = static_cast<int32_t>(tr[i].x * (64.0f / 640.0f));
        tr[i].cell_y = static_cast<int32_t>(tr[i].y * (48.0f / 480.0f));
        tr[i].desc.fill(static_cast<uint8_t>(0x11 * (i + 1)));
    }
    tr[2].cell_x = -1;  // simulate out-of-grid keypoint

    std::vector<vslam_ps::MatcherFeature> q(2);
    q[0].x = 52.0f; q[0].y = 102.0f; q[0].level = 0; q[0].valid = true;
    q[1].x = 90.0f; q[1].y = 100.0f; q[1].level = 0; q[1].valid = false;  // non-L0 skipped in init

    vslam_ps::MatcherGridConfig gcfg;
    gcfg.img_w = 640u;
    gcfg.img_h = 480u;
    gcfg.use_grid_ranges = true;
    gcfg.require_in_grid = true;

    const auto job = vslam_ps::packMatcherJob(tr, q, gcfg, 0.9f, 100.0f, 50u, true, true, true, true);
    assert(job.n_train == 2u && job.n_query == 2u);
    assert(job.sorted_train_indices.size() == 2u);
    for (int32_t orig : job.sorted_train_indices) {
        assert(orig == 0 || orig == 1);  // out-of-grid tr[2] is omitted
    }
    // Query 1 had valid=false -> bit 63 of query m1 == 0
    const size_t q_base = vslam_cfg::MATCH_LIM_LEN + 2u * 5u;
    const uint64_t q0_m1 = job.stream_u64[q_base + 5u];
    const uint64_t q1_m1 = job.stream_u64[q_base + 6u + 5u];
    assert((q0_m1 >> 63) == 1ULL);
    assert((q1_m1 >> 63) == 0ULL);

    std::cout << "[PASS] Test 7: ORB_SLAM3 bridge invariants (angle round-trip & init grid mask) verified\n";
}

// ---- Test 8: Adaptive FAST Threshold Controller & Env Flags ----------------
void test8AdaptiveFastController() {
    unsetenv("VSLAM_USE_FPGA");
    unsetenv("VSLAM_ADAPTIVE_THR");
    unsetenv("VSLAM_ADAPTIVE_MIN_THR");
    unsetenv("VSLAM_ADAPTIVE_MAX_THR");

    auto f_off = vslam_ps::FpgaRuntimeFlags::fromEnv();
    assert(!f_off.adaptive_thr);
    assert(f_off.adaptive_min_thr == 8u && f_off.adaptive_max_thr == 20u);

    setenv("VSLAM_USE_FPGA", "1", 1);
    auto f_on = vslam_ps::FpgaRuntimeFlags::fromEnv();
    assert(!f_on.adaptive_thr);

    setenv("VSLAM_ADAPTIVE_THR", "1", 1);
    setenv("VSLAM_ADAPTIVE_MIN_THR", "6", 1);
    setenv("VSLAM_ADAPTIVE_MAX_THR", "40", 1);
    auto f_ovr = vslam_ps::FpgaRuntimeFlags::fromEnv();
    assert(f_ovr.adaptive_thr);
    assert(f_ovr.adaptive_min_thr == 6u && f_ovr.adaptive_max_thr == 40u);

    unsetenv("VSLAM_USE_FPGA");
    unsetenv("VSLAM_ADAPTIVE_THR");
    unsetenv("VSLAM_ADAPTIVE_MIN_THR");
    unsetenv("VSLAM_ADAPTIVE_MAX_THR");

    vslam_ps::AdaptiveFastController ctrl;
    assert(ctrl.selectThr(20u, 8u, 20u) == 20u);

    // Rescue floor: 1200 -> 420; 6000 (init 5x) -> capped at 420
    assert(vslam_ps::AdaptiveFastController::rescueFloor(1200) == 420);
    assert(vslam_ps::AdaptiveFastController::rescueFloor(6000) == 420);
    assert(ctrl.shouldRetryLow(300, 1200, 20u, 8u));
    assert(!ctrl.shouldRetryLow(700, 1200, 20u, 8u));
    assert(!ctrl.shouldRetryLow(300, 1200, 8u, 8u));

    // Stateless: overflow, high density, and low density do NOT drift cur_thr away from 20
    vslam_ps::ExtractStats ovf{};
    ovf.kp_ovf_mask = 0x1;
    assert(ctrl.updateAfterFrame(7000u, 1200, 1200, ovf, 20u, 8u, 20u) == 20u);

    vslam_ps::ExtractStats clean{};
    assert(ctrl.updateAfterFrame(6500u, 1200, 1200, clean, 20u, 8u, 20u) == 20u);
    ctrl.recordRetry();
    assert(ctrl.updateAfterFrame(300u, 250, 1200, clean, 20u, 8u, 20u) == 20u);
    assert(ctrl.currentThr() == 20u);
    assert(ctrl.retries() == 1u);

    // Telemetry appends adaptive state cleanly
    vslam_ps::FpgaTelemetry tel;
    tel.recordExtract(2.1, 1100, clean);
    tel.recordAdaptiveState(ctrl.retries(), ctrl.currentThr());
    const std::string sum = tel.formatSummary();
    assert(sum.find("retries=1") != std::string::npos);
    assert(sum.find("last_thr=20") != std::string::npos);

    std::cout << "[PASS] Test 8: AdaptiveFastController & telemetry verified\n";
}

// ---- Test 9: Per-Level Scaled OctTree Isolation & Surplus Redistribution ---
void test9PerLevelScaledOctTree() {
    // Sub-test A: Level-3 points in [10..360]x[10..270] (score=30) must NOT be culled
    // by overlapping Level-0 high-score (score=100) corners in the top-left of 640x480.
    std::vector<vslam_ps::KeypointRecord> kps;
    for (int r = 0; r < 15; ++r) {
        for (int c = 0; c < 20; ++c) {
            vslam_ps::KeypointRecord kp{};
            kp.x = 10.0f + static_cast<float>(c) * 32.0f;
            kp.y = 10.0f + static_cast<float>(r) * 32.0f;
            kp.level = 0u;
            kp.score = (kp.x <= 370.0f && kp.y <= 278.0f) ? 100u : 60u;
            kp.valid = true;
            kps.push_back(kp);
        }
    }
    for (int r = 0; r < 10; ++r) {
        for (int c = 0; c < 15; ++c) {
            vslam_ps::KeypointRecord kp{};
            kp.x = 10.0f + static_cast<float>(c) * 24.5f;
            kp.y = 10.0f + static_cast<float>(r) * 28.0f;
            kp.level = 3u;
            kp.score = 30u;
            kp.valid = true;
            kps.push_back(kp);
        }
    }

    const auto kept = vslam_ps::distributeOctTree(kps, 640u, 480u, 120u);
    assert(kept.size() >= 100u && kept.size() <= 120u);

    size_t l3_cnt = 0, l3_br = 0, l0_br = 0;
    for (const auto& kp : kept) {
        if (kp.level == 3u) {
            ++l3_cnt;
            if (kp.x > 185.0f && kp.y > 139.0f) ++l3_br;
        } else if (kp.level == 0u) {
            if (kp.x > 420.0f && kp.y > 300.0f) ++l0_br;
        }
    }
    assert(l3_cnt >= 15u);
    assert(l3_br >= 3u);
    assert(l0_br >= 5u);

    // Sub-test B: Surplus redistribution when only level-0 has keypoints.
    std::vector<vslam_ps::KeypointRecord> l0_only;
    for (int i = 0; i < 250; ++i) {
        vslam_ps::KeypointRecord kp{};
        kp.x = 5.0f + static_cast<float>((i * 29) % 630);
        kp.y = 5.0f + static_cast<float>((i * 19) % 470);
        kp.level = 0u;
        kp.score = static_cast<uint16_t>(20 + (i % 50));
        kp.valid = true;
        l0_only.push_back(kp);
    }
    const auto kept_l0 = vslam_ps::distributeOctTree(l0_only, 640u, 480u, 120u);
    assert(kept_l0.size() >= 100u && kept_l0.size() <= 120u);

    std::cout << "[PASS] Test 9: Per-level scaled OctTree (L3 kept=" << l3_cnt
              << ", L3_BR=" << l3_br << ", L0_BR=" << l0_br << ") & surplus verified\n";
}

// ---- Test 10: SW-1..SW-4 Regression (Busy Abort, DMA Poll Race, Q11.8/Clamp, TileCfg) ---
void test10FixesAndAbortRace() {
    // 1. Setup FakeMmio for SW-1 / SW-2 / SW-4 tests
    vslam_ps::FramePacket fake_pkt;
    fake_pkt.header.version      = vslam_cfg::FMT_VER;
    fake_pkt.header.frame_id     = 5u;
    fake_pkt.header.timestamp_ns = 123456ULL;
    fake_pkt.header.width        = 320u;
    fake_pkt.header.height       = 240u;
    const std::vector<uint8_t> fake_buf_a = vslam_ps::serializeBufferA(fake_pkt);
    const std::vector<uint8_t> fake_match(8, 0u);

    std::vector<WriteOp> log;
    auto dma_buf = std::make_unique<HeapDmaBuf>(4u * 1024u * 1024u, 0x10000000ULL);
    HeapDmaBuf* raw_buf = dma_buf.get();

    auto pl = std::make_unique<FakeMmio>("pl", &log, raw_buf, nullptr, std::vector<uint8_t>{}, std::vector<uint8_t>{});
    FakeMmio* raw_pl = pl.get();
    raw_pl->regs[vslam_pl::EXT_REG_IMG_DIM] = (240u << 16) | 320u;

    auto dma0 = std::make_unique<FakeMmio>("dma0", &log, raw_buf, raw_pl, fake_buf_a, std::vector<uint8_t>{});
    auto dma1 = std::make_unique<FakeMmio>("dma1", &log, raw_buf, raw_pl, std::vector<uint8_t>{}, fake_match);
    FakeMmio* raw_dma0 = dma0.get();
    FakeMmio* raw_dma1 = dma1.get();
    raw_pl->dma0_peer = raw_dma0;
    raw_pl->dma1_peer = raw_dma1;
    raw_dma0->enforce_busy_abort = true;
    raw_dma1->enforce_busy_abort = true;

    vslam_ps::FpgaVslamDriver drv(
        std::move(pl), std::move(dma0), std::move(dma1), std::move(dma_buf), true, 1000u);

    // SW-2: Stale DMA_SR_IDLE without DMA_SR_IOC_IRQ must NOT return prematurely
    std::vector<uint8_t> img(320u * 240u, 64u);
    raw_dma0->stale_mm2s_polls = 3;
    raw_dma0->stale_s2mm_polls = 3;
    log.clear();
    const auto pkt_poll = drv.extractFrame(img.data(), 320u, 240u, 1u, 10ULL, 20u, nullptr, 0u);
    assert(pkt_poll.header.frame_id == 5u);
    assert(raw_dma0->stale_mm2s_polls == 0 && raw_dma0->stale_s2mm_polls == 0);
    // tile_cfg == 0 must not write EXT_REG_TILE_CFG when last_tile_cfg_ == 0
    assert(findWriteIdx(log, "pl", vslam_pl::EXT_REG_TILE_CFG) < 0);

    // SW-4: tile_cfg != 0 writes EXT_REG_TILE_CFG, then clearing back to 0 writes 0
    log.clear();
    const uint32_t tcfg = vslam_pl::packTileCfg(true, 12u, 2u, 7u);
    assert(tcfg == 0x0001C207u);
    (void)drv.extractFrame(img.data(), 320u, 240u, 2u, 20ULL, 20u, nullptr, tcfg);
    uint32_t v = 0u;
    assert(findWriteIdx(log, "pl", vslam_pl::EXT_REG_TILE_CFG, &v) >= 0 && v == 0x0001C207u);
    log.clear();
    (void)drv.extractFrame(img.data(), 320u, 240u, 3u, 30ULL, 20u, nullptr, 0u);
    assert(findWriteIdx(log, "pl", vslam_pl::EXT_REG_TILE_CFG, &v) >= 0 && v == 0u);

    // SW-1a: Active-busy abortAll() must arm S2MM (when idle), drain BUSY->0, and THEN reset DMAs
    log.clear();
    raw_pl->regs[vslam_pl::EXT_REG_CTRL] = vslam_pl::EXT_STAT_BUSY;
    raw_pl->regs[vslam_pl::MAT_REG_CTRL] = vslam_pl::MAT_STAT_BUSY;
    raw_pl->ext_abort_polls = 3;
    raw_pl->mat_abort_polls = 3;
    drv.abortAll();
    assert(raw_pl->ext_abort_polls == 0 && raw_pl->mat_abort_polls == 0);
    const int i_ext_arm   = findWriteIdx(log, "dma0", vslam_pl::DMA_S2MM_LENGTH);
    const int i_ext_abort = findWriteIdx(log, "pl",   vslam_pl::EXT_REG_CTRL);
    const int i_ext_rst   = findWriteValIdx(log, "dma0", vslam_pl::DMA_S2MM_DMACR, vslam_pl::DMA_CR_RESET);
    assert(i_ext_arm >= 0 && i_ext_abort > i_ext_arm && i_ext_rst > i_ext_abort);
    const int i_mat_arm   = findWriteIdx(log, "dma1", vslam_pl::DMA_S2MM_LENGTH);
    const int i_mat_abort = findWriteIdx(log, "pl",   vslam_pl::MAT_REG_CTRL);
    const int i_mat_rst   = findWriteValIdx(log, "dma1", vslam_pl::DMA_S2MM_DMACR, vslam_pl::DMA_CR_RESET);
    assert(i_mat_arm >= 0 && i_mat_abort > i_mat_arm && i_mat_rst > i_mat_abort);

    // SW-1b: extractFrame() error catch path drains active PL BUSY->0 before resetting dma0
    log.clear();
    raw_dma0->inject_mm2s_err_once = true;
    raw_pl->ext_abort_polls = 2;
    bool threw_mm2s_err = false;
    try {
        (void)drv.extractFrame(img.data(), 320u, 240u, 4u, 40ULL, 20u);
    } catch (const std::runtime_error&) {
        threw_mm2s_err = true;
    }
    assert(threw_mm2s_err);
    assert(raw_pl->ext_abort_polls == 0);

    // SW-1c: S2MM error halts DMA; recovery must reset DMA, arm scratch S2MM, abort PL, drain BUSY->0, then reset DMA
    log.clear();
    raw_dma0->inject_s2mm_err_once = true;
    raw_pl->ext_abort_polls = 2;
    bool threw_s2mm_err = false;
    try {
        (void)drv.extractFrame(img.data(), 320u, 240u, 5u, 50ULL, 20u);
    } catch (const std::runtime_error&) {
        threw_s2mm_err = true;
    }
    assert(threw_s2mm_err);
    assert(raw_pl->ext_abort_polls == 0);

    // SW-3a: packSignedQ11_8 + angleU16FromDeg NaN / Inf / overflow checks + exact boundary values
    assert(vslam_ps::angleU16FromDeg(std::numeric_limits<float>::quiet_NaN()) == 0u);
    assert(vslam_ps::angleU16FromDeg(std::numeric_limits<float>::infinity()) == 0u);
    auto expectQ11_8Throw = [](float val) {
        bool threw = false;
        try {
            (void)vslam_ps::packSignedQ11_8(val);
        } catch (const std::out_of_range&) {
            threw = true;
        }
        assert(threw);
    };
    expectQ11_8Throw(std::numeric_limits<float>::quiet_NaN());
    expectQ11_8Throw(std::numeric_limits<float>::infinity());
    expectQ11_8Throw(-std::numeric_limits<float>::infinity());
    expectQ11_8Throw(2048.0f);
    expectQ11_8Throw(-2048.5f);
    assert(vslam_ps::packSignedQ11_8(-2048.0f) == 0x80000u);
    assert(vslam_ps::packSignedQ11_8(2047.99609375f) == 0x7FFFFu);

    // SW-3b: packMatcherJob skips non-finite/overflowing train & query coords without throwing,
    // and clamps border query window cells when require_in_grid == false.
    std::vector<vslam_ps::MatcherFeature> tr(3);
    tr[0].x = std::numeric_limits<float>::quiet_NaN();
    tr[0].y = 100.0f;
    tr[1].x = 3000.0f;
    tr[1].y = 100.0f;
    tr[2].x = 680.0f;
    tr[2].y = 470.0f;
    tr[2].valid = true;

    std::vector<vslam_ps::MatcherFeature> q(2);
    q[0].x = std::numeric_limits<float>::quiet_NaN();
    q[0].y = 100.0f;
    q[0].valid = true;
    q[1].x = 750.0f;  // outside [0, 640), but within win_r=100 of train[2].x=680
    q[1].y = 470.0f;
    q[1].valid = true;

    vslam_ps::MatcherGridConfig gcfg;
    gcfg.img_w = 640u;
    gcfg.img_h = 480u;
    gcfg.use_grid_ranges = true;
    gcfg.require_in_grid = false;

    const auto job = vslam_ps::packMatcherJob(tr, q, gcfg, 0.9f, 100.0f, 50u, true, true, true, true);
    assert(job.n_train == 1u && job.sorted_train_indices[0] == 2);
    assert(job.n_query == 2u);
    const size_t qb = vslam_cfg::MATCH_LIM_LEN + 5u;
    const uint64_t q0_m1 = job.stream_u64[qb + 5u];
    const uint64_t q1_m1 = job.stream_u64[qb + 6u + 5u];
    assert((q0_m1 >> 63) == 0ULL);  // NaN query marked invalid safely
    assert((q1_m1 >> 63) == 1ULL);  // Border query remains valid
    const uint32_t q1_lo = static_cast<uint32_t>((q1_m1 >> 16) & 0xFFFFu);
    const uint32_t q1_hi = static_cast<uint32_t>((q1_m1 >> 32) & 0xFFFFu);
    assert(q1_lo == 0u && q1_hi == 1u);

    // SW-4: VSLAM_TILE_GATE / VSLAM_TILE_MAX_HI / VSLAM_HARRIS_RESCORE env parsing
    unsetenv("VSLAM_TILE_GATE");
    unsetenv("VSLAM_TILE_THR_LO");
    unsetenv("VSLAM_TILE_MAX_LO");
    unsetenv("VSLAM_TILE_MAX_HI");
    unsetenv("VSLAM_HARRIS_RESCORE");
    const auto tf_off = vslam_ps::FpgaRuntimeFlags::fromEnv();
    assert(!tf_off.tile_gate && tf_off.tile_cfg == 0u && !tf_off.harris_rescore);
    setenv("VSLAM_TILE_GATE", "1", 1);
    const auto tf_on = vslam_ps::FpgaRuntimeFlags::fromEnv();
    assert(tf_on.tile_gate && tf_on.tile_max_hi == 0u && tf_on.tile_cfg == 0x00010207u && tf_on.harris_rescore);
    setenv("VSLAM_TILE_MAX_HI", "12", 1);
    setenv("VSLAM_HARRIS_RESCORE", "0", 1);
    const auto tf_ovr = vslam_ps::FpgaRuntimeFlags::fromEnv();
    assert(tf_ovr.tile_gate && tf_ovr.tile_max_hi == 12u && tf_ovr.tile_cfg == 0x0001C207u && !tf_ovr.harris_rescore);
    unsetenv("VSLAM_TILE_GATE");
    unsetenv("VSLAM_TILE_MAX_HI");
    unsetenv("VSLAM_HARRIS_RESCORE");

    std::cout << "[PASS] Test 10: SW-1..SW-4 fixes (busy abort, DMA IOC poll, Q11.8/border clamp, tile_cfg) verified\n";
}

// ---- Test 11: P2 Sparse PS Harris Re-Scoring (1D edge vs 2D corner) --------
void test11SparseHarrisRescore() {
    constexpr uint16_t W = 64u, H = 64u;
    std::vector<uint8_t> gray(static_cast<size_t>(W) * static_cast<size_t>(H), 0u);
    // Sharp vertical 1D edge at x = 16 (full height)
    for (uint16_t y = 0; y < H; ++y) {
        for (uint16_t x = 16; x < 28; ++x) {
            gray[static_cast<size_t>(y) * W + x] = 255u;
        }
    }
    // Moderate-contrast 2D L-corner at (44, 32)
    for (uint16_t y = 32; y < 52; ++y) {
        for (uint16_t x = 44; x < 60; ++x) {
            gray[static_cast<size_t>(y) * W + x] = 160u;
        }
    }

    std::vector<vslam_ps::KeypointRecord> kps(2);
    kps[0].x = 16.0f; kps[0].y = 32.0f; kps[0].level = 0u; kps[0].score = 2500u; // huge FAST-SAD 1D edge
    kps[1].x = 44.0f; kps[1].y = 32.0f; kps[1].level = 0u; kps[1].score = 900u;  // moderate 2D corner

    vslam_ps::applySparseHarrisRescore(gray.data(), W, H, kps);
    assert(kps[0].score == 0u);
    assert(kps[1].score > 15000u);

    // Budget=1 octree must pick the 2D corner over the 1D edge
    const auto kept = vslam_ps::distributeOctTree(kps, W, H, 1u);
    assert(kept.size() == 1u && kept[0].x == 44.0f && kept[0].y == 32.0f);

    std::cout << "[PASS] Test 11: Sparse PS Harris re-scoring rejects 1D edge (0) & keeps 2D corner ("
              << kps[1].score << ")\n";
}

// ---- Test 12: Tier 1 Optimized OctTree / Harris Bit-Exact Parity & Burst DMA ----
void test12Tier1ParityAndBurst() {
    struct RefNode {
        float x0, x1, y0, y1;
        std::vector<size_t> idxs;
    };
    auto refOctLevel = [](const std::vector<vslam_ps::KeypointRecord>& in,
                          const std::vector<size_t>& level_indices,
                          float box_w, float box_h, size_t max_features) -> std::vector<size_t> {
        if (max_features == 0 || level_indices.size() <= max_features) return level_indices;
        const int n_ini = std::max(1, static_cast<int>(std::llround(
            static_cast<double>(box_w) / static_cast<double>(std::max(1.0f, box_h)))));
        const float h_step = box_w / static_cast<float>(n_ini);
        std::vector<RefNode> nodes;
        for (int i = 0; i < n_ini; ++i) {
            const float x0 = static_cast<float>(i) * h_step;
            const float x1 = static_cast<float>(i + 1) * h_step;
            RefNode node{x0, x1, 0.0f, box_h, {}};
            for (size_t idx : level_indices) {
                const float x = in[idx].x;
                if ((x >= x0 && x < x1) || (i == n_ini - 1 && x <= x1)) node.idxs.push_back(idx);
            }
            if (!node.idxs.empty()) nodes.push_back(std::move(node));
        }
        while (nodes.size() < max_features) {
            std::vector<size_t> splittable;
            for (size_t i = 0; i < nodes.size(); ++i)
                if (nodes[i].idxs.size() > 1) splittable.push_back(i);
            if (splittable.empty()) break;
            std::sort(splittable.begin(), splittable.end(), [&](size_t a, size_t b) {
                return nodes[a].idxs.size() > nodes[b].idxs.size();
            });
            size_t budget = max_features - nodes.size();
            std::vector<bool> split_mark(nodes.size(), false);
            std::vector<RefNode> new_nodes;
            for (size_t ni : splittable) {
                if (budget == 0) break;
                const RefNode& n = nodes[ni];
                const float xm = 0.5f * (n.x0 + n.x1), ym = 0.5f * (n.y0 + n.y1);
                std::array<std::vector<size_t>, 4> quads;
                for (size_t idx : n.idxs) {
                    const auto& kp = in[idx];
                    quads[(kp.x < xm ? 0 : 1) + (kp.y < ym ? 0 : 2)].push_back(idx);
                }
                const float bx0[4] = {n.x0, xm, n.x0, xm}, bx1[4] = {xm, n.x1, xm, n.x1};
                const float by0[4] = {n.y0, n.y0, ym, ym}, by1[4] = {ym, ym, n.y1, n.y1};
                std::vector<RefNode> children;
                for (int q = 0; q < 4; ++q)
                    if (!quads[q].empty()) children.push_back(RefNode{bx0[q], bx1[q], by0[q], by1[q], std::move(quads[q])});
                if (children.size() > 1) {
                    split_mark[ni] = true;
                    budget = (budget >= (children.size() - 1)) ? (budget - (children.size() - 1)) : 0;
                    for (auto& c : children) new_nodes.push_back(std::move(c));
                }
            }
            if (new_nodes.empty()) break;
            std::vector<RefNode> next_nodes;
            for (size_t i = 0; i < nodes.size(); ++i)
                if (!split_mark[i]) next_nodes.push_back(std::move(nodes[i]));
            for (auto& c : new_nodes) next_nodes.push_back(std::move(c));
            nodes = std::move(next_nodes);
        }
        std::vector<size_t> kept;
        for (const auto& n : nodes) {
            if (n.idxs.empty()) continue;
            size_t best = n.idxs[0];
            for (size_t idx : n.idxs)
                if (in[idx].score > in[best].score) best = idx;
            kept.push_back(best);
        }
        if (kept.size() > max_features) {
            std::sort(kept.begin(), kept.end(), [&](size_t a, size_t b) { return in[a].score > in[b].score; });
            kept.resize(max_features);
        }
        return kept;
    };

    constexpr uint16_t W = 640u, H = 480u;
    std::vector<uint8_t> gray(static_cast<size_t>(W) * H);
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x)
            gray[static_cast<size_t>(y) * W + x] = static_cast<uint8_t>(((x * 7 + y * 13) ^ ((x / 8 + y / 8) * 37)) & 0xFF);

    std::vector<vslam_ps::KeypointRecord> kps;
    kps.reserve(4500u);
    uint32_t rng = 0x12345678u;
    auto nextU = [&]() { rng = rng * 1664525u + 1013904223u; return rng; };
    for (size_t i = 0; i < 4500u; ++i) {
        const uint8_t lvl = static_cast<uint8_t>((i % 10 < 4) ? 0 : (i % 10 < 7) ? 1 : (i % 10 < 9) ? 2 : 3);
        const double sc = std::pow(vslam_cfg::PYR_SCALE_FACTOR, static_cast<double>(lvl));
        const int lw = static_cast<int>(std::llround(W / sc));
        const int lh = static_cast<int>(std::llround(H / sc));
        vslam_ps::KeypointRecord r;
        r.level = lvl;
        r.x = static_cast<float>((i < 8u) ? (i & 1u ? lw - 2 : 1) : ((nextU() % static_cast<uint32_t>(lw - 4)) + 2));
        r.y = static_cast<float>((i < 8u) ? (i & 2u ? lh - 2 : 1) : ((nextU() % static_cast<uint32_t>(lh - 4)) + 2));
        r.score = static_cast<uint16_t>((nextU() % 500) + 1);
        r.angle_u16 = static_cast<uint16_t>(nextU() & 0xFFFFu);
        r.valid = true;
        kps.push_back(r);
    }

    // 1. Harris parity (interior + border keypoints)
    auto h_opt = kps;
    auto h_ref = kps;
    vslam_ps::applySparseHarrisRescore(gray.data(), W, H, h_opt);
    auto pxAt = [&](int y, int x) -> int {
        const int cy = std::max(0, std::min(static_cast<int>(H) - 1, y));
        const int cx = std::max(0, std::min(static_cast<int>(W) - 1, x));
        return static_cast<int>(gray[static_cast<size_t>(cy) * W + static_cast<size_t>(cx)]);
    };
    for (auto& kp : h_ref) {
        const double sc = std::pow(vslam_cfg::PYR_SCALE_FACTOR, static_cast<double>(kp.level));
        const int cx = static_cast<int>(std::llround(static_cast<double>(kp.x) * sc));
        const int cy = static_cast<int>(std::llround(static_cast<double>(kp.y) * sc));
        const int s = std::max(1, static_cast<int>(std::llround(sc)));
        double sxx = 0.0, syy = 0.0, sxy = 0.0;
        for (int ky = -2; ky <= 2; ++ky)
            for (int kx = -2; kx <= 2; ++kx) {
                const double ix = static_cast<double>(pxAt(cy + ky * s, cx + kx * s + s) - pxAt(cy + ky * s, cx + kx * s - s));
                const double iy = static_cast<double>(pxAt(cy + ky * s + s, cx + kx * s) - pxAt(cy + ky * s - s, cx + kx * s));
                sxx += ix * ix; syy += iy * iy; sxy += ix * iy;
            }
        const double tr = sxx + syy, det = sxx * syy - sxy * sxy, resp = det - 0.04 * tr * tr;
        kp.score = (resp <= 0.0) ? 0u : static_cast<uint16_t>(std::max<long long>(1LL, std::min<long long>(65535LL, std::llround(std::log1p(resp) * 2000.0))));
    }
    for (size_t i = 0; i < h_opt.size(); ++i) assert(h_opt[i].score == h_ref[i].score);

    // 2. OctTree parity across all 4 levels (using exact same per-level quotas)
    const auto oct_opt = vslam_ps::distributeOctTree(kps, W, H, 1200u);
    std::vector<std::vector<size_t>> buckets(vslam_cfg::PYR_LEVELS);
    for (size_t i = 0; i < kps.size(); ++i) buckets[kps[i].level].push_back(i);
    const double factor = 1.0 / vslam_cfg::PYR_SCALE_FACTOR;
    const double denom = 1.0 - std::pow(factor, static_cast<double>(vslam_cfg::PYR_LEVELS));
    double n_des = 1200.0 * (1.0 - factor) / denom;
    size_t assigned = 0;
    std::vector<size_t> quota(vslam_cfg::PYR_LEVELS, 0u), ref_kept;
    for (size_t L = 0; L + 1 < static_cast<size_t>(vslam_cfg::PYR_LEVELS); ++L) {
        quota[L] = std::min(static_cast<size_t>(std::llround(n_des)), 1200u - assigned);
        assigned += quota[L]; n_des *= factor;
    }
    quota[vslam_cfg::PYR_LEVELS - 1] = 1200u - assigned;
    for (size_t L = 0; L < static_cast<size_t>(vslam_cfg::PYR_LEVELS); ++L) {
        const double sc = std::pow(vslam_cfg::PYR_SCALE_FACTOR, static_cast<double>(L));
        float lw = std::max(1.0f, static_cast<float>(std::llround(W / sc)));
        float lh = std::max(1.0f, static_cast<float>(std::llround(H / sc)));
        for (size_t idx : buckets[L]) { lw = std::max(lw, kps[idx].x + 1.0f); lh = std::max(lh, kps[idx].y + 1.0f); }
        auto lk = refOctLevel(kps, buckets[L], lw, lh, quota[L]);
        ref_kept.insert(ref_kept.end(), lk.begin(), lk.end());
    }
    std::sort(ref_kept.begin(), ref_kept.end());
    assert(oct_opt.size() == ref_kept.size());
    for (size_t i = 0; i < oct_opt.size(); ++i) {
        assert(oct_opt[i].x == kps[ref_kept[i]].x && oct_opt[i].y == kps[ref_kept[i]].y &&
               oct_opt[i].level == kps[ref_kept[i]].level && oct_opt[i].score == kps[ref_kept[i]].score &&
               oct_opt[i].angle_u16 == kps[ref_kept[i]].angle_u16);
    }

    // 3. Burst staging round-trip via FakeMmio extractFrame + matchJob (2 calls exercising buffer reuse)
    vslam_ps::FramePacket syn_pkt;
    syn_pkt.header.frame_id = 77u;
    syn_pkt.header.width = 64u;
    syn_pkt.header.height = 64u;
    syn_pkt.keypoints.assign(kps.begin(), kps.begin() + 16);
    const auto syn_buf_a = vslam_ps::serializeBufferA(syn_pkt);
    std::vector<uint8_t> syn_match(8u, 0u);
    const uint32_t m0 = (5u << 16) | 0u;
    const uint32_t m1 = (511u << 16) | 0xFFFFu;
    std::memcpy(syn_match.data() + 0, &m0, 4u);
    std::memcpy(syn_match.data() + 4, &m1, 4u);

    std::vector<WriteOp> log;
    auto dma_mem = std::make_unique<HeapDmaBuf>(4u * 1024u * 1024u, 0x10000000ULL);
    HeapDmaBuf* dma_raw = dma_mem.get();
    auto pl = std::make_unique<FakeMmio>("pl", &log, dma_raw, nullptr, std::vector<uint8_t>{}, std::vector<uint8_t>{});
    FakeMmio* pl_raw = pl.get();
    pl_raw->regs[vslam_pl::EXT_REG_IMG_DIM] = (64u << 16) | 64u;
    auto dma0 = std::make_unique<FakeMmio>("dma0", &log, dma_raw, pl_raw, syn_buf_a, std::vector<uint8_t>{});
    auto dma1 = std::make_unique<FakeMmio>("dma1", &log, dma_raw, pl_raw, std::vector<uint8_t>{}, syn_match);
    vslam_ps::FpgaVslamDriver drv(std::move(pl), std::move(dma0), std::move(dma1), std::move(dma_mem), true, 1000u);
    std::vector<uint8_t> img64(64u * 64u, 128u);
    const auto p1 = drv.extractFrame(img64.data(), 64u, 64u, 77u);
    const auto p2 = drv.extractFrame(img64.data(), 64u, 64u, 77u);
    assert(p1.keypoints.size() == 16u && p2.keypoints.size() == 16u);
    std::vector<vslam_ps::MatcherFeature> tf(2), qf(2);
    tf[0].x = 10; tf[0].y = 10; tf[1].x = 20; tf[1].y = 20;
    qf[0].x = 10; qf[0].y = 10; qf[1].x = 20; qf[1].y = 20;
    vslam_ps::MatcherGridConfig mg; mg.img_w = 64u; mg.img_h = 64u;
    const auto job = vslam_ps::packMatcherJob(tf, qf, mg);
    const auto r1 = drv.matchJob(job, false);
    const auto r2 = drv.matchJob(job, false);
    assert(r1.size() == 2u && r1[0].train_idx == 0 && r1[0].dist == 5u && r1[1].train_idx == -1);
    assert(r2.size() == 2u && r2[0].train_idx == 0 && r2[0].dist == 5u && r2[1].train_idx == -1);

    std::cout << "[PASS] Test 12: Tier 1 flat OctTree & integer Harris bit-exact parity (4500 kps) + burst DMA reuse\n";
}

}  // namespace

int main() {
    try {
        test1ConfigParity();
        test2BufferARoundTrip();
        test3EurocBufferBParity();
        test4HardwareProtocol();
        test5OctTree();
        test6RuntimeFlagsAndTelemetry();
        test7OrbSlam3BridgeInvariants();
        test8AdaptiveFastController();
        test9PerLevelScaledOctTree();
        test10FixesAndAbortRace();
        test11SparseHarrisRescore();
        test12Tier1ParityAndBurst();
    } catch (const std::exception& e) {
        std::cerr << "EXCEPTION: " << e.what() << "\nCPP_DRIVER_TEST: FAIL\n";
        return 1;
    }
    std::cout << "CPP_DRIVER_TEST: PASS\n";
    return 0;
}
