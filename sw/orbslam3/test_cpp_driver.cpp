// ============================================================================
// test_cpp_driver.cpp
// Self-checking C++17 verification suite (Tests 1-5) for the Track-2 KR260
// PS driver, Buffer-A/B codecs, OctTree culling, and EuRoC bit-exact parity.
// ============================================================================

#include "fpga_vslam_driver.hpp"

extern "C" {
#include "orb_host.h"
#include "orb_match.h"
}

#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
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

    uint32_t read32(uint32_t offset) override {
        auto it = regs.find(offset);
        return (it == regs.end()) ? 0u : it->second;
    }

    void write32(uint32_t offset, uint32_t value) override {
        log_->push_back(WriteOp{name_, offset, value});
        if (name_.rfind("dma", 0) == 0 &&
            (offset == vslam_pl::DMA_MM2S_DMACR || offset == vslam_pl::DMA_S2MM_DMACR) &&
            (value & vslam_pl::DMA_CR_RESET)) {
            regs[offset] = 0u;
            return;
        }
        regs[offset] = value;

        if (name_ == "dma0" && offset == vslam_pl::DMA_MM2S_LENGTH) {
            const uint64_t s2mm_da = static_cast<uint64_t>(regs[vslam_pl::DMA_S2MM_DA])
                                   | (static_cast<uint64_t>(regs[vslam_pl::DMA_S2MM_DA_MSB]) << 32);
            const size_t dst_off = static_cast<size_t>(s2mm_da - dma_buf_->physAddr());
            std::memcpy(dma_buf_->data() + dst_off, fake_buf_a_.data(), fake_buf_a_.size());
            regs[vslam_pl::DMA_MM2S_DMASR] = vslam_pl::DMA_SR_IDLE;
            regs[vslam_pl::DMA_S2MM_DMASR] = vslam_pl::DMA_SR_IDLE;
            regs[vslam_pl::DMA_S2MM_LENGTH] = static_cast<uint32_t>(fake_buf_a_.size());
            pl_peer_->regs[vslam_pl::EXT_REG_CTRL]     = vslam_pl::EXT_STAT_DONE;
            pl_peer_->regs[vslam_pl::EXT_REG_N_PIXELS] = 320u * 240u;
            pl_peer_->regs[vslam_pl::EXT_REG_STATUS]   = 0u;
            pl_peer_->regs[vslam_pl::EXT_REG_ERR_STAT] = 0u;
        } else if (name_ == "dma1" && offset == vslam_pl::DMA_MM2S_LENGTH) {
            const uint64_t s2mm_da = static_cast<uint64_t>(regs[vslam_pl::DMA_S2MM_DA])
                                   | (static_cast<uint64_t>(regs[vslam_pl::DMA_S2MM_DA_MSB]) << 32);
            const size_t dst_off = static_cast<size_t>(s2mm_da - dma_buf_->physAddr());
            std::memcpy(dma_buf_->data() + dst_off, fake_match_bytes_.data(), fake_match_bytes_.size());
            regs[vslam_pl::DMA_MM2S_DMASR] = vslam_pl::DMA_SR_IDLE;
            regs[vslam_pl::DMA_S2MM_DMASR] = vslam_pl::DMA_SR_IDLE;
            regs[vslam_pl::DMA_S2MM_LENGTH] = static_cast<uint32_t>(fake_match_bytes_.size());
            pl_peer_->regs[vslam_pl::MAT_REG_CTRL]      = vslam_pl::MAT_STAT_DONE;
            pl_peer_->regs[vslam_pl::MAT_REG_N_MATCHES] = 1u;
        }
    }

private:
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

    // Verify 32-bit DDR_LOW guard rejects physAddr >= 2 GB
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
        (void)hi_drv.extractFrame(img.data(), 320u, 240u);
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

}  // namespace

int main() {
    try {
        test1ConfigParity();
        test2BufferARoundTrip();
        test3EurocBufferBParity();
        test4HardwareProtocol();
        test5OctTree();
    } catch (const std::exception& e) {
        std::cerr << "EXCEPTION: " << e.what() << "\nCPP_DRIVER_TEST: FAIL\n";
        return 1;
    }
    std::cout << "CPP_DRIVER_TEST: PASS\n";
    return 0;
}
