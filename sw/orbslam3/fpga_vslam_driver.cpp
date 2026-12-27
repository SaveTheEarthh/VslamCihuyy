// ============================================================================
// fpga_vslam_driver.cpp
// C++17 KR260 UIO/u-dma-buf driver + Buffer-A/B codecs + OctTree culling.
// ============================================================================
#include "fpga_vslam_driver.hpp"
#include "pl_plugin_abi.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstring>
#include <dlfcn.h>
#include <fcntl.h>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <sys/mman.h>
#include <unistd.h>

namespace vslam_ps {

namespace {

constexpr uint32_t kCoordFieldBits = 20u;

inline size_t align4k(size_t n) {
    return (n + 4095u) & ~size_t(4095u);
}

inline uint16_t readLe16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline uint32_t readLe32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0])
         | (static_cast<uint32_t>(p[1]) << 8)
         | (static_cast<uint32_t>(p[2]) << 16)
         | (static_cast<uint32_t>(p[3]) << 24);
}

inline uint64_t readLe64(const uint8_t* p) {
    return static_cast<uint64_t>(readLe32(p))
         | (static_cast<uint64_t>(readLe32(p + 4)) << 32);
}

inline void writeLe64(uint8_t* p, uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        p[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFFu);
    }
}

uint64_t readSysfsUint(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        throw std::runtime_error("Failed to open sysfs attribute: " + path);
    }
    std::string val;
    ifs >> val;
    return std::stoull(val, nullptr, 0);
}

struct OctNode {
    float               x0 = 0.0f, x1 = 0.0f, y0 = 0.0f, y1 = 0.0f;
    std::vector<size_t> idxs;
};

inline void dmaMemoryBarrier() {
#if defined(__aarch64__)
    asm volatile("dsb sy" ::: "memory");
#else
    std::atomic_thread_fence(std::memory_order_seq_cst);
#endif
}

constexpr uint32_t kXrtNullBo = 0xFFFFFFFFu;

struct XrtBoProperties {
    uint32_t handle;
    uint32_t flags;
    uint64_t size;
    uint64_t paddr;
    int32_t  reserved;
    uint8_t  pad[64];
};

using FnXclOpen            = void*    (*)(unsigned int, const char*, int);
using FnXclClose           = void     (*)(void*);
using FnXclAllocBO         = uint32_t (*)(void*, size_t, int, unsigned int);
using FnXclFreeBO          = void     (*)(void*, uint32_t);
using FnXclMapBO           = void*    (*)(void*, uint32_t, bool);
using FnXclUnmapBO         = int      (*)(void*, uint32_t, void*);
using FnXclGetBOProperties = int      (*)(void*, uint32_t, XrtBoProperties*);

template <typename Fn>
Fn ptrToFn(void* raw) {
    Fn fn = nullptr;
    static_assert(sizeof(fn) == sizeof(raw), "function pointer size mismatch");
    std::memcpy(&fn, &raw, sizeof(fn));
    return fn;
}

template <typename Fn>
Fn loadXrtSym(void* dl, const char* sym, bool required = true) {
    void* raw = ::dlsym(dl, sym);
    if (raw == nullptr && required) {
        throw std::runtime_error(std::string("XrtDmaBuf: missing symbol ") + sym);
    }
    return ptrToFn<Fn>(raw);
}

std::unique_ptr<IDmaBuffer> createDmaBuffer(const vslam_pl::FpgaDriverConfig& cfg) {
    std::string mode = cfg.cma_backend;
    for (char& c : mode) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    if (mode == "udmabuf") {
        return std::make_unique<UdmaBuf>(cfg.udmabuf_name);
    }
    if (mode == "xrt") {
        return std::make_unique<XrtDmaBuf>(cfg.cma_size_bytes, cfg.xrt_device_idx);
    }
    if (mode == "auto") {
        const std::string sys_phys = "/sys/class/u-dma-buf/" + cfg.udmabuf_name + "/phys_addr";
        if (::access(sys_phys.c_str(), R_OK) == 0) {
            return std::make_unique<UdmaBuf>(cfg.udmabuf_name);
        }
        return std::make_unique<XrtDmaBuf>(cfg.cma_size_bytes, cfg.xrt_device_idx);
    }
    throw std::invalid_argument("Unknown CMA backend '" + cfg.cma_backend + "' (expected auto|xrt|udmabuf)");
}

}  // namespace

// ---- UioMmio & UdmaBuf -----------------------------------------------------

UioMmio::UioMmio(const std::string& dev_path, size_t map_size) : map_size_(map_size) {
    fd_ = ::open(dev_path.c_str(), O_RDWR | O_SYNC);
    if (fd_ < 0) {
        throw std::runtime_error("UioMmio: failed to open " + dev_path);
    }
    map_base_ = ::mmap(nullptr, map_size_, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
    if (map_base_ == MAP_FAILED) {
        map_base_ = nullptr;
        ::close(fd_);
        fd_ = -1;
        throw std::runtime_error("UioMmio: mmap failed for " + dev_path);
    }
}

UioMmio::~UioMmio() {
    if (map_base_ != nullptr) {
        ::munmap(map_base_, map_size_);
        map_base_ = nullptr;
    }
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

uint32_t UioMmio::read32(uint32_t offset) {
    if (offset + 4u > map_size_) {
        throw std::out_of_range("UioMmio::read32 offset out of range");
    }
    const volatile uint32_t* reg =
        reinterpret_cast<const volatile uint32_t*>(static_cast<const uint8_t*>(map_base_) + offset);
    return *reg;
}

void UioMmio::write32(uint32_t offset, uint32_t value) {
    if (offset + 4u > map_size_) {
        throw std::out_of_range("UioMmio::write32 offset out of range");
    }
    volatile uint32_t* reg =
        reinterpret_cast<volatile uint32_t*>(static_cast<uint8_t*>(map_base_) + offset);
    *reg = value;
}

DevMemMmio::DevMemMmio(uint64_t phys_addr, size_t map_size) : map_size_(map_size) {
    const long pg = ::sysconf(_SC_PAGESIZE);
    const uint64_t page_size = (pg > 0) ? static_cast<uint64_t>(pg) : 4096ULL;
    const uint64_t page_base = phys_addr & ~(page_size - 1ULL);
    page_off_ = static_cast<size_t>(phys_addr - page_base);
    map_len_  = page_off_ + map_size_;

    fd_ = ::open("/dev/mem", O_RDWR | O_SYNC);
    if (fd_ < 0) {
        throw std::runtime_error("DevMemMmio: failed to open /dev/mem (run with sudo)");
    }
    map_base_ = ::mmap(
        nullptr, map_len_, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, static_cast<off_t>(page_base));
    if (map_base_ == MAP_FAILED) {
        map_base_ = nullptr;
        ::close(fd_);
        fd_ = -1;
        std::ostringstream oss;
        oss << "DevMemMmio: mmap failed at phys=0x" << std::hex << phys_addr;
        throw std::runtime_error(oss.str());
    }
}

DevMemMmio::~DevMemMmio() {
    if (map_base_ != nullptr) {
        ::munmap(map_base_, map_len_);
        map_base_ = nullptr;
    }
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

uint32_t DevMemMmio::read32(uint32_t offset) {
    if (offset + 4u > map_size_) {
        throw std::out_of_range("DevMemMmio::read32 offset out of range");
    }
    const volatile uint32_t* reg = reinterpret_cast<const volatile uint32_t*>(
        static_cast<const uint8_t*>(map_base_) + page_off_ + offset);
    return *reg;
}

void DevMemMmio::write32(uint32_t offset, uint32_t value) {
    if (offset + 4u > map_size_) {
        throw std::out_of_range("DevMemMmio::write32 offset out of range");
    }
    volatile uint32_t* reg = reinterpret_cast<volatile uint32_t*>(
        static_cast<uint8_t*>(map_base_) + page_off_ + offset);
    *reg = value;
}

UdmaBuf::UdmaBuf(const std::string& name) {
    const std::string sys_dir = "/sys/class/u-dma-buf/" + name;
    phys_addr_ = readSysfsUint(sys_dir + "/phys_addr");
    size_      = static_cast<size_t>(readSysfsUint(sys_dir + "/size"));

    const std::string dev_path = "/dev/" + name;
    fd_ = ::open(dev_path.c_str(), O_RDWR | O_SYNC);
    if (fd_ < 0) {
        throw std::runtime_error("UdmaBuf: failed to open " + dev_path);
    }
    map_base_ = ::mmap(nullptr, size_, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
    if (map_base_ == MAP_FAILED) {
        map_base_ = nullptr;
        ::close(fd_);
        fd_ = -1;
        throw std::runtime_error("UdmaBuf: mmap failed for " + dev_path);
    }
}

UdmaBuf::~UdmaBuf() {
    if (map_base_ != nullptr) {
        ::munmap(map_base_, size_);
        map_base_ = nullptr;
    }
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

XrtDmaBuf::XrtDmaBuf(size_t size_bytes, uint32_t device_idx, uint32_t flags, const char* lib_override) {
    const size_t alloc_size = align4k(std::max<size_t>(4096u, size_bytes));
    if (lib_override != nullptr) {
        dl_handle_ = ::dlopen(lib_override, RTLD_LAZY);
    } else {
        dl_handle_ = ::dlopen("libxrt_core.so.2", RTLD_LAZY);
        if (dl_handle_ == nullptr) {
            dl_handle_ = ::dlopen("libxrt_core.so", RTLD_LAZY);
        }
    }
    if (dl_handle_ == nullptr) {
        const char* err = ::dlerror();
        throw std::runtime_error(std::string("XrtDmaBuf: failed to load libxrt_core: ") +
                                 (err != nullptr ? err : "unknown error"));
    }

    try {
        fn_close_    = ::dlsym(dl_handle_, "xclClose");
        fn_free_bo_  = ::dlsym(dl_handle_, "xclFreeBO");
        fn_unmap_bo_ = ::dlsym(dl_handle_, "xclUnmapBO");
        if (fn_close_ == nullptr || fn_free_bo_ == nullptr) {
            throw std::runtime_error("XrtDmaBuf: missing xclClose or xclFreeBO in libxrt_core");
        }

        const auto fn_open  = loadXrtSym<FnXclOpen>(dl_handle_, "xclOpen");
        const auto fn_alloc = loadXrtSym<FnXclAllocBO>(dl_handle_, "xclAllocBO");
        const auto fn_map   = loadXrtSym<FnXclMapBO>(dl_handle_, "xclMapBO");
        const auto fn_props = loadXrtSym<FnXclGetBOProperties>(dl_handle_, "xclGetBOProperties");

        xrt_dev_ = fn_open(device_idx, nullptr, 0);
        if (xrt_dev_ == nullptr) {
            std::ostringstream oss;
            oss << "XrtDmaBuf: xclOpen(" << device_idx << ") returned null (need sudo or bitstream loaded?)";
            throw std::runtime_error(oss.str());
        }

        bo_handle_ = fn_alloc(xrt_dev_, alloc_size, 0, flags);
        if (bo_handle_ == kXrtNullBo || bo_handle_ >= 0x80000000u) {
            const uint32_t bad_bo = bo_handle_;
            bo_handle_ = kXrtNullBo;
            std::ostringstream oss;
            oss << "XrtDmaBuf: xclAllocBO(" << alloc_size << " B, flags=0x" << std::hex << flags
                << ") failed (bo=0x" << bad_bo << ")";
            throw std::runtime_error(oss.str());
        }

        XrtBoProperties prop{};
        const int rc = fn_props(xrt_dev_, bo_handle_, &prop);
        if (rc != 0 || prop.size < alloc_size || prop.paddr == 0ULL || prop.paddr == ~0ULL) {
            std::ostringstream oss;
            oss << "XrtDmaBuf: xclGetBOProperties failed rc=" << rc
                << " size=" << prop.size << " paddr=0x" << std::hex << prop.paddr;
            throw std::runtime_error(oss.str());
        }

        size_      = static_cast<size_t>(prop.size);
        phys_addr_ = prop.paddr;

        map_base_ = fn_map(xrt_dev_, bo_handle_, true);
        if (map_base_ == nullptr || map_base_ == MAP_FAILED) {
            map_base_ = nullptr;
            throw std::runtime_error("XrtDmaBuf: xclMapBO returned null/MAP_FAILED");
        }
    } catch (...) {
        cleanup();
        throw;
    }
}

void XrtDmaBuf::cleanup() noexcept {
    if (map_base_ != nullptr) {
        if (fn_unmap_bo_ != nullptr && xrt_dev_ != nullptr && bo_handle_ != kXrtNullBo) {
            ptrToFn<FnXclUnmapBO>(fn_unmap_bo_)(xrt_dev_, bo_handle_, map_base_);
        } else if (size_ > 0) {
            ::munmap(map_base_, size_);
        }
        map_base_ = nullptr;
    }
    if (bo_handle_ != kXrtNullBo && xrt_dev_ != nullptr && fn_free_bo_ != nullptr) {
        ptrToFn<FnXclFreeBO>(fn_free_bo_)(xrt_dev_, bo_handle_);
        bo_handle_ = kXrtNullBo;
    }
    if (xrt_dev_ != nullptr && fn_close_ != nullptr) {
        ptrToFn<FnXclClose>(fn_close_)(xrt_dev_);
        xrt_dev_ = nullptr;
    }
    if (dl_handle_ != nullptr) {
        ::dlclose(dl_handle_);
        dl_handle_ = nullptr;
    }
    fn_close_    = nullptr;
    fn_free_bo_  = nullptr;
    fn_unmap_bo_ = nullptr;
    size_        = 0;
    phys_addr_   = 0;
}

XrtDmaBuf::~XrtDmaBuf() {
    cleanup();
}

// ---- Buffer-A Codec --------------------------------------------------------

bool parseBufferA(const uint8_t* data, size_t len, FramePacket& out, std::string* err) {
    auto fail = [&](const std::string& msg) -> bool {
        if (err) *err = msg;
        return false;
    };
    if (data == nullptr || len < vslam_cfg::HEADER_BYTES) {
        return fail("Buffer-A smaller than 64-byte header");
    }
    const uint64_t h0 = readLe64(data + 0);
    const uint32_t magic   = static_cast<uint32_t>(h0 & 0xFFFFFFFFULL);
    const uint16_t version = static_cast<uint16_t>((h0 >> 32) & 0xFFFFULL);
    if (magic != vslam_cfg::MAGIC_ORBK) {
        std::ostringstream oss;
        oss << "Buffer-A bad magic 0x" << std::hex << magic << " (expected 0x"
            << vslam_cfg::MAGIC_ORBK << ")";
        return fail(oss.str());
    }
    if (version != vslam_cfg::FMT_VER) {
        std::ostringstream oss;
        oss << "Buffer-A unsupported version " << version << " (expected " << vslam_cfg::FMT_VER << ")";
        return fail(oss.str());
    }

    const uint64_t h1 = readLe64(data + 8);
    const uint64_t h2 = readLe64(data + 16);
    const uint64_t h3 = readLe64(data + 24);
    const uint64_t h4 = readLe64(data + 32);
    const uint64_t h5 = readLe64(data + 40);

    const uint32_t n_records = static_cast<uint32_t>((h1 >> 32) & 0xFFFFFFFFULL);
    const size_t expected_bytes =
        static_cast<size_t>(vslam_cfg::HEADER_BYTES) +
        static_cast<size_t>(n_records) * static_cast<size_t>(vslam_cfg::RECORD_BYTES);
    if (len != expected_bytes) {
        std::ostringstream oss;
        oss << "Buffer-A size " << len << " != expected " << expected_bytes;
        return fail(oss.str());
    }

    out.header.version      = version;
    out.header.frame_id     = static_cast<uint32_t>(h1 & 0xFFFFFFFFULL);
    out.header.n_records    = n_records;
    out.header.timestamp_ns = h2;
    out.header.width        = static_cast<uint16_t>(h3 & 0xFFFFULL);
    out.header.height       = static_cast<uint16_t>((h3 >> 16) & 0xFFFFULL);
    out.header.n_dropped    = static_cast<uint16_t>((h3 >> 32) & 0xFFFFULL);
    out.header.status       = static_cast<uint16_t>((h3 >> 48) & 0xFFFFULL);
    for (int i = 0; i < 4; ++i) {
        out.header.level_counts[i]     = static_cast<uint16_t>((h4 >> (16 * i)) & 0xFFFFULL);
        out.header.level_counts[i + 4] = static_cast<uint16_t>((h5 >> (16 * i)) & 0xFFFFULL);
    }

    out.keypoints.resize(n_records);
    for (uint32_t i = 0; i < n_records; ++i) {
        const uint8_t* rec = data + vslam_cfg::HEADER_BYTES + static_cast<size_t>(i) * vslam_cfg::RECORD_BYTES;
        KeypointRecord& kp = out.keypoints[i];
        std::memcpy(kp.desc.data(), rec, 32);
        const uint64_t w4 = readLe64(rec + 32);
        kp.x         = static_cast<float>(w4 & 0xFFFULL);
        kp.y         = static_cast<float>((w4 >> 12) & 0xFFFULL);
        kp.level     = static_cast<uint8_t>((w4 >> 24) & 0x7ULL);
        kp.valid     = ((w4 >> 27) & 0x1ULL) != 0;
        kp.score     = static_cast<uint16_t>((w4 >> 28) & 0xFFFFULL);
        kp.angle_u16 = static_cast<uint16_t>((w4 >> 44) & 0xFFFFULL);
    }
    return true;
}

std::vector<uint8_t> serializeBufferA(const FramePacket& pkt) {
    const uint32_t n_records = static_cast<uint32_t>(pkt.keypoints.size());
    std::array<uint16_t, 8> lvl_counts{};
    for (const auto& kp : pkt.keypoints) {
        lvl_counts[kp.level & 0x7u]++;
    }

    std::vector<uint8_t> out(
        static_cast<size_t>(vslam_cfg::HEADER_BYTES) +
        static_cast<size_t>(n_records) * static_cast<size_t>(vslam_cfg::RECORD_BYTES),
        0);

    const uint64_t h0 = static_cast<uint64_t>(vslam_cfg::MAGIC_ORBK)
                      | (static_cast<uint64_t>(pkt.header.version) << 32);
    const uint64_t h1 = static_cast<uint64_t>(pkt.header.frame_id)
                      | (static_cast<uint64_t>(n_records) << 32);
    const uint64_t h2 = pkt.header.timestamp_ns;
    const uint64_t h3 = static_cast<uint64_t>(pkt.header.width)
                      | (static_cast<uint64_t>(pkt.header.height) << 16)
                      | (static_cast<uint64_t>(pkt.header.n_dropped) << 32)
                      | (static_cast<uint64_t>(pkt.header.status) << 48);
    uint64_t h4 = 0, h5 = 0;
    for (int i = 0; i < 4; ++i) {
        h4 |= static_cast<uint64_t>(lvl_counts[i]) << (16 * i);
        h5 |= static_cast<uint64_t>(lvl_counts[i + 4]) << (16 * i);
    }

    writeLe64(out.data() + 0, h0);
    writeLe64(out.data() + 8, h1);
    writeLe64(out.data() + 16, h2);
    writeLe64(out.data() + 24, h3);
    writeLe64(out.data() + 32, h4);
    writeLe64(out.data() + 40, h5);
    writeLe64(out.data() + 48, 0ULL);
    writeLe64(out.data() + 56, 0ULL);

    for (uint32_t i = 0; i < n_records; ++i) {
        const KeypointRecord& kp = pkt.keypoints[i];
        uint8_t* rec = out.data() + vslam_cfg::HEADER_BYTES + static_cast<size_t>(i) * vslam_cfg::RECORD_BYTES;
        std::memcpy(rec, kp.desc.data(), 32);
        const uint64_t xi = static_cast<uint64_t>(std::llround(kp.x)) & 0xFFFULL;
        const uint64_t yi = static_cast<uint64_t>(std::llround(kp.y)) & 0xFFFULL;
        const uint64_t w4 = xi
                          | (yi << 12)
                          | (static_cast<uint64_t>(kp.level & 0x7u) << 24)
                          | (static_cast<uint64_t>(kp.valid ? 1u : 0u) << 27)
                          | (static_cast<uint64_t>(kp.score) << 28)
                          | (static_cast<uint64_t>(kp.angle_u16) << 44);
        writeLe64(rec + 32, w4);
    }
    return out;
}

// ---- OctTree Spatial Distribution (ORB-SLAM3 per-level mirror) -------------

static std::vector<size_t> distributeOctTreeLevelIndices(
    const std::vector<KeypointRecord>& in,
    const std::vector<size_t>& level_indices,
    float box_w,
    float box_h,
    size_t max_features)
{
    if (max_features == 0 || level_indices.size() <= max_features) {
        return level_indices;
    }

    const int n_ini = std::max(1, static_cast<int>(std::llround(
        static_cast<double>(box_w) / static_cast<double>(std::max(1.0f, box_h)))));
    const float h_step = box_w / static_cast<float>(n_ini);

    std::vector<OctNode> nodes;
    nodes.reserve(max_features + 8);
    for (int i = 0; i < n_ini; ++i) {
        const float x0 = static_cast<float>(i) * h_step;
        const float x1 = static_cast<float>(i + 1) * h_step;
        OctNode node{x0, x1, 0.0f, box_h, {}};
        for (size_t idx : level_indices) {
            const float x = in[idx].x;
            if ((x >= x0 && x < x1) || (i == n_ini - 1 && x <= x1)) {
                node.idxs.push_back(idx);
            }
        }
        if (!node.idxs.empty()) {
            nodes.push_back(std::move(node));
        }
    }

    while (nodes.size() < max_features) {
        std::vector<size_t> splittable;
        for (size_t i = 0; i < nodes.size(); ++i) {
            if (nodes[i].idxs.size() > 1) {
                splittable.push_back(i);
            }
        }
        if (splittable.empty()) {
            break;
        }
        std::sort(splittable.begin(), splittable.end(), [&](size_t a, size_t b) {
            return nodes[a].idxs.size() > nodes[b].idxs.size();
        });

        size_t budget = max_features - nodes.size();
        std::vector<bool> split_mark(nodes.size(), false);
        std::vector<OctNode> new_nodes;

        for (size_t ni : splittable) {
            if (budget == 0) break;
            const OctNode& n = nodes[ni];
            const float xm = 0.5f * (n.x0 + n.x1);
            const float ym = 0.5f * (n.y0 + n.y1);
            std::array<std::vector<size_t>, 4> quads;
            for (size_t idx : n.idxs) {
                const auto& kp = in[idx];
                const int q = (kp.x < xm ? 0 : 1) + (kp.y < ym ? 0 : 2);
                quads[q].push_back(idx);
            }
            const float bx0[4] = {n.x0, xm, n.x0, xm};
            const float bx1[4] = {xm, n.x1, xm, n.x1};
            const float by0[4] = {n.y0, n.y0, ym, ym};
            const float by1[4] = {ym, ym, n.y1, n.y1};
            std::vector<OctNode> children;
            for (int q = 0; q < 4; ++q) {
                if (!quads[q].empty()) {
                    children.push_back(OctNode{bx0[q], bx1[q], by0[q], by1[q], std::move(quads[q])});
                }
            }
            if (children.size() > 1) {
                split_mark[ni] = true;
                budget = (budget >= (children.size() - 1)) ? (budget - (children.size() - 1)) : 0;
                for (auto& c : children) {
                    new_nodes.push_back(std::move(c));
                }
            }
        }

        if (new_nodes.empty()) break;

        std::vector<OctNode> next_nodes;
        next_nodes.reserve(nodes.size() + new_nodes.size());
        for (size_t i = 0; i < nodes.size(); ++i) {
            if (!split_mark[i]) {
                next_nodes.push_back(std::move(nodes[i]));
            }
        }
        for (auto& c : new_nodes) {
            next_nodes.push_back(std::move(c));
        }
        nodes = std::move(next_nodes);
    }

    std::vector<size_t> kept;
    kept.reserve(nodes.size());
    for (const auto& n : nodes) {
        if (n.idxs.empty()) continue;
        size_t best = n.idxs[0];
        for (size_t idx : n.idxs) {
            if (in[idx].score > in[best].score) {
                best = idx;
            }
        }
        kept.push_back(best);
    }
    if (kept.size() > max_features) {
        std::sort(kept.begin(), kept.end(), [&](size_t a, size_t b) {
            return in[a].score > in[b].score;
        });
        kept.resize(max_features);
    }
    return kept;
}

std::vector<KeypointRecord> distributeOctTree(
    const std::vector<KeypointRecord>& in,
    uint16_t width,
    uint16_t height,
    size_t max_features)
{
    if (max_features == 0 || in.size() <= max_features) {
        return in;
    }

    uint8_t max_lvl = 0;
    for (const auto& kp : in) {
        if (kp.level > max_lvl) max_lvl = kp.level;
    }
    const size_t n_levels = std::max<size_t>(
        static_cast<size_t>(vslam_cfg::PYR_LEVELS),
        static_cast<size_t>(max_lvl) + 1u);

    std::vector<std::vector<size_t>> buckets(n_levels);
    for (size_t k = 0; k < in.size(); ++k) {
        buckets[in[k].level].push_back(k);
    }

    // Geometric level quotas matching ORB_SLAM3::ORBextractor (1 / 1.2).
    std::vector<size_t> quota(n_levels, 0u);
    const double factor = 1.0 / vslam_cfg::PYR_SCALE_FACTOR;
    const double denom = 1.0 - std::pow(factor, static_cast<double>(n_levels));
    double n_desired = (denom > 1e-9)
        ? (static_cast<double>(max_features) * (1.0 - factor) / denom)
        : (static_cast<double>(max_features) / static_cast<double>(n_levels));

    size_t assigned = 0;
    for (size_t L = 0; L + 1 < n_levels; ++L) {
        const size_t q = static_cast<size_t>(std::max<long long>(0LL, std::llround(n_desired)));
        const size_t clamped = std::min(q, max_features - assigned);
        quota[L] = clamped;
        assigned += clamped;
        n_desired *= factor;
    }
    quota[n_levels - 1] = max_features - assigned;

    // Redistribute unused quota from sparse levels to levels with surplus keypoints.
    std::vector<size_t> alloc(n_levels, 0u);
    size_t surplus = 0;
    for (size_t L = 0; L < n_levels; ++L) {
        if (buckets[L].size() <= quota[L]) {
            alloc[L] = buckets[L].size();
            surplus += quota[L] - buckets[L].size();
        } else {
            alloc[L] = quota[L];
        }
    }
    while (surplus > 0) {
        bool progressed = false;
        for (size_t L = 0; L < n_levels && surplus > 0; ++L) {
            if (buckets[L].size() > alloc[L]) {
                const size_t add = std::min(surplus, buckets[L].size() - alloc[L]);
                alloc[L] += add;
                surplus -= add;
                progressed = true;
            }
        }
        if (!progressed) break;
    }

    std::vector<size_t> kept;
    kept.reserve(max_features);
    for (size_t L = 0; L < n_levels; ++L) {
        if (buckets[L].empty() || alloc[L] == 0) continue;
        const double scale = std::pow(vslam_cfg::PYR_SCALE_FACTOR, static_cast<double>(L));
        float lw = std::max(1.0f, static_cast<float>(std::llround(static_cast<double>(width) / scale)));
        float lh = std::max(1.0f, static_cast<float>(std::llround(static_cast<double>(height) / scale)));
        for (size_t idx : buckets[L]) {
            lw = std::max(lw, in[idx].x + 1.0f);
            lh = std::max(lh, in[idx].y + 1.0f);
        }
        std::vector<size_t> lvl_kept = distributeOctTreeLevelIndices(in, buckets[L], lw, lh, alloc[L]);
        kept.insert(kept.end(), lvl_kept.begin(), lvl_kept.end());
    }

    std::sort(kept.begin(), kept.end());
    std::vector<KeypointRecord> out;
    out.reserve(kept.size());
    for (size_t idx : kept) {
        out.push_back(in[idx]);
    }
    return out;
}

void applySparseHarrisRescore(
    const uint8_t* gray,
    uint16_t width,
    uint16_t height,
    std::vector<KeypointRecord>& keypoints)
{
    if (gray == nullptr || width < 7u || height < 7u || keypoints.empty()) {
        return;
    }
    const int W = static_cast<int>(width);
    const int H = static_cast<int>(height);
    auto pxAt = [&](int y, int x) -> int {
        const int cy = std::max(0, std::min(H - 1, y));
        const int cx = std::max(0, std::min(W - 1, x));
        return static_cast<int>(gray[static_cast<size_t>(cy) * static_cast<size_t>(W) + static_cast<size_t>(cx)]);
    };

    for (auto& kp : keypoints) {
        const double sc = std::pow(vslam_cfg::PYR_SCALE_FACTOR, static_cast<double>(kp.level));
        const int cx = static_cast<int>(std::llround(static_cast<double>(kp.x) * sc));
        const int cy = static_cast<int>(std::llround(static_cast<double>(kp.y) * sc));
        const int s  = std::max(1, static_cast<int>(std::llround(sc)));

        double sxx = 0.0, syy = 0.0, sxy = 0.0;
        for (int ky = -2; ky <= 2; ++ky) {
            const int py = cy + ky * s;
            for (int kx = -2; kx <= 2; ++kx) {
                const int px = cx + kx * s;
                const double ix = static_cast<double>(pxAt(py, px + s) - pxAt(py, px - s));
                const double iy = static_cast<double>(pxAt(py + s, px) - pxAt(py - s, px));
                sxx += ix * ix;
                syy += iy * iy;
                sxy += ix * iy;
            }
        }
        const double tr   = sxx + syy;
        const double det  = sxx * syy - sxy * sxy;
        const double resp = det - 0.04 * tr * tr;
        if (resp <= 0.0) {
            kp.score = 0u;
        } else {
            const long long q = std::llround(std::log1p(resp) * 2000.0);
            kp.score = static_cast<uint16_t>(std::max<long long>(1LL, std::min<long long>(65535LL, q)));
        }
    }
}

// ---- Buffer-B Packing Helpers ----------------------------------------------

std::array<uint16_t, vslam_cfg::MATCH_LIM_LEN> buildRatioTable(float ratio) {
    std::array<uint16_t, vslam_cfg::MATCH_LIM_LEN> lim{};
    for (int s = 0; s < vslam_cfg::MATCH_LIM_LEN; ++s) {
        int n = 0;
        const float thresh = static_cast<float>(s) * ratio;
        while (n <= 256 && (ratio <= 0.0f || static_cast<float>(n) < thresh)) {
            ++n;
        }
        lim[static_cast<size_t>(s)] = static_cast<uint16_t>(n);
    }
    return lim;
}

bool tryPackSignedQ11_8(float val, uint32_t& out) {
    constexpr uint32_t total_bits = 1u + static_cast<uint32_t>(vslam_cfg::BUF_B_COORD_INT_BITS)
                                       + static_cast<uint32_t>(vslam_cfg::BUF_B_COORD_FRAC_BITS);
    static_assert(total_bits <= kCoordFieldBits, "Coordinate Qm.n exceeds 20-bit matcher field");
    if (!std::isfinite(val)) {
        return false;
    }
    const double scaled = static_cast<double>(val) * static_cast<double>(1 << vslam_cfg::BUF_B_COORD_FRAC_BITS);
    const int64_t lim = 1LL << (kCoordFieldBits - 1u);
    if (scaled < static_cast<double>(-lim) - 0.5 || scaled >= static_cast<double>(lim) - 0.5) {
        return false;
    }
    const int64_t q = static_cast<int64_t>(scaled < 0.0 ? (scaled - 0.5) : (scaled + 0.5));
    if (q < -lim || q >= lim) {
        return false;
    }
    out = static_cast<uint32_t>(static_cast<int32_t>(q)) & ((1u << kCoordFieldBits) - 1u);
    return true;
}

uint32_t packSignedQ11_8(float val) {
    uint32_t out = 0u;
    if (!tryPackSignedQ11_8(val, out)) {
        throw std::out_of_range("packSignedQ11_8: coordinate non-finite or overflows 20-bit signed Q11.8");
    }
    return out;
}

uint32_t packUnsignedQ12_8(float val) {
    if (!std::isfinite(val)) {
        throw std::out_of_range("packUnsignedQ12_8: radius is non-finite");
    }
    const double scaled = static_cast<double>(val) * static_cast<double>(1 << vslam_cfg::BUF_B_COORD_FRAC_BITS);
    const int64_t lim = 1LL << kCoordFieldBits;
    if (scaled <= -0.5 || scaled >= static_cast<double>(lim) - 0.5) {
        throw std::out_of_range("packUnsignedQ12_8: radius overflows 20-bit unsigned field");
    }
    const int64_t q = static_cast<int64_t>(scaled < 0.0 ? (scaled - 0.5) : (scaled + 0.5));
    if (q < 0 || q >= lim) {
        throw std::out_of_range("packUnsignedQ12_8: radius overflows 20-bit unsigned field");
    }
    return static_cast<uint32_t>(q) & ((1u << kCoordFieldBits) - 1u);
}

MatcherJob packMatcherJob(
    const std::vector<MatcherFeature>& train_feats,
    const std::vector<MatcherFeature>& query_feats,
    const MatcherGridConfig& grid,
    float ratio,
    float win_r,
    uint32_t th_dist,
    bool one_to_one,
    bool check_orient,
    bool use_window,
    bool same_level_only)
{
    const int32_t gcols = grid.grid_cols;
    const int32_t grows = grid.grid_rows;
    const float w_inv = (grid.grid_w_inv > 0.0f)
        ? grid.grid_w_inv
        : (static_cast<float>(gcols) / static_cast<float>(std::max<uint16_t>(1, grid.img_w)));
    const float h_inv = (grid.grid_h_inv > 0.0f)
        ? grid.grid_h_inv
        : (static_cast<float>(grows) / static_cast<float>(std::max<uint16_t>(1, grid.img_h)));

    const int ncells = gcols * grows;
    std::vector<int32_t> cell_count(static_cast<size_t>(ncells) + 1u, 0);
    std::vector<std::pair<int32_t, int32_t>> resolved_cells(train_feats.size(), {-1, -1});

    for (size_t j = 0; j < train_feats.size(); ++j) {
        const auto& f = train_feats[j];
        uint32_t qx_chk = 0u;
        uint32_t qy_chk = 0u;
        if (!tryPackSignedQ11_8(f.x, qx_chk) || !tryPackSignedQ11_8(f.y, qy_chk)) {
            continue;
        }
        int32_t cx = f.cell_x;
        int32_t cy = f.cell_y;
        if (cx < 0 || cy < 0) {
            if (grid.require_in_grid) {
                continue;
            }
            cx = static_cast<int32_t>(std::floor((f.x - grid.min_x) * w_inv));
            cy = static_cast<int32_t>(std::floor((f.y - grid.min_y) * h_inv));
            cx = std::max<int32_t>(0, std::min<int32_t>(gcols - 1, cx));
            cy = std::max<int32_t>(0, std::min<int32_t>(grows - 1, cy));
        }
        if (cx >= 0 && cx < gcols && cy >= 0 && cy < grows) {
            resolved_cells[j] = {cx, cy};
            cell_count[static_cast<size_t>(cx * grows + cy + 1)]++;
        }
    }

    for (int c = 0; c < ncells; ++c) {
        cell_count[static_cast<size_t>(c + 1)] += cell_count[static_cast<size_t>(c)];
    }

    std::vector<int32_t> col_start(static_cast<size_t>(gcols) + 1u, 0);
    for (int cx = 0; cx <= gcols; ++cx) {
        col_start[static_cast<size_t>(cx)] = cell_count[static_cast<size_t>(cx * grows)];
    }

    const uint32_t n_train = static_cast<uint32_t>(cell_count[static_cast<size_t>(ncells)]);
    const uint32_t n_query = static_cast<uint32_t>(query_feats.size());
    if (n_train > static_cast<uint32_t>(vslam_cfg::MATCH_MAX_TRAIN) ||
        n_query > static_cast<uint32_t>(vslam_cfg::MATCH_MAX_QUERY)) {
        throw std::out_of_range("packMatcherJob: train/query count exceeds PL capacity");
    }

    MatcherJob job;
    job.n_train      = n_train;
    job.n_query      = n_query;
    job.th_dist      = th_dist;
    job.one_to_one   = one_to_one;
    job.check_orient = check_orient;
    job.sorted_train_indices.resize(n_train, -1);

    const size_t lim_len = static_cast<size_t>(vslam_cfg::MATCH_LIM_LEN);
    job.stream_u64.assign(lim_len + 5u * n_train + 6u * n_query, 0ULL);

    const auto lim = buildRatioTable(ratio);
    for (size_t i = 0; i < lim_len; ++i) {
        job.stream_u64[i] = static_cast<uint64_t>(lim[i]);
    }

    // Place sorted train descriptors + metadata at [lim_len .. lim_len + 5*n_train)
    for (size_t j = 0; j < train_feats.size(); ++j) {
        const int32_t cx = resolved_cells[j].first;
        const int32_t cy = resolved_cells[j].second;
        if (cx < 0) continue;
        const int32_t pos = cell_count[static_cast<size_t>(cx * grows + cy)]++;
        job.sorted_train_indices[static_cast<size_t>(pos)] = static_cast<int32_t>(j);

        const auto& f = train_feats[j];
        const size_t base = lim_len + 5u * static_cast<size_t>(pos);
        for (int w = 0; w < 4; ++w) {
            job.stream_u64[base + static_cast<size_t>(w)] = readLe64(f.desc.data() + 8 * w);
        }
        uint32_t tx = 0u;
        uint32_t ty = 0u;
        const bool t_valid = f.valid && tryPackSignedQ11_8(f.x, tx) && tryPackSignedQ11_8(f.y, ty);
        const uint64_t meta = static_cast<uint64_t>(tx)
                            | (static_cast<uint64_t>(ty) << 20)
                            | (static_cast<uint64_t>(f.angle_u16) << 40)
                            | (static_cast<uint64_t>(f.level & 0x7u) << 56)
                            | (static_cast<uint64_t>(t_valid ? 1u : 0u) << 63);
        job.stream_u64[base + 4u] = meta;
    }

    // Pack query descriptors + metadata at [lim_len + 5*n_train ..)
    const uint32_t rq = packUnsignedQ12_8(win_r);
    for (size_t i = 0; i < query_feats.size(); ++i) {
        const auto& q = query_feats[i];
        uint32_t qx = 0u;
        uint32_t qy = 0u;
        bool valid = q.valid && tryPackSignedQ11_8(q.x, qx) && tryPackSignedQ11_8(q.y, qy);
        uint32_t lo = 0;
        uint32_t hi = n_train;

        if (valid && grid.use_grid_ranges) {
            int32_t min_cx = static_cast<int32_t>(std::floor((q.x - grid.min_x - win_r) * w_inv));
            int32_t max_cx = static_cast<int32_t>(std::ceil((q.x - grid.min_x + win_r) * w_inv));
            int32_t min_cy = static_cast<int32_t>(std::floor((q.y - grid.min_y - win_r) * h_inv));
            int32_t max_cy = static_cast<int32_t>(std::ceil((q.y - grid.min_y + win_r) * h_inv));
            if (!grid.require_in_grid) {
                min_cx = std::max<int32_t>(0, std::min<int32_t>(gcols - 1, min_cx));
                max_cx = std::max<int32_t>(0, std::min<int32_t>(gcols - 1, max_cx));
                min_cy = std::max<int32_t>(0, std::min<int32_t>(grows - 1, min_cy));
                max_cy = std::max<int32_t>(0, std::min<int32_t>(grows - 1, max_cy));
            } else {
                min_cx = std::max<int32_t>(0, min_cx);
                max_cx = std::min<int32_t>(gcols - 1, max_cx);
                min_cy = std::max<int32_t>(0, min_cy);
                max_cy = std::min<int32_t>(grows - 1, max_cy);
            }
            if (min_cx >= gcols || max_cx < 0 || min_cy >= grows || max_cy < 0 || max_cx < min_cx || max_cy < min_cy) {
                valid = false;
                lo = 0;
                hi = 0;
            } else {
                lo = static_cast<uint32_t>(col_start[static_cast<size_t>(min_cx)]);
                hi = static_cast<uint32_t>(col_start[static_cast<size_t>(max_cx + 1)]);
            }
        } else if (!valid) {
            lo = 0;
            hi = 0;
        }

        const uint8_t min_lvl = same_level_only ? q.level : q.min_level;
        const uint8_t max_lvl = same_level_only
            ? q.level
            : (q.max_level >= q.min_level ? q.max_level : static_cast<uint8_t>(vslam_cfg::PYR_LEVELS - 1));

        const uint64_t m0 = static_cast<uint64_t>(qx)
                          | (static_cast<uint64_t>(qy) << 20)
                          | (static_cast<uint64_t>(rq) << 40);
        const uint64_t m1 = static_cast<uint64_t>(q.angle_u16)
                          | (static_cast<uint64_t>(lo & 0xFFFFu) << 16)
                          | (static_cast<uint64_t>(hi & 0xFFFFu) << 32)
                          | (static_cast<uint64_t>(min_lvl & 0x7u) << 48)
                          | (static_cast<uint64_t>(max_lvl & 0x7u) << 51)
                          | (static_cast<uint64_t>(use_window ? 1u : 0u) << 62)
                          | (static_cast<uint64_t>(valid ? 1u : 0u) << 63);

        const size_t base = lim_len + 5u * n_train + 6u * i;
        for (int w = 0; w < 4; ++w) {
            job.stream_u64[base + static_cast<size_t>(w)] = readLe64(q.desc.data() + 8 * w);
        }
        job.stream_u64[base + 4u] = m0;
        job.stream_u64[base + 5u] = m1;
    }

    return job;
}

// ---- FpgaVslamDriver Implementation ----------------------------------------

struct FpgaVslamDriver::PlPluginState {
    using FnName    = const char* (*)(void);
    using FnCreate  = VslamPlHandle* (*)(uint16_t, uint16_t);
    using FnDestroy = void (*)(VslamPlHandle*);
    using FnExtract = int (*)(VslamPlHandle*, const uint8_t*, uint16_t, uint16_t, uint32_t, uint64_t, uint8_t,
                              uint32_t, uint8_t*, uint32_t, uint32_t*, uint32_t*, uint32_t*);
    using FnMatch   = int (*)(VslamPlHandle*, const uint64_t*, uint32_t, uint32_t, uint32_t, uint32_t,
                              int, int, uint32_t*, uint32_t*);

    void*                 dl_handle  = nullptr;
    VslamPlHandle*        handle     = nullptr;
    FnName                fn_name    = nullptr;
    FnCreate              fn_create  = nullptr;
    FnDestroy             fn_destroy = nullptr;
    FnExtract             fn_extract = nullptr;
    FnMatch               fn_match   = nullptr;
    std::vector<uint8_t>  buf_a_scratch;
    std::vector<uint32_t> match_out_scratch;

    static std::unique_ptr<PlPluginState> load(const vslam_pl::FpgaDriverConfig& cfg);

    ~PlPluginState() {
        if (handle && fn_destroy) {
            fn_destroy(handle);
            handle = nullptr;
        }
        if (dl_handle) {
            dlclose(dl_handle);
            dl_handle = nullptr;
        }
    }
};

std::unique_ptr<FpgaVslamDriver::PlPluginState> FpgaVslamDriver::PlPluginState::load(const vslam_pl::FpgaDriverConfig& cfg) {
    std::vector<std::string> candidates;
    if (!cfg.pl_lib_path.empty()) {
        candidates.push_back(cfg.pl_lib_path);
    } else if (cfg.pl_backend == "cuda") {
        candidates = {
            "libvslam_cuda_pl.so",
            "build/libvslam_cuda_pl.so",
            "../../build/libvslam_cuda_pl.so",
            "/content/VslamCihuyy/build/libvslam_cuda_pl.so",
        };
    } else if (cfg.pl_backend == "cpu") {
        candidates = {
            "libvslam_cpu_pl.so",
            "build/libvslam_cpu_pl.so",
            "../../build/libvslam_cpu_pl.so",
            "/content/VslamCihuyy/build/libvslam_cpu_pl.so",
        };
    }

    auto st = std::make_unique<FpgaVslamDriver::PlPluginState>();
    std::string last_err;
    for (const auto& p : candidates) {
        void* dl = dlopen(p.c_str(), RTLD_NOW | RTLD_LOCAL);
        if (dl) {
            st->dl_handle = dl;
            break;
        }
        if (const char* e = dlerror()) last_err = e;
    }
    if (!st->dl_handle) {
        throw std::runtime_error("Failed to load PL plugin (" + cfg.pl_backend + "): " + last_err);
    }

    st->fn_name    = reinterpret_cast<FpgaVslamDriver::PlPluginState::FnName>(dlsym(st->dl_handle, "vslam_pl_name"));
    st->fn_create  = reinterpret_cast<FpgaVslamDriver::PlPluginState::FnCreate>(dlsym(st->dl_handle, "vslam_pl_create"));
    st->fn_destroy = reinterpret_cast<FpgaVslamDriver::PlPluginState::FnDestroy>(dlsym(st->dl_handle, "vslam_pl_destroy"));
    st->fn_extract = reinterpret_cast<FpgaVslamDriver::PlPluginState::FnExtract>(dlsym(st->dl_handle, "vslam_pl_extract"));
    st->fn_match   = reinterpret_cast<FpgaVslamDriver::PlPluginState::FnMatch>(dlsym(st->dl_handle, "vslam_pl_match"));
    if (!st->fn_create || !st->fn_destroy || !st->fn_extract || !st->fn_match) {
        throw std::runtime_error("PL plugin missing required pl_plugin_abi symbols");
    }

    st->handle = st->fn_create(cfg.pl_width, cfg.pl_height);
    if (!st->handle) {
        throw std::runtime_error("vslam_pl_create() returned null (check CUDA GPU / dimensions)");
    }
    st->buf_a_scratch.resize(vslam_cfg::MAX_BUF_A_BYTES);
    st->match_out_scratch.resize(vslam_cfg::MATCH_MAX_QUERY);
    return st;
}

FpgaVslamDriver::FpgaVslamDriver(const vslam_pl::FpgaDriverConfig& cfg)
    : addr_32bit_only_(cfg.addr_32bit_only),
      timeout_ms_(cfg.timeout_ms)
{
    if (!cfg.pl_lib_path.empty() || cfg.pl_backend == "cuda" || cfg.pl_backend == "cpu") {
        plugin_ = PlPluginState::load(cfg);
        img_w_  = cfg.pl_width;
        img_h_  = cfg.pl_height;
        return;
    }

    pl_ = cfg.use_devmem
        ? std::unique_ptr<IMmio>(std::make_unique<DevMemMmio>(cfg.pl_phys_addr, 0x1000u))
        : std::unique_ptr<IMmio>(std::make_unique<UioMmio>(cfg.pl_uio, 0x1000u));
    dma0_ = cfg.use_devmem
        ? std::unique_ptr<IMmio>(std::make_unique<DevMemMmio>(cfg.dma0_phys_addr, 0x10000u))
        : std::unique_ptr<IMmio>(std::make_unique<UioMmio>(cfg.dma0_uio, 0x10000u));
    dma1_ = cfg.use_devmem
        ? std::unique_ptr<IMmio>(std::make_unique<DevMemMmio>(cfg.dma1_phys_addr, 0x10000u))
        : std::unique_ptr<IMmio>(std::make_unique<UioMmio>(cfg.dma1_uio, 0x10000u));
    dma_buf_ = createDmaBuffer(cfg);
    initAndPartition();
}

FpgaVslamDriver::~FpgaVslamDriver() = default;

FpgaVslamDriver::FpgaVslamDriver(
    std::unique_ptr<IMmio> pl,
    std::unique_ptr<IMmio> dma0,
    std::unique_ptr<IMmio> dma1,
    std::unique_ptr<IDmaBuffer> dma_buf,
    bool addr_32bit_only,
    uint32_t timeout_ms)
    : pl_(std::move(pl)),
      dma0_(std::move(dma0)),
      dma1_(std::move(dma1)),
      dma_buf_(std::move(dma_buf)),
      addr_32bit_only_(addr_32bit_only),
      timeout_ms_(timeout_ms)
{
    initAndPartition();
}

void FpgaVslamDriver::initAndPartition() {
    resetDma(*dma0_, "axi_dma_0");
    resetDma(*dma1_, "axi_dma_1");
    const ProbeInfo info = probe();
    img_w_ = info.width;
    img_h_ = info.height;

    const size_t sz_pix   = align4k(std::max<size_t>(4096u, static_cast<size_t>(img_w_) * img_h_));
    const size_t sz_buf_a = align4k(vslam_cfg::MAX_BUF_A_BYTES);
    const size_t sz_buf_b = align4k(vslam_cfg::MAX_BUF_B_BYTES);
    const size_t sz_match = align4k(vslam_cfg::MAX_MATCH_OUT_BYTES);
    const size_t total_need = sz_pix + sz_buf_a + sz_buf_b + sz_match;

    if (dma_buf_->size() < total_need) {
        std::ostringstream oss;
        oss << "DMA buffer too small: have " << dma_buf_->size() << " B, need " << total_need << " B";
        throw std::runtime_error(oss.str());
    }

    uint8_t* base_ptr  = dma_buf_->data();
    const uint64_t base_phys = dma_buf_->physAddr();
    checkDmaRange(base_phys, total_need, "initAndPartition");

    size_t off = 0;
    slice_pix_   = DmaSlice{base_ptr + off, base_phys + off, sz_pix};   off += sz_pix;
    slice_buf_a_ = DmaSlice{base_ptr + off, base_phys + off, sz_buf_a}; off += sz_buf_a;
    slice_buf_b_ = DmaSlice{base_ptr + off, base_phys + off, sz_buf_b}; off += sz_buf_b;
    slice_match_ = DmaSlice{base_ptr + off, base_phys + off, sz_match};
}

void FpgaVslamDriver::checkDmaRange(uint64_t phys, size_t nbytes, const char* who) const {
    if (nbytes == 0) {
        throw std::invalid_argument(std::string(who) + ": zero-byte DMA transfer");
    }
    if (addr_32bit_only_ &&
        (phys >= vslam_pl::DDR_LOW_32B_LIMIT || nbytes > (vslam_pl::DDR_LOW_32B_LIMIT - phys))) {
        std::ostringstream oss;
        oss << who << ": physical buffer 0x" << std::hex << phys << " + 0x" << nbytes
            << " exceeds 2 GB 32-bit DDR_LOW limit";
        throw std::runtime_error(oss.str());
    }
}

void FpgaVslamDriver::resetDma(IMmio& dma, const char* name) {
    using clock = std::chrono::steady_clock;
    dma.write32(vslam_pl::DMA_MM2S_DMACR, vslam_pl::DMA_CR_RESET);
    dma.write32(vslam_pl::DMA_S2MM_DMACR, vslam_pl::DMA_CR_RESET);
    const auto t0 = clock::now();
    while ((dma.read32(vslam_pl::DMA_MM2S_DMACR) & vslam_pl::DMA_CR_RESET) ||
           (dma.read32(vslam_pl::DMA_S2MM_DMACR) & vslam_pl::DMA_CR_RESET)) {
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(clock::now() - t0).count();
        if (ms > static_cast<long>(timeout_ms_)) {
            throw std::runtime_error(std::string(name) + ": DMA reset timeout");
        }
    }
    dma.write32(vslam_pl::DMA_MM2S_DMASR, vslam_pl::DMA_SR_IOC_IRQ | vslam_pl::DMA_SR_ERR_IRQ);
    dma.write32(vslam_pl::DMA_S2MM_DMASR, vslam_pl::DMA_SR_IOC_IRQ | vslam_pl::DMA_SR_ERR_IRQ);
    dma.write32(vslam_pl::DMA_MM2S_DMACR, vslam_pl::DMA_CR_RUNSTOP);
    dma.write32(vslam_pl::DMA_S2MM_DMACR, vslam_pl::DMA_CR_RUNSTOP);
}

bool FpgaVslamDriver::abortEngineAndResetDma(
    uint32_t ctrl_reg,
    uint32_t abort_bit,
    uint32_t busy_mask,
    IMmio& dma,
    const DmaSlice& scratch_s2mm,
    const char* dma_name,
    bool throw_on_timeout)
{
    using clock = std::chrono::steady_clock;
    const bool pl_busy = (pl_->read32(ctrl_reg) & busy_mask) != 0u;
    if (pl_busy && scratch_s2mm.size > 0u) {
        const uint32_t s2mm_cr = dma.read32(vslam_pl::DMA_S2MM_DMACR);
        const uint32_t s2mm_sr = dma.read32(vslam_pl::DMA_S2MM_DMASR);
        const bool s2mm_errored = (s2mm_sr & vslam_pl::DMA_SR_ERR_MASK) != 0u;
        const bool s2mm_needs_arm = ((s2mm_cr & vslam_pl::DMA_CR_RUNSTOP) == 0u)
                                 || ((s2mm_sr & (vslam_pl::DMA_SR_HALTED | vslam_pl::DMA_SR_IDLE | vslam_pl::DMA_SR_IOC_IRQ)) != 0u);
        const uint32_t drain_bytes = static_cast<uint32_t>(std::min<size_t>(scratch_s2mm.size, 4096u));
        auto resetAndArm = [&]() {
            if (s2mm_errored) {
                resetDma(dma, dma_name);
                armS2mm(dma, scratch_s2mm, drain_bytes, dma_name);
            } else if (s2mm_needs_arm) {
                armS2mm(dma, scratch_s2mm, drain_bytes, dma_name);
            }
        };
        if (throw_on_timeout) {
            resetAndArm();
        } else {
            try {
                resetAndArm();
            } catch (...) {
            }
        }
    }

    pl_->write32(ctrl_reg, abort_bit);

    bool timed_out = false;
    const auto t0 = clock::now();
    while ((pl_->read32(ctrl_reg) & busy_mask) != 0u) {
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(clock::now() - t0).count();
        if (ms > static_cast<long>(timeout_ms_)) {
            timed_out = true;
            break;
        }
    }

    if (throw_on_timeout) {
        resetDma(dma, dma_name);
        if (timed_out) {
            throw std::runtime_error(std::string(dma_name) + ": PL abort busy timeout");
        }
    } else {
        try {
            resetDma(dma, dma_name);
        } catch (...) {
        }
    }
    return !timed_out;
}

void FpgaVslamDriver::armS2mm(IMmio& dma, const DmaSlice& dst, uint32_t max_bytes, const char* name) {
    checkDmaRange(dst.phys, max_bytes, name);
    dma.write32(vslam_pl::DMA_S2MM_DMASR, vslam_pl::DMA_SR_IOC_IRQ | vslam_pl::DMA_SR_ERR_IRQ);
    dma.write32(vslam_pl::DMA_S2MM_DMACR, vslam_pl::DMA_CR_RUNSTOP);
    dma.write32(vslam_pl::DMA_S2MM_DA, static_cast<uint32_t>(dst.phys & 0xFFFFFFFFULL));
    dma.write32(vslam_pl::DMA_S2MM_DA_MSB, static_cast<uint32_t>((dst.phys >> 32) & 0xFFFFFFFFULL));
    dma.write32(vslam_pl::DMA_S2MM_LENGTH, max_bytes);
}

void FpgaVslamDriver::startMm2s(IMmio& dma, const DmaSlice& src, uint32_t nbytes, const char* name) {
    checkDmaRange(src.phys, nbytes, name);
    dma.write32(vslam_pl::DMA_MM2S_DMASR, vslam_pl::DMA_SR_IOC_IRQ | vslam_pl::DMA_SR_ERR_IRQ);
    dma.write32(vslam_pl::DMA_MM2S_DMACR, vslam_pl::DMA_CR_RUNSTOP);
    dma.write32(vslam_pl::DMA_MM2S_SA, static_cast<uint32_t>(src.phys & 0xFFFFFFFFULL));
    dma.write32(vslam_pl::DMA_MM2S_SA_MSB, static_cast<uint32_t>((src.phys >> 32) & 0xFFFFFFFFULL));
    dmaMemoryBarrier();
    dma.write32(vslam_pl::DMA_MM2S_LENGTH, nbytes);
}

void FpgaVslamDriver::waitMm2s(IMmio& dma, const char* name) {
    using clock = std::chrono::steady_clock;
    const auto t0 = clock::now();
    while (true) {
        const uint32_t sr = dma.read32(vslam_pl::DMA_MM2S_DMASR);
        if (sr & vslam_pl::DMA_SR_ERR_MASK) {
            std::ostringstream oss;
            oss << name << " MM2S error DMASR=0x" << std::hex << sr;
            throw std::runtime_error(oss.str());
        }
        if (sr & vslam_pl::DMA_SR_IOC_IRQ) {
            return;
        }
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(clock::now() - t0).count();
        if (ms > static_cast<long>(timeout_ms_)) {
            throw std::runtime_error(std::string(name) + " MM2S timeout");
        }
    }
}

uint32_t FpgaVslamDriver::waitS2mm(IMmio& dma, const char* name) {
    using clock = std::chrono::steady_clock;
    const auto t0 = clock::now();
    while (true) {
        const uint32_t sr = dma.read32(vslam_pl::DMA_S2MM_DMASR);
        if (sr & vslam_pl::DMA_SR_ERR_MASK) {
            std::ostringstream oss;
            oss << name << " S2MM error DMASR=0x" << std::hex << sr;
            throw std::runtime_error(oss.str());
        }
        if (sr & vslam_pl::DMA_SR_IOC_IRQ) {
            dmaMemoryBarrier();
            return dma.read32(vslam_pl::DMA_S2MM_LENGTH);
        }
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(clock::now() - t0).count();
        if (ms > static_cast<long>(timeout_ms_)) {
            throw std::runtime_error(std::string(name) + " S2MM timeout");
        }
    }
}

ProbeInfo FpgaVslamDriver::probe() {
    if (plugin_) {
        return ProbeInfo{img_w_, img_h_, 0u, 0u};
    }
    const uint32_t dim = pl_->read32(vslam_pl::EXT_REG_IMG_DIM);
    const uint16_t w = static_cast<uint16_t>(dim & 0xFFFFu);
    const uint16_t h = static_cast<uint16_t>((dim >> 16) & 0xFFFFu);
    if (w == 0 || h == 0) {
        throw std::runtime_error("PL EXT_REG_IMG_DIM returned 0; is bitstream loaded?");
    }
    return ProbeInfo{
        w,
        h,
        pl_->read32(vslam_pl::EXT_REG_CTRL),
        pl_->read32(vslam_pl::MAT_REG_CTRL),
    };
}

FramePacket FpgaVslamDriver::extractFrame(
    const uint8_t* gray_u8,
    uint16_t width,
    uint16_t height,
    uint32_t frame_id,
    uint64_t timestamp_ns,
    uint8_t thr,
    ExtractStats* stats_out,
    uint32_t tile_cfg)
{
    std::lock_guard<std::mutex> lk(dma0_mtx_);
    if (gray_u8 == nullptr) {
        throw std::invalid_argument("extractFrame: null pixel pointer");
    }
    if (width != img_w_ || height != img_h_) {
        std::ostringstream oss;
        oss << "extractFrame: expected " << img_w_ << "x" << img_h_
            << " (probed PL IMG_DIM), got " << width << "x" << height;
        throw std::invalid_argument(oss.str());
    }

    const uint32_t nbytes = static_cast<uint32_t>(width) * static_cast<uint32_t>(height);
    if (plugin_) {
        const auto t_start = std::chrono::steady_clock::now();
        uint32_t rx_bytes = 0u, n_records = 0u, n_dropped = 0u;
        last_tile_cfg_ = tile_cfg;
        const int rc = plugin_->fn_extract(
            plugin_->handle, gray_u8, width, height, frame_id, timestamp_ns, thr, tile_cfg,
            plugin_->buf_a_scratch.data(),
            static_cast<uint32_t>(plugin_->buf_a_scratch.size()),
            &rx_bytes, &n_records, &n_dropped);
        if (rc != 0) {
            throw std::runtime_error("PL plugin vslam_pl_extract failed with rc=" + std::to_string(rc));
        }
        FramePacket pkt;
        std::string parse_err;
        if (!parseBufferA(plugin_->buf_a_scratch.data(), rx_bytes, pkt, &parse_err)) {
            throw std::runtime_error("extractFrame(plugin) parseBufferA failed: " + parse_err);
        }
        if (stats_out != nullptr) {
            stats_out->elapsed_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t_start).count();
            stats_out->rx_bytes     = rx_bytes;
            stats_out->n_records    = n_records;
            stats_out->n_dropped    = n_dropped;
            stats_out->n_pixels     = nbytes;
            stats_out->kp_ovf_mask  = 0u;
            stats_out->arb_ovf_mask = 0u;
            stats_out->tlast_err    = false;
        }
        return pkt;
    }

    if (nbytes > slice_pix_.size) {
        throw std::runtime_error("extractFrame: pixel slice too small");
    }

    const auto t_start = std::chrono::steady_clock::now();
    std::memcpy(slice_pix_.ptr, gray_u8, nbytes);

    pl_->write32(vslam_pl::EXT_REG_THR, thr);
    pl_->write32(vslam_pl::EXT_REG_FRAME_ID, frame_id);
    pl_->write32(vslam_pl::EXT_REG_TS_LO, static_cast<uint32_t>(timestamp_ns & 0xFFFFFFFFULL));
    pl_->write32(vslam_pl::EXT_REG_TS_HI, static_cast<uint32_t>((timestamp_ns >> 32) & 0xFFFFFFFFULL));
    if (tile_cfg != 0u || last_tile_cfg_ != 0u) {
        pl_->write32(vslam_pl::EXT_REG_TILE_CFG, tile_cfg);
        last_tile_cfg_ = tile_cfg;
    }

    // Arm S2MM BEFORE CTRL.start and MM2S to avoid AXI4-Stream back-pressure deadlock
    const uint32_t max_rx = static_cast<uint32_t>(std::min<size_t>(vslam_cfg::MAX_BUF_A_BYTES, slice_buf_a_.size));
    armS2mm(*dma0_, slice_buf_a_, max_rx, "axi_dma_0");
    pl_->write32(vslam_pl::EXT_REG_CTRL, vslam_pl::EXT_CTRL_START);
    startMm2s(*dma0_, slice_pix_, nbytes, "axi_dma_0");

    uint32_t rx_bytes = 0;
    try {
        waitMm2s(*dma0_, "axi_dma_0");
        rx_bytes = waitS2mm(*dma0_, "axi_dma_0");
        const auto t0 = std::chrono::steady_clock::now();
        while (true) {
            const uint32_t ctrl = pl_->read32(vslam_pl::EXT_REG_CTRL);
            if ((ctrl & vslam_pl::EXT_STAT_DONE) && !(ctrl & vslam_pl::EXT_STAT_BUSY)) {
                break;
            }
            const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - t0).count();
            if (ms > static_cast<long>(timeout_ms_)) {
                throw std::runtime_error("Extractor done timeout");
            }
        }
    } catch (...) {
        abortEngineAndResetDma(
            vslam_pl::EXT_REG_CTRL,
            vslam_pl::EXT_CTRL_ABORT,
            vslam_pl::EXT_STAT_BUSY,
            *dma0_,
            slice_buf_a_,
            "axi_dma_0",
            false);
        throw;
    }

    const uint32_t status   = pl_->read32(vslam_pl::EXT_REG_STATUS);
    const uint32_t n_pixels = pl_->read32(vslam_pl::EXT_REG_N_PIXELS);
    const uint32_t err_stat = pl_->read32(vslam_pl::EXT_REG_ERR_STAT);

    FramePacket pkt;
    std::string parse_err;
    if (!parseBufferA(slice_buf_a_.ptr, rx_bytes, pkt, &parse_err)) {
        throw std::runtime_error("extractFrame parseBufferA failed: " + parse_err);
    }

    if (stats_out != nullptr) {
        const double elapsed_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t_start).count();
        stats_out->elapsed_ms   = elapsed_ms;
        stats_out->rx_bytes     = rx_bytes;
        stats_out->n_records    = pkt.header.n_records;
        stats_out->n_dropped    = (status >> 16) & 0xFFFFu;
        stats_out->n_pixels     = n_pixels;
        stats_out->kp_ovf_mask  = static_cast<uint8_t>(err_stat & 0xFu);
        stats_out->arb_ovf_mask = static_cast<uint8_t>((err_stat >> 4) & 0xFu);
        stats_out->tlast_err    = ((err_stat >> 8) & 0x1u) != 0;
    }
    return pkt;
}

std::vector<MatchResult> FpgaVslamDriver::matchJob(
    const MatcherJob& job,
    bool unmap_train,
    MatchStats* stats_out)
{
    std::lock_guard<std::mutex> lk(dma1_mtx_);
    const auto t_start = std::chrono::steady_clock::now();

    if (job.n_query == 0) {
        if (stats_out) *stats_out = MatchStats{0.0, job.n_train, 0, 0, false};
        return {};
    }
    if (job.n_train == 0) {
        if (stats_out) *stats_out = MatchStats{0.0, 0, job.n_query, 0, false};
        return std::vector<MatchResult>(job.n_query, MatchResult{-1, static_cast<uint16_t>(vslam_cfg::MATCH_DIST_NONE)});
    }

    if (plugin_) {
        if (plugin_->match_out_scratch.size() < job.n_query) {
            plugin_->match_out_scratch.resize(job.n_query);
        }
        uint32_t n_matches = 0u;
        const int rc = plugin_->fn_match(
            plugin_->handle,
            job.stream_u64.data(),
            static_cast<uint32_t>(job.stream_u64.size()),
            job.n_train,
            job.n_query,
            job.th_dist,
            job.one_to_one ? 1 : 0,
            job.check_orient ? 1 : 0,
            plugin_->match_out_scratch.data(),
            &n_matches);
        if (rc != 0) {
            throw std::runtime_error("PL plugin vslam_pl_match failed with rc=" + std::to_string(rc));
        }
        std::vector<MatchResult> res(job.n_query);
        for (uint32_t i = 0; i < job.n_query; ++i) {
            const uint32_t w = plugin_->match_out_scratch[i];
            const uint16_t raw_idx = static_cast<uint16_t>(w & 0xFFFFu);
            const uint16_t dist    = static_cast<uint16_t>((w >> 16) & 0xFFFFu);
            int32_t tidx = (raw_idx == 0xFFFFu) ? -1 : static_cast<int32_t>(raw_idx);
            if (tidx >= 0 && unmap_train && static_cast<size_t>(tidx) < job.sorted_train_indices.size()) {
                tidx = job.sorted_train_indices[static_cast<size_t>(tidx)];
            }
            res[i] = MatchResult{tidx, dist};
        }
        if (stats_out != nullptr) {
            stats_out->elapsed_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t_start).count();
            stats_out->n_train   = job.n_train;
            stats_out->n_query   = job.n_query;
            stats_out->n_matches = n_matches;
            stats_out->cfg_clamp = (job.n_train > static_cast<uint32_t>(vslam_cfg::MATCH_MAX_TRAIN))
                                || (job.n_query > static_cast<uint32_t>(vslam_cfg::MATCH_MAX_QUERY))
                                || (job.th_dist > static_cast<uint32_t>(vslam_cfg::BRIEF_BITS));
        }
        return res;
    }

    const size_t stream_bytes = job.stream_u64.size() * sizeof(uint64_t);
    const uint32_t out_bytes = job.n_query * 4u;
    if (stream_bytes > slice_buf_b_.size || out_bytes > slice_match_.size) {
        throw std::runtime_error("matchJob: Buffer-B or match_out slice too small");
    }

    for (size_t i = 0; i < job.stream_u64.size(); ++i) {
        writeLe64(slice_buf_b_.ptr + 8 * i, job.stream_u64[i]);
    }

    const uint32_t flags = (job.one_to_one ? vslam_pl::MAT_FLAG_ONE2ONE : 0u)
                         | (job.check_orient ? vslam_pl::MAT_FLAG_ORIENT : 0u);
    pl_->write32(vslam_pl::MAT_REG_N_TRAIN, job.n_train);
    pl_->write32(vslam_pl::MAT_REG_N_QUERY, job.n_query);
    pl_->write32(vslam_pl::MAT_REG_TH_DIST, job.th_dist);
    pl_->write32(vslam_pl::MAT_REG_FLAGS, flags);

    // Arm S2MM BEFORE CTRL.start and MM2S
    armS2mm(*dma1_, slice_match_, out_bytes, "axi_dma_1");
    pl_->write32(vslam_pl::MAT_REG_CTRL, vslam_pl::MAT_CTRL_START);
    startMm2s(*dma1_, slice_buf_b_, static_cast<uint32_t>(stream_bytes), "axi_dma_1");

    uint32_t rx_bytes = 0;
    try {
        waitMm2s(*dma1_, "axi_dma_1");
        rx_bytes = waitS2mm(*dma1_, "axi_dma_1");
        const auto t0 = std::chrono::steady_clock::now();
        while (true) {
            const uint32_t ctrl = pl_->read32(vslam_pl::MAT_REG_CTRL);
            if ((ctrl & vslam_pl::MAT_STAT_DONE) && !(ctrl & vslam_pl::MAT_STAT_BUSY)) {
                break;
            }
            const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - t0).count();
            if (ms > static_cast<long>(timeout_ms_)) {
                throw std::runtime_error("Matcher done timeout");
            }
        }
    } catch (...) {
        abortEngineAndResetDma(
            vslam_pl::MAT_REG_CTRL,
            vslam_pl::MAT_CTRL_ABORT,
            vslam_pl::MAT_STAT_BUSY,
            *dma1_,
            slice_match_,
            "axi_dma_1",
            false);
        throw;
    }

    if (rx_bytes != out_bytes) {
        std::ostringstream oss;
        oss << "matchJob: S2MM rx_bytes=" << rx_bytes << " != expected " << out_bytes;
        throw std::runtime_error(oss.str());
    }

    const uint32_t n_matches = pl_->read32(vslam_pl::MAT_REG_N_MATCHES);
    const bool cfg_clamp = (pl_->read32(vslam_pl::MAT_REG_CTRL) & vslam_pl::MAT_STAT_CFG_CLAMP) != 0;

    std::vector<MatchResult> res(job.n_query);
    for (uint32_t i = 0; i < job.n_query; ++i) {
        const uint32_t w = readLe32(slice_match_.ptr + 4u * i);
        const uint16_t raw_idx = static_cast<uint16_t>(w & 0xFFFFu);
        const uint16_t dist    = static_cast<uint16_t>((w >> 16) & 0xFFFFu);
        int32_t tidx = (raw_idx == 0xFFFFu) ? -1 : static_cast<int32_t>(raw_idx);
        if (tidx >= 0 && unmap_train && static_cast<size_t>(tidx) < job.sorted_train_indices.size()) {
            tidx = job.sorted_train_indices[static_cast<size_t>(tidx)];
        }
        res[i] = MatchResult{tidx, dist};
    }

    if (stats_out != nullptr) {
        stats_out->elapsed_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t_start).count();
        stats_out->n_train   = job.n_train;
        stats_out->n_query   = job.n_query;
        stats_out->n_matches = n_matches;
        stats_out->cfg_clamp = cfg_clamp;
    }
    return res;
}

void FpgaVslamDriver::abortAll() {
    std::lock_guard<std::mutex> lk0(dma0_mtx_);
    std::lock_guard<std::mutex> lk1(dma1_mtx_);
    if (plugin_) {
        return;
    }
    const bool ext_ok = abortEngineAndResetDma(
        vslam_pl::EXT_REG_CTRL,
        vslam_pl::EXT_CTRL_ABORT,
        vslam_pl::EXT_STAT_BUSY,
        *dma0_,
        slice_buf_a_,
        "axi_dma_0",
        false);
    const bool mat_ok = abortEngineAndResetDma(
        vslam_pl::MAT_REG_CTRL,
        vslam_pl::MAT_CTRL_ABORT,
        vslam_pl::MAT_STAT_BUSY,
        *dma1_,
        slice_match_,
        "axi_dma_1",
        false);
    if (!ext_ok || !mat_ok) {
        std::ostringstream oss;
        oss << "abortAll: PL abort busy timeout ("
            << (!ext_ok ? "extractor" : "")
            << ((!ext_ok && !mat_ok) ? " & " : "")
            << (!mat_ok ? "matcher" : "") << ")";
        throw std::runtime_error(oss.str());
    }
}

}  // namespace vslam_ps
