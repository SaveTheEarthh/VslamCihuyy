# Changes Made on the Kria Board (`changes.md`)

> **Date:** 2026-12-12  
> **Tested Board:** AMD/Xilinx **Kria KR260** (`xck26-sfvc784-2LV-c`, Ubuntu 22.04.4 LTS `aarch64`, kernel `5.15.0-1027-xilinx-zynqmp`, 3.8 GiB RAM, 16 GB microSD).  
> **KV260 Compatibility Note:** Kria **KV260** and **KR260** use the exact same **K26 SOM (`xck26-sfvc784-2LV-c`)**. Because our bitstream (`vslam.bit`) only uses PS8 + AXI-DMA + PL fabric (no carrier-card-specific PMOD/MIO pins), the userspace libraries, `ORB_SLAM3` build, and SD card image work across K26 boards — just verify the Vivado board preset (`kv260_som` vs `kr260_som`) if you ever regenerate `vslam.bit` with carrier peripherals enabled.

---

## 1. Ubuntu `apt` Packages Installed on the Kria Board

Installed via `sw/orbslam3/kr260_deploy/build_orbslam3_kr260.sh` (only missing packages were fetched):

| Category | Packages | Purpose |
|---|---|---|
| **Build toolchain** | `build-essential`, `cmake`, `git`, `pkg-config` | Compile Pangolin v0.6, ORB-SLAM3, and native C++17 PL driver |
| **VSLAM / Math / Vision** | `libopencv-dev`, `libeigen3-dev`, `libboost-serialization-dev`, `libssl-dev` | OpenCV4, Eigen3, Boost serialization, OpenSSL required by ORB-SLAM3 |
| **Viewer / OpenGL** | `libgl1-mesa-dev`, `libglew-dev`, `libepoxy-dev`, `xvfb` | Build Pangolin v0.6 and run `mono_tum` headlessly via `xvfb-run` |
| **Debugging (added Dec 12)** | `gdb` | Diagnosed `distributeOctTree()` `SIGSEGV` (~15 MB; safe to remove with `sudo apt remove gdb`) |

- **No out-of-tree kernel modules** were installed (`u-dma-buf.ko` is **not** needed because `FpgaVslamDriver` dynamically loads Kria's built-in `libxrt_core.so.2` for uncached `< 2 GB` CMA buffers).
- **No packages were added to `/usr/local`** (Pangolin was installed locally inside `~/vslam_ws/local`).

---

## 2. New Directories Created on the Kria SD Card (`/home/ubuntu/`)

Everything custom lives inside `/home/ubuntu/` so it can be backed up or deleted cleanly without polluting the base Ubuntu OS:

| Directory | Contents | Size / Notes |
|---|---|---|
| `~/vslam_ws/` | Self-contained Stage 2 C++ build workspace (removable via `rm -rf ~/vslam_ws`) | Contains Pangolin + ORB-SLAM3 |
| `~/vslam_ws/Pangolin/` | Shallow clone of `stevenlovegrove/Pangolin` (`v0.6`) + build dir | Installed into `~/vslam_ws/local` |
| `~/vslam_ws/local/` | Local install prefix for Pangolin headers, `lib/libpangolin.so`, and CMake config | Zero `/usr/local` pollution |
| `~/vslam_ws/ORB_SLAM3/` | Shallow clone of `UZ-SLAMLab/ORB_SLAM3` + extracted `Vocabulary/ORBvoc.txt` + built `Thirdparty/{DBoW2,g2o,Sophus}` | Final binaries: `lib/libORB_SLAM3.so` (`4.5 MB`), `Examples/Monocular/mono_tum` (`42 KB`) |
| `~/VslamCihuy/` | Project repository checkout (`sw/host/`, `sw/orbslam3/`, etc.) | Contains `local_assets/vslam.{bit,hwh}`, `local_assets/rgbd_dataset_freiburg1_xyz/`, and `sw/host/results/tum_fr1_xyz/` |
| `~/datasets/` | Local dataset staging folder | User dataset directory |

---

## 3. Existing System Directories Modified?

| Path | Modified? | Details |
|---|---|---|
| `/etc/`, `/boot/`, `/lib/firmware/xilinx/` | **No** | No `.dtbo` overlay installed, no `/etc/fstab` changes, no boot config edits. |
| `/usr/local/share/pynq-venv/` (Kria-PYNQ) | **No** | Untouched; used read-only via `load_bitstream_pynq.py` to program `vslam.bit` at runtime. |
| `/swapfile_build` (temporary 1 GB swap) | **Created then deleted** | Used temporarily during `Optimizer.cc` compilation; cleanly removed with `sudo swapoff /swapfile_build && sudo rm /swapfile_build`. |
| `/var/cache/apt/` & `/var/log/journal/` | **Cleaned** | Ran `sudo apt clean` and `sudo journalctl --vacuum-size=50M` to free ~900 MB (SD card now has `~2.0 GB` free). |

---

## 4. Code Patches Applied on the Kria (All Reversible & Synced to Repo)

### A. Reversible Patches Inside `~/vslam_ws/ORB_SLAM3/`
Original upstream files are preserved as `*.orig` and can be reverted anytime via `python3 ~/VslamCihuy/sw/orbslam3/kr260_deploy/apply_fpga_hooks.py --revert`:

1. **`CMakeLists.txt` (and `Thirdparty/*/CMakeLists.txt`):**
   - Replaced x86-oriented `-march=native` → `-O3` and `-std=c++11` → `-std=c++14` for ARM64 GCC 11.
   - Added `-DUSE_KR260_FPGA -DHAVE_OPENCV`, include path `~/VslamCihuy/sw/orbslam3`, source `fpga_vslam_driver.cpp`, and `-ldl`.
2. **`src/ORBextractor.cc`:**
   - Inserted `KR260_FPGA_HOOK` calling `vslam_ps::fpgaExtractToOrbSlam3()` when `VSLAM_USE_FPGA=1`.
   - **Dec 12 Fix:** Updated the guard from `vLappingArea[1] == 0` to `(vLappingArea[1] == 0 || vLappingArea[1] >= _image.size().width)` and return value to `(vLappingArea[1] >= img_mat.cols) ? 0 : n_kept` so monocular `Frame.cc:311` (`vLapping = {0, 1000}`) executes on FPGA DMA0 instead of silently falling back to CPU.
3. **`src/ORBmatcher.cc`:**
   - Inserted `KR260_FPGA_HOOK` in `SearchForInitialization()` calling `vslam_ps::fpgaMatchSearchForInit()` (DMA1) when `VSLAM_USE_FPGA=1`.
4. **`build/CMakeFiles/ORB_SLAM3.dir/src/Optimizer.cc.o`:**
   - Compiled with `-O2 --param ggc-min-expand=10 --param ggc-min-heapsize=32768` so GCC fits within the Kria's 3.8 GiB RAM without OOM/swap thrashing.

### B. Bug Fix Inside `~/VslamCihuy/sw/orbslam3/fpga_vslam_driver.cpp`
- **Dec 12 Fix:** Fixed a C++ use-after-move `SIGSEGV` in `vslam_ps::distributeOctTree()` where `nodes[i]` was `std::move`d into `next_nodes` before `if (!any_split) break;`, leaving `nodes` full of empty moved-from vectors (`n.idxs[0]` dereferenced `NULL`). Replaced with `if (new_nodes.empty()) break;` before moving, plus `if (n.idxs.empty()) continue;`. Synced to this ThinkPad repo as well.

---

## 5. Runtime Gotchas & Portable SD Card Image Backup

### Runtime Notes on the Kria Board
- **Ethernet IP after reboot:** `eth0` boots to fallback `192.168.2.1/20` if DHCP isn't ready; run `sudo dhclient eth0` over USB-UART (`/dev/ttyUSB1`, `115200` baud) to acquire `10.42.0.251` on ThinkPad Ethernet sharing.
- **Loading `vslam.bit` under `sudo`:** Always use full `/home/ubuntu/...` paths (never `~` inside `sudo bash -c`, which expands to `/root`). Verify `[OK] Loaded bitstream` **before** running `VSLAM_USE_DEVMEM=1`, or accessing `0xA0000000` on an unprogrammed PL will lock the ZynqMP AXI bus.
- **Runtime toggle (no rebuild needed):**
  - `VSLAM_USE_FPGA=0` → pure CPU ORB-SLAM3
  - `VSLAM_USE_FPGA=1` → KR260 FPGA DMA0 Extractor + DMA1 Matcher

### Portable 16 GB SD Card Backup (Saved on ThinkPad)
- **File:** `/home/timothy/kria_vslam_kr260.img.zst` (**`5.3 GB`** compressed, **`13.4 GiB`** raw MBR image).
- **Verified:** Partition 2 (`writable`) shrunk to `12600 MiB` ext4 (`12650 MiB` partition, `~950 MiB` free inside), passed all 5 passes of `e2fsck -fn` with zero errors. Guaranteed smaller than every 16 GB SD card brand.
- **Flash onto any new 16 GB+ SD card (on ThinkPad, replace `/dev/mmcblk0` if different):**
  ```bash
  sudo umount /dev/mmcblk0* 2>/dev/null || true
  zstdcat ~/kria_vslam_kr260.img.zst | sudo dd of=/dev/mmcblk0 bs=4M status=progress conv=fsync
  sync
  ```
- **Expand partition on first boot of the new SD card (on Kria):**
  ```bash
  sudo growpart /dev/mmcblk1 2 && sudo resize2fs /dev/mmcblk1p2
  ```
