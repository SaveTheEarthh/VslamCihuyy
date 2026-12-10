# `sw/orbslam3/` — KR260 C++17 Driver, ORB-SLAM3 Hooks & ROS 2 Node

Track-2 PS stack for the **Kria KR260** (`xck26-sfvc784-2LV-c`). Designed for **parallel PL/PS development**: nothing here edits `hw/`, `common/`, or `impl/`, and every shared hardware constant is auto-generated from `common/rtl/vslam_cfg_pkg.sv`.

## Files
| File | Role |
|---|---|
| `gen_cfg_header.py` -> `vslam_cfg_gen.hpp` | Auto-generates C++ `constexpr` parameters directly from `common/rtl/vslam_cfg_pkg.sv` (`--check` verifies sync). |
| `pl_interface_contract.hpp` | Register offsets, bitmasks, and runtime-overridable `/dev/uio*` + `udmabuf` config (`VSLAM_PL_UIO`, `VSLAM_DMA0_UIO`, `VSLAM_DMA1_UIO`, `VSLAM_UDMABUF`, `VSLAM_DMA_32BIT`). |
| `fpga_vslam_driver.{hpp,cpp}` | Thread-safe C++17 UIO + `u-dma-buf` driver, Buffer-A parser/serializer, OctTree culling, and Q11.8 Buffer-B packer (zero external deps). |
| `orbslam3_bridge.hpp` | `#ifdef HAVE_OPENCV` helpers (`fpgaExtractToOrbSlam3`, `fpgaMatchSearchForInit`) + exact `ORBextractor.cc` / `ORBmatcher.cc` hook guide. |
| `kr260_mono_orbslam3.yaml` | ORB-SLAM3 monocular config locked to PL `PYR_LEVELS=4` (`ORBextractor.nLevels: 4`, `scaleFactor: 1.2`). |
| `ros2_vslam_node/` | Optional ROS 2 Humble `ament_cmake` package wrapping `FpgaVslamDriver` (and optional full `ORB_SLAM3::System`). |
| `test_cpp_driver.cpp` + `Makefile` | Self-checking C++ verification suite (Tests 1–5) running on any Linux dev PC. |
| `dump_orbslam3.cc` + `build_dump.sh` | Existing ORB-SLAM3 EuRoC golden dumper (`hw/matcher/sim/data/`). |

## Parallel PL/PS Collaboration Workflow

| What your PL teammate changes | Impact on `sw/orbslam3/` | Action required on PS |
|---|---|---|
| Image size (`IMG_W`, `IMG_H`), `FAST_THR`, `REC_AW`, `MATCH_TH_DIST`, etc. | `IMG_W`/`IMG_H` are probed at runtime via `EXT_REG_IMG_DIM` (`0x01C`); static limits regenerate automatically. | Run `make -C sw/orbslam3 gen-cfg` after pulling PL updates. |
| UIO device indices, `udmabuf` node, or 40-bit DMA addressing in `vslam_bd.bd` | No recompile needed. | Set env vars (`VSLAM_PL_UIO`, `VSLAM_DMA_32BIT=0`, ...) or ROS 2 params. |
| AXI-Lite register map, Buffer-A/B bit layout, `PYR_LEVELS != 4`, or descriptor polarity | **Breaking ABI change.** | Coordinate first; update `pl_interface_contract.hpp` / codecs and re-run `make -C sw/orbslam3 test`. |

## Standalone Build & Test (No OpenCV / No ROS 2 / No FPGA Needed)
```bash
make -C sw/orbslam3 test
```
Expect `VSLAM_CPP_CFG_SYNC: PASS` and `CPP_DRIVER_TEST: PASS`.

## Building the Optional ROS 2 Humble Node (on KR260 Ubuntu)
```bash
# 1. Regenerate config header from latest PL vslam_cfg_pkg.sv
python3 sw/orbslam3/gen_cfg_header.py

# 2. Build ROS 2 package (extractor/feature publisher mode)
colcon build --paths sw/orbslam3/ros2_vslam_node

#    Or with full ORB-SLAM3 tracking/BA/loop-closing enabled:
colcon build --paths sw/orbslam3/ros2_vslam_node \
  --cmake-args -DENABLE_ORBSLAM3=ON -DORBSLAM3_DIR=$HOME/vslam_ws/ORB_SLAM3

# 3. Launch after loading bitstream (`sudo xmutil loadapp vslam_cihuyy`)
source install/setup.bash
ros2 launch ros2_vslam_node kr260_vslam.launch.py
```

## Critical Pre-Flight Check Before Enabling ORB-SLAM3 Loop Closing
Verify that PL rBRIEF descriptors from `fpgaExtractToOrbSlam3()` match `ORB_SLAM3::ORBextractor::computeOrbDescriptor` on identical image patches so DBoW2 `ORBvoc.txt` bag-of-words scoring works properly (confirming `orient_moments.sv` + `trig_decoder.sv` angle convention is not 180-deg inverted).
