# `sw/orbslam3/` — KR260 C++17 Driver, ORB-SLAM3 Hooks & ROS 2 Node

Track-2 PS stack for the **Kria KR260** (`xck26-sfvc784-2LV-c`). Designed for **parallel PL/PS development**: nothing here edits `hw/`, `common/`, or `impl/`, and every shared hardware constant is auto-generated from `common/rtl/vslam_cfg_pkg.sv`.

## Files
| File | Role |
|---|---|
| `gen_cfg_header.py` -> `vslam_cfg_gen.hpp` | Auto-generates C++ `constexpr` parameters directly from `common/rtl/vslam_cfg_pkg.sv` (`--check` verifies sync). |
| `pl_interface_contract.hpp` | Register offsets, bitmasks, and runtime-overridable `/dev/mem` / `/dev/uio*` + `XrtDmaBuf` / `udmabuf` config (`VSLAM_USE_DEVMEM`, `VSLAM_CMA_BACKEND`, `VSLAM_PL_PHYS`, `VSLAM_DMA_32BIT`, `VSLAM_PL_UIO`, `VSLAM_DMA0_UIO`, `VSLAM_DMA1_UIO`, `VSLAM_UDMABUF`). |
| `fpga_vslam_driver.{hpp,cpp}` | Thread-safe C++17 driver: `DevMemMmio`, `UioMmio`, `XrtDmaBuf` (`libxrt_core.so.2` + ARM64 `dsb sy`), `UdmaBuf`, Buffer-A parser/serializer, OctTree culling, and Q11.8 Buffer-B packer (zero external deps). |
| `fpga_orbslam3_runtime.hpp` | Runtime env-var switch (`VSLAM_USE_FPGA=0\|1`, `VSLAM_USE_FPGA_EXTRACT`, `VSLAM_USE_FPGA_MATCH`, `VSLAM_FPGA_STATS`), lazy driver singleton, and `[KR260_ORBSLAM3_STATS]` telemetry. |
| `orbslam3_bridge.hpp` | `#ifdef HAVE_OPENCV` helpers (`fpgaExtractToOrbSlam3`, `fpgaMatchSearchForInit`) connecting `FpgaVslamDriver` to `ORBextractor.cc` / `ORBmatcher.cc`. |
| `kr260_hw_smoke.cpp` | Standalone on-board hardware probe, DMA0/DMA1 latency benchmark, EuRoC bit-exact matcher check, and `abortAll()` test CLI. |
| `kr260_deploy/` | KR260 bring-up scripts: `build_orbslam3_kr260.sh`, `apply_fpga_hooks.py`, `load_bitstream_pynq.py`, `run_stage2_tum_bench.sh`, `run_stage2_dummy_bench.sh`, `mp4_to_tum.py`. |
| `kr260_{mono_orbslam3,tum_fr1,dummy}.yaml` | ORB-SLAM3 monocular configs locked to PL `PYR_LEVELS=4` (`ORBextractor.nLevels: 4`, `scaleFactor: 1.2`). |
| `check_opencv_polarity.py` | Checks PL rBRIEF descriptor polarity vs OpenCV / `ORBvoc.txt` (verified PASS: `23/256` median Hamming). |
| `ros2_vslam_node/` | Optional ROS 2 Humble `ament_cmake` package wrapping `FpgaVslamDriver` (and optional full `ORB_SLAM3::System`). |
| `test_cpp_driver.cpp` + `Makefile` | Self-checking C++ verification suite (Tests 1–7, `CPP_DRIVER_TEST: PASS`) running on any Linux dev PC. |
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

## Pre-Flight Check Status (Descriptor Polarity & Stage 2 Verification)
- **Descriptor polarity:** `check_opencv_polarity.py` is verified **PASS** (`23/256` median Hamming vs OpenCV / `ORBvoc.txt`), so DBoW2 bag-of-words scoring is compatible with the PL rBRIEF output (`orient_moments.sv` + `trig_decoder.sv` angle convention is not inverted).
- **Stage 2 end-to-end (TUM `freiburg1_xyz`, 798 frames, 2026-12-12):** `ORB_SLAM3` + FPGA (DMA0 Extractor + DMA1 Matcher) reached `14.10–14.45 FPS` (`2.20×` vs CPU), `1.02 cm` Sim(3) ATE RMSE (CPU: `0.82 cm`). See `progress12Dec.md` at the repo root.
