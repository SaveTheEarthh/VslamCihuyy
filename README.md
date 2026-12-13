# VslamCihuyy: FPGA-accelerated ORB front-end for VSLAM

ORB feature extraction (`DMA0`) and 8-lane guided descriptor matching (`DMA1`) in the PL of an AMD/Xilinx **Kria K26 SOM (KR260 / KV260, `xck26-sfvc784-2LV-c`)** @ `200 MHz`; tracking, local bundle adjustment, and loop closing stay on the ARM Cortex-A53 PS.
ORB-SLAM3's code is the golden model: every hardware stage is verified bit-exact against it.

## Two ARM PS Backends (Python vs. C++)

Both PS backends share the **exact same FPGA bitstream (`vslam.bit`)**, AXI-Lite register map (`0xA000_0000` DMA0, `0xA001_0000` DMA1, `0xA002_0000` PL), and Buffer-A/B binary protocols:

| Aspect | Stage 1: Python / PYNQ Backend (`sw/host/`) | Stage 2: Native C++17 + `ORB_SLAM3` (`sw/orbslam3/`) |
|---|---|---|
| **Best For** | Rapid bring-up, Jupyter browser demos, live USB webcam, `.ply`/`.mp4`/`.json` export | Real-time speed, full SLAM accuracy (Keyframes, Local BA, Loop Closure) |
| **PL Driver** | `sw/host/src/vslam_fpga_driver.py` (`PynqVslamDriver`, `UioDevmemVslamDriver`, `MockVslamDriver`) using PYNQ uncached CMA | `sw/orbslam3/fpga_vslam_driver.cpp` (`DevMemMmio`/`UioMmio` + `XrtDmaBuf` via `libxrt_core.so.2` + `dsb sy` barriers) |
| **Algorithm** | Frame-to-frame Visual Odometry (`orb_records.py` + `orb_backend.py`: OctTree, Brown-Conrady undistort, OpenCV Essential-matrix RANSAC + triangulation + `reseed_kf`) | Full **`ORB_SLAM3`** (`orbslam3_bridge.hpp` + reversible hooks in `ORBextractor.cc` & `ORBmatcher.cc`, toggled at runtime via `VSLAM_USE_FPGA=0\|1`) |
| **Measured on KR260 (`fr1/xyz`, 798 frames)** | `5.27 FPS` (`189.9 ms/f`), Sim(3) ATE RMSE **`15.12 cm`** (`0.1512 m`) | **`14.10–14.45 FPS`** (`69.2 ms` med, **`2.20×`** vs CPU `6.41 FPS`), **`2.73 ms`** FPGA extract, Sim(3) ATE RMSE **`1.02 cm`** (`0.0102 m`, vs CPU `0.82 cm`, `r=+0.998`) |

> See [`HumanExp.md`](HumanExp.md) for a plain-language walkthrough, [`tahapBelajar.md`](tahapBelajar.md) for a step-by-step study guide, [`progress12Dec.md`](progress12Dec.md) for the Dec 12 Stage 2 verification log, and [`changes.md`](changes.md) for Kria board packages/modifications & SD card backup notes.

## Layout

| Path | What |
|---|---|
| `hw/<stage>/` | One folder per pipeline stage, all with the same layout (below) |
| `hw/frontend_top/` | Integration: stages wired together, `vslam_pl_top`, Vivado BD wrapper, end-to-end testbench |
| `common/rtl/`, `common/model/` | Types, parameters (`vslam_cfg_pkg.sv`) and helpers shared by every stage |
| `docs/interfaces.md`, `docs/integration.md` | **Integration contract**, module/port map, and AXI-Lite / Buffer-A/B specs |
| `docs/figures/`, `docs/notes/`, `docs/results/` | Diagrams, theory notes, synthesis/silicon accuracy results |
| `sw/host/` | **Stage 1 Python/PYNQ PS backend**: drivers, VO pipeline, Jupyter demos, TUM evaluator (`compare_tum.py`) |
| `sw/orbslam3/` | **Stage 2 C++17 + `ORB_SLAM3` PS backend**: native `FpgaVslamDriver`, `orbslam3_bridge.hpp`, `kr260_deploy/` scripts, ROS 2 node |
| `impl/` | Vivado constraints (`.xdc`), Block Design, and implementation scripts |
| `data/frames/` | Small shared test frames (see `data/README.md`) |
| `tools/` | Dataset fetch, evaluation and other helper scripts |

Stages and owners:

| Stage | Owner |
|---|---|
| `hw/pyramid/` | Timothy |
| `hw/fast/` | Fadhly |
| `hw/gaussian/` | Fadhly |
| `hw/orientation/` | Raegrand |
| `hw/rbrief/` | Kenny |
| `hw/matcher/` | Zaki |
| `hw/frontend_top/` | TBD |

Inside every `hw/<stage>/`:

| Folder | Contents |
|---|---|
| `rtl/` | Synthesizable source only |
| `tb/` | Testbenches |
| `model/` | Golden model (Python or C) |
| `sim/` | `run.sh` (plus `.do`/`.ps1` if needed): generates vectors into `build/`, simulates, exits 0 only if the RTL is bit-exact with the model |

## Rules

1. **Never commit generated files.** Simulator libraries, waveforms, vector dumps and build
   output go in `build/` (ignored). Commit the script that makes them.
2. **Lowercase file and folder names.** `Verilog/` and `verilog/` are different folders on Linux
   and the same folder on Windows.
3. **Test on the shared frames in `data/frames/`** (EuRoC, 600×350, the monocular input size) so
   one stage's output can feed the next.
4. **Stay inside your own `hw/<stage>/`.** Changes to `common/` or `docs/interfaces.md` affect
   everyone, so agree on them first.
5. **One branch per feature, merged into `main` by pull request.**
6. **No datasets or PDFs in the repo.** Report post-route numbers, not `csynth` estimates.
