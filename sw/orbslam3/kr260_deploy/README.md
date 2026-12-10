# Kria KR260 Deployment & Bring-Up Kit (`sw/orbslam3/kr260_deploy/`)

Copy-paste workflow to go from **no bitstream yet** → **CPU ORB-SLAM3 baseline** → **live KR260 FPGA VSLAM**.

---

## 1. Right Now (No Bitstream Needed): CPU-Only ORB-SLAM3 Baseline on KR260

```bash
# On Kria KR260 Ubuntu:
cd ~/VslamCihuy
bash sw/orbslam3/kr260_deploy/build_orbslam3_kr260.sh
```
Use [../kr260_mono_orbslam3.yaml](../kr260_mono_orbslam3.yaml) (`ORBextractor.nLevels: 4`, `scaleFactor: 1.2`) so the CPU baseline matches the PL's 4-level pyramid, or [../kr260_tum_fr1.yaml](../kr260_tum_fr1.yaml) for TUM RGB-D `freiburg1_xyz`.

### Optional Fast Stage-1 PYNQ C++ Accelerator (`sw/host/c_accel/`)
Before or alongside Stage 2, build the zero-dependency `ctypes` accelerator so `run_kr260_vslam.py` / Jupyter runs Buffer-A parsing, OctTree culling, undistortion, and Buffer-B packing in native C++:
```bash
make -C sw/host/c_accel all test
```

### One-Command Stage 2 FPGA Hook Patch & CPU vs FPGA `ORB_SLAM3` Benchmark
Once `build_orbslam3_kr260.sh` finishes on the KR260:
```bash
# Check / apply reversible hooks into ~/vslam_ws/ORB_SLAM3 (revert anytime with --revert)
python3 sw/orbslam3/kr260_deploy/apply_fpga_hooks.py --check

# Build ORB_SLAM3 + run VSLAM_USE_FPGA=0 (CPU) vs VSLAM_USE_FPGA=1 (FPGA) on TUM freiburg1_xyz
JOBS=1 bash sw/orbslam3/kr260_deploy/run_stage2_tum_bench.sh
```

---

## 2. When Your Friend Delivers `.bit` / `.hwh` / `.xsa`

### Option A — Quick Python Bring-Up with Kria-PYNQ (`.bit` + `.hwh`)
```bash
cd ~/VslamCihuy
sudo /usr/local/share/pynq-venv/bin/python3 sw/host/test/test_ps_driver.py \
    --backend pynq --bit path/to/vslam_bd_wrapper.bit
```

### Option B — Real-Time C++ on Stock Kria Ubuntu 22.04 (`load_bitstream_pynq.py` + `/dev/mem` + XRT CMA)
No `.dtbo` overlay or out-of-tree `u-dma-buf.ko` required — `FpgaVslamDriver` automatically uses `libxrt_core.so.2` (`zocl`) uncached `< 2 GB` CMA buffers when `/sys/class/u-dma-buf/` is absent:
```bash
cd ~/VslamCihuy
make -C sw/orbslam3 all test

sudo bash -c '
  source /opt/xilinx/xrt/setup.sh 2>/dev/null || true
  source /etc/profile.d/pynq_venv.sh 2>/dev/null || true
  export XILINX_XRT="${XILINX_XRT:-/usr}"
  /usr/local/share/pynq-venv/bin/python3 sw/orbslam3/kr260_deploy/load_bitstream_pynq.py local_assets/vslam.bit
'

sudo ./build/kr260_hw_smoke --devmem --probe --extract-bench --iters 20 \
    --match-euroc hw/matcher/sim/data/mh01_300_1.bin --abort-test
```

### Option C — Real-Time C++ via `xmutil` + `.dtbo` UIO + `/dev/udmabuf0` (Optional Non-Root UIO)
1. Package `.bit` + `.dtbo` into `/lib/firmware/xilinx/vslam_cihuyy/` and load it:
   ```bash
   cd ~/VslamCihuy
   sudo bash sw/orbslam3/kr260_deploy/package_kria_firmware.sh \
       path/to/vslam_bd_wrapper.bit path/to/vslam_cihuyy.dtbo
   sudo xmutil unloadapp
   sudo xmutil loadapp vslam_cihuyy
   ```
2. Load/check contiguous uncached DMA buffer (`4 MB`, `< 2 GB` DDR_LOW check):
   ```bash
   bash sw/orbslam3/kr260_deploy/setup_udmabuf.sh udmabuf0 4194304
   ```
3. Build & run the C++ hardware smoke CLI (`make -C sw/orbslam3 smoke`):
   ```bash
   make -C sw/orbslam3 gen-cfg smoke
   ./build/kr260_hw_smoke --probe --extract-bench --iters 50 \
       --match-euroc hw/matcher/sim/data/mh01_300_1.bin --abort-test
   ```
   *(Override UIO paths if your kernel assigns different indices: `--pl-uio /dev/uioX --dma0-uio /dev/uioY --dma1-uio /dev/uioZ`.)*
