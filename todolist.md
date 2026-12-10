# VslamCihuyy — Daftar To-Do Proyek (`todolist.md`)

> **Tanggal:** 2026-12-10  
> **Target Board:** AMD/Xilinx Kria KR260 (`xck26-sfvc784-2LV-c`, K26 SOM) — bitstream aktif `vslam.bit` (`640×480` @ `200 MHz`)  
> **Fase Aktif:** **Stage 1 (PYNQ / Python di `sw/host/`) Selesai & Terverifikasi di Silicon** -> Siap Masuk **Stage 2 (C++ / Full `ORB_SLAM3` di `sw/orbslam3/`)**  
> **Referensi Terkait:** [`Plan.md`](Plan.md) · [`Context.md`](Context.md) · [`HumanExp.md`](HumanExp.md) · [`tahapBelajar.md`](tahapBelajar.md)

---

## 0. Prioritas Sekarang — Rapikan Git & Sync Fix `reseed_kf` ke KR260

- [x] **0.1 Cek `git status` di ThinkPad (branch `timothy-snapshot`):**
  - 136 file yang sempat ter-drop (`common/`, `hw/`, `docs/interfaces.md`, `docs/figures/`, `README.md`, `data/`) sudah di-restore verbatim dari `origin/Raegrand` dan diverifikasi ulang (`VSLAM_CFG_SYNC: PASS`, `BACKEND_TEST: PASS`, `PS_DRIVER_TEST: PASS`, `CPP_DRIVER_TEST: PASS`).
  - File besar/hasil mentah (`compareHasil/hasil1.ply`, `*.mp4`, `*.ply`, `tum_fr1_xyz_run.json`, `groundtruth.txt`) dipastikan tidak ikut ter-commit.
- [x] **0.2 Commit lokal di branch `timothy-snapshot` sebagai checkpoint Stage 1 (tanpa `git push`).**
- [x] **0.3 Sync `sw/host/src/run_kr260_vslam.py` (`reseed_kf` + TUM timestamp), `eval_tum_ate.py`, dan `tum_fr1_calib.json` ke KR260.**

---

## 1. Stage 1 — Menuntaskan Full VSLAM di PYNQ (`sw/host/`)

### Sudah Selesai
- [x] Verifikasi silicon `vslam.bit` (`640×480`, `200 MHz`) di KR260: `DMA0` Extract `1.875 ms` (`533.4 FPS`), `DMA1` Matcher bit-exact `69/69` (`1.910 ms`) & `265/265` (`2.845 ms`), `0` overflow / `tlast_err=False`.
- [x] Optimasi Python PYNQ (`include_desc_hex=False`, `--pose-mode cv2`, `@lru_cache`, vectorized Buffer-B) -> `test_ps_driver.py --backend pynq` PASS (`5/5`, `~195 ms/frame`).
- [x] Demo interaktif Jupyter Notebook di `:9090` (`sw/host/notebooks/kr260_vslam_demo.ipynb`, `sw/host/notebooks/kr260_live_camera.ipynb`), ekspor `.ply`, `.txt` (TUM), dan overlay `.mp4`.
- [x] Uji live USB webcam (`/dev/video0`) langsung di KR260.
- [x] **1.1 Fix `reseed_kf` & re-run `dummy.mp4` (`stride=2`, `246` frame) di KR260:** `227/245` poses (`92.7%`), `reseed=4`, `map_pts=26,467`, `10.19 FPS` (`98.13 ms/f`). Perbandingan 1:1 vs Python konvensional [`compareHasil/hasilNew.xlsx`](compareHasil/hasilNew.xlsx) lewat [`compareHasil/compare_xlsx_vs_kr260.py`](compareHasil/compare_xlsx_vs_kr260.py): **`152.0×` lebih cepat** pada 50 frame yang sama (`6.10 s` vs `927.13 s`) dengan kecocokan fitur mentah `99.93%` (`1119.9` vs `1120.7`) dan selisih rotasi median `0.401°`.
- [x] **1.4 Uji akurasi resmi pada dataset native `640×480` TUM RGB-D (`rgbd_dataset_freiburg1_xyz`, `798` frame):** memakai [`sw/host/data/tum_fr1_calib.json`](sw/host/data/tum_fr1_calib.json), [`sw/host/src/eval_tum_ate.py`](sw/host/src/eval_tum_ate.py), dan [`sw/host/src/compare_tum.py`](sw/host/src/compare_tum.py) -> `794/797` `accepted` + `3` `low_disp` (**`100%` tracked, `0` lost / `0` reseed**), `796` matched GT poses, **Sim(3) ATE RMSE = `0.1512 m`** (`1.89%` dari path `8.011 m`), **RPE RMSE = `9.79 mm` / `0.721°`** (`0.499°` median), **`5.27 FPS`** (`189.91 ms/f`; PL Extract+parse `30.88 ms`, PS Prep `114.98 ms`, PL Match `2.71 ms`, PS Pose `17.73 ms`).
- [x] **Akselerator C++17 `ctypes` untuk PYNQ (`sw/host/c_accel/`):** [`vslam_ps_fast.cpp`](sw/host/c_accel/vslam_ps_fast.cpp) + fallback otomatis di `sw/host/src/` terverifikasi bit-exact di ThinkPad (`PS_FAST_ACCEL_TEST: PASS`, `10.4×–16.1×` lebih cepat; siap build di KR260 lewat `make -C sw/host/c_accel all test`).

### Opsional Sisa Stage 1
- [ ] **1.2 *(Opsional)* Re-run `dummy.mp4` dengan `stride=10 --fx 544 --fy 544`:** jika ingin benchmark 1:1 ketat melawan [`compareHasil/hasil2.xlsx`](compareHasil/hasil2.xlsx) (`50` frame).
- [ ] **1.3 *(Opsional)* Kalibrasi kamera USB (`sw/host/src/calibrate_camera.py`):** ambil 15–25 foto papan catur `9×6` di KR260 -> `local_assets/usb_cam_640x480.json`, lalu jalankan live webcam dengan `--calib`.

---

## 2. Stage 2 (Setelah Stage 1 Tuntas) — Migrasi ke C++ & Full `ORB_SLAM3` (`sw/orbslam3/`)

### Sudah Selesai
- [x] Driver C++17 (`FpgaVslamDriver` + `XrtDmaBuf`) PASS di silicon KR260 (`kr260_hw_smoke --devmem`): Extract `4.270 ms` (`234.2 FPS`), Match EuRoC `3.823 ms` (`261.6 FPS`, `310/310` bit-exact), `abortAll()` PASS.
- [x] Uji polaritas deskriptor OpenCV / DBoW2 (`OPENCV_POLARITY_CHECK: PASS`, median jarak Hamming `23/256`).
- [x] Paket APT prasyarat Pangolin / `ORB_SLAM3` sudah terpasang di KR260.
- [x] Skrip & konfigurasi Stage 2 siap offline ([`sw/orbslam3/kr260_tum_fr1.yaml`](sw/orbslam3/kr260_tum_fr1.yaml), [`fpga_orbslam3_runtime.hpp`](sw/orbslam3/fpga_orbslam3_runtime.hpp), [`apply_fpga_hooks.py`](sw/orbslam3/kr260_deploy/apply_fpga_hooks.py), [`run_stage2_tum_bench.sh`](sw/orbslam3/kr260_deploy/run_stage2_tum_bench.sh); `test_cpp_driver` **`7/7` PASS**).

### Belum Dikerjakan
- [ ] **2.1 Selesaikan build Pangolin v0.6 + `ORB_SLAM3` di KR260:**
  - Jalankan `JOBS=1 bash sw/orbslam3/kr260_deploy/build_orbslam3_kr260.sh` (wajib `JOBS=1` karena RAM KR260 `3.8 GiB` dan swap `0B`).
- [ ] **2.2 Ambil baseline CPU-only `ORB_SLAM3`:**
  - Jalankan `mono_tum` dengan `sw/orbslam3/kr260_mono_orbslam3.yaml` (`nLevels: 4`) di dataset TUM `freiburg1_xyz` (`640×480`).
  - Catat FPS, waktu extract/match CPU ARM, dan ATE RMSE sebagai pembanding.
- [ ] **2.3 Integrasikan hook FPGA C++ ke dalam `ORB_SLAM3`:**
  - Sambungkan `fpgaExtractToOrbSlam3()` ke `ORB_SLAM3/src/ORBextractor.cc` (DMA0) dan `fpgaMatchSearchForInit()` ke `ORB_SLAM3/src/ORBmatcher.cc` (DMA1).
  - Jalankan pada TUM `freiburg1_xyz` serta USB webcam terkalibrasi, lalu verifikasi tracking, local BA, relocalization, dan loop closure.
- [ ] **2.4 *(Opsional)* Build & jalankan ROS 2 Humble node (`sw/orbslam3/ros2_vslam_node/`):**
  - Gunakan untuk visualisasi di RViz2 (`/vslam/pose`, `/vslam/path`, `/vslam/debug_image`).

---

## 3. Koordinasi Tim PL & Finalisasi Dokumentasi (Stage 3)

- [ ] **3.1 Kumpulkan laporan post-route Vivado dari teman tim PL:**
  - Tetap patuhi aturan isolasi: jangan edit `hw/`, `common/`, atau `impl/` dari sisi PS.
  - Minta dan simpan laporan `util_post_route.rpt`, `timing_post_route.rpt`, dan `power_post_route.rpt` ke `docs/results/`, serta `impl/scripts/recreate_bd.tcl` (dan opsional `.xsa` / `.dtbo`).
- [ ] **3.2 Susun tabel benchmark final di `docs/results/`:**
  - Bandingkan **Python Konvensional** vs **PYNQ+FPGA KR260** vs **ARM CPU ORB-SLAM3** vs **C++ FPGA ORB-SLAM3** (FPS, latensi per tahap, ATE RMSE, LUT/FF/BRAM/URAM/DSP, routed WNS, daya).
- [ ] **3.3 Update akhir dokumen proyek:**
  - Perbarui [`Context.md`](Context.md), [`docs/integration.md`](docs/integration.md), [`Plan.md`](Plan.md), dan [`HumanExp.md`](HumanExp.md) sesuai angka pengukuran final.

---

## 4. Belajar Pemahaman Sistem & Persiapan Presentasi / Sidang

- [ ] **4.1 Pelajari seluruh sistem dari nol mengikuti [`tahapBelajar.md`](tahapBelajar.md):**
  - Tahap 1 (`HumanExp.md` & output visual) -> Tahap 2 (`common/rtl/vslam_cfg_pkg.sv`) -> Tahap 3 (alur PS Python & C++) -> Tahap 4 (golden model & RTL PL) -> Tahap 5 (latihan 10 pertanyaan sidang).
- [ ] **4.2 Siapkan aset demo untuk presentasi:**
  - Video `dummy_overlay.mp4` terbaru (yang sudah memakai fix `reseed_kf`), visual 3D point cloud `.ply`, grafik latensi Jupyter, dan tabel perbandingan kecepatan (`~80×` lebih cepat vs Python konvensional + angka C++ nantinya).
