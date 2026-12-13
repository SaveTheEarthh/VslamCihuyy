# VslamCihuyy — Panduan Belajar Terstruktur dari 0 (`tahapBelajar.md`)

> **Tujuan:** Memahami cara kerja **seluruh sistem FPGA + ARM VSLAM (`VslamCihuyy`)** dari nol secara efisien (±3–4 jam total, bisa dicicil per tahap) tanpa tersesat membaca 31 file Verilog secara acak.
> **Prinsip Utama (*Top-Down*):** Pahami **gambaran besar** -> **aturan sambungan & parameter pusat** -> **alur software ARM (PS)** -> **algoritma golden Python/C sebelum RTL FPGA (PL)** -> **bank pertanyaan uji pemahaman**.

```mermaid
flowchart TD
    T1["Tahap 1: Gambaran Besar & Bukti Visual\n(25-30 menit, Tanpa Kode)"] --> T2["Tahap 2: Peta Sambungan & Konstanta Pusat\n(30-40 menit)"]
    T2 --> T3["Tahap 3: Bedah Sisi PS - Python Dulu, Baru C++\n(45-60 menit)"]
    T3 --> T4["Tahap 4: Bedah Sisi PL - Golden Model Dulu, Baru RTL\n(60-90 menit)"]
    T4 --> T5["Tahap 5: Uji Pemahaman & Simulasi Pertanyaan Sidang\n(30 menit)"]
```

---

## Tahap 1 — Pahami Gambaran Besar & Bukti Visual (25–30 Menit, Tanpa Kode)

**Target:** Mengerti *mengapa* sistem ini dibuat, pembagian tugas antara **ARM (PS)** dan **FPGA (PL)**, serta arti setiap angka dan grafik yang muncul di layar demo.

- [ ] **1.1 Baca [`HumanExp.md`](HumanExp.md) dari atas sampai bawah:**
  - Fokus pada analogi VSLAM (memetakan ruangan sambil melacak posisi), beda PS vs PL, perjalanan 2-trip lewat DMA0 & DMA1, serta Bagian 4 & 5 tentang 4 lapisan PS dan bedanya versi **Python (Tahap 1)** vs **C++ `ORB-SLAM3` (Tahap 2)**.
- [ ] **1.2 Buka 5 diagram visual di [`BlockDiagram.md`](BlockDiagram.md):**
  - Ikuti dengan jari dari kiri ke kanan tanpa membaca kode dulu:
    1. **Diagram 1 (PL):** Alur streaming piksel di FPGA (`DMA0` Ekstraktor 4-level & `DMA1` Matcher 8-jalur).
    2. **Diagram 2A vs 2B (PS Python vs PS C++):** Lihat mengapa versi Python macet di `PS Prep` (`~86–115 ms`) & hanya VO, sedangkan versi C++ langsung menyambung ke `ORB-SLAM3` (`2,73 ms` ekstrak, `14,1–14,5 FPS`, ATE `1,02 cm`).
    3. **Diagram 3A & 3B (PS ↔ PL + Sequence Handshake):** Lihat bagaimana keduanya berbagi RAM DDR4 `< 2 GB` dan urutan wajib `armS2mm -> CTRL.start -> dsb sy -> startMm2s`.
- [ ] **1.3 Amati langsung keluaran visual sistem:**
  - **Tahap 1 (PYNQ):** Buka video overlay (`*_overlay.mp4`) atau notebook ([`kr260_vslam_demo.ipynb`](sw/host/notebooks/kr260_vslam_demo.ipynb)) dan tunjuk sendiri titik hijau (`DMA0`), garis cyan (`DMA1`), kurva posisi `X-Z` (RANSAC), serta grafik latensi.
  - **Tahap 2 (`ORB-SLAM3` + FPGA):** Buka [`sw/host/results/tum_fr1_xyz/stage2_compare/tum_compare_axes.png`](sw/host/results/tum_fr1_xyz/stage2_compare/tum_compare_axes.png) & [`tum_compare_3d.html`](sw/host/results/tum_fr1_xyz/stage2_compare/tum_compare_3d.html), lalu lihat sendiri lonjakan akurasi dari `15,12 cm` (Tahap 1) menjadi **`1,02 cm`** (Tahap 2 FPGA vs `0,82 cm` CPU) + ringkasan harian di [`progress12Dec.md`](progress12Dec.md).
- [ ] **1.4 Cek Mandiri Tahap 1 (tutup catatan, jelaskan dengan bahasa sendiri dalam 1 menit):**
  - Apa bedanya **PS** vs **PL**, dan apa bedanya backend **Python (Tahap 1)** vs **C++ `ORB-SLAM3` (Tahap 2)**?
  - Apa isi perjalanan **DMA0** (`Buffer A`) vs **DMA1** (`Buffer B`)?

---

## Tahap 2 — Pahami "Kontrak Sambungan" & Pengaturan Pusat (30–40 Menit)

**Target:** Mengetahui angka-angka penting yang menyatukan seluruh tim (Timothy, Fadhly, Raegrand, Kenny, Zaki) agar hardware dan software selalu cocok bit demi bit.

- [ ] **2.1 Baca file konfigurasi tunggal [`common/rtl/vslam_cfg_pkg.sv`](common/rtl/vslam_cfg_pkg.sv):**
  - Jangan hafal semua baris; cukup catat 4 kelompok konstanta kuncinya:
    - **Gambar & Piramida:** `IMG_W=640`, `IMG_H=480`, `PYR_LEVELS=4` (`L0..L3`), `PYR_SCALE_FACTOR=1.2`, `FAST_THR=20`.
    - **Orientasi & rBRIEF:** `N_SECT=64` sektor sudut, jendela `37×37` (`PATCH_HALF=18`), `BRIEF_BITS=256`, pola OpenCV `bit_pattern_31_`.
    - **Protokol `Buffer A` (`64 B` header + `N × 40 B`):** Magic `"ORBK"` (`32'h4B42_524F`), `MAX_RECORDS = 8192` (`REC_AW=13`, muat di 10 URAM).
    - **Protokol `Buffer B` & Matcher:** Grid `64×48`, koordinat bertanda **`Q11.8`** (11 bit bulat, 8 bit pecahan), `MATCH_TH_DIST=50`, `MATCH_WIN_R=100`, `MATCH_INIT_RATIO=0.9`, `MATCH_LANES=8`.
- [ ] **2.2 Jalankan cek sinkronisasi otomatis di terminal:**
  ```bash
  python3 common/model/vslam_cfg.py --check   # Wajib keluar: VSLAM_CFG_SYNC: PASS
  ```
- [ ] **2.3 Baca ringkasan arsitektur [`docs/notes/architecture_summary.md`](docs/notes/architecture_summary.md)** untuk melihat bagaimana blok-blok terhubung secara konseptual.
- [ ] **2.4 Buka [`docs/integration.md`](docs/integration.md) (pilih 2 bagian saja, jangan hafalkan semua port):**
  - Bagian **Peta Alamat Memori AXI4-Lite** (`0xA000_0000` `axi_dma_0`, `0xA001_0000` `axi_dma_1`, `0xA002_0000` `vslam_pl_top_bd_0` dengan `+0x000` Ekstraktor & `+0x100` Matcher).
  - Diagram jalur data dari piksel masuk sampai keluar ke matcher.

---

## Tahap 3 — Bedah Sisi PS: Python Dulu, Baru C++ (45–60 Menit)

**Target:** Mengikuti perjalanan **1 frame video** dari file/webcam sampai menjadi posisi kamera 3D di RAM ARM, lalu memahami cara PS berkomunikasi aman dengan PL tanpa hang atau data korup.

### A. Baca Berurutan 4 File Inti Python (`sw/host/src/`)
1. [ ] **[`sw/host/src/run_kr260_vslam.py`](sw/host/src/run_kr260_vslam.py)** *(mulai dari `_resize_frame`, `_iter_frames`, dan `run_vslam_session`)*:
   - Lihat alur lengkap per frame dalam 5 baris pemanggilan:
     `extract_frame()` -> `_prep_keypoints()` -> `pack_matcher_job_stream()` -> `match_job()` -> `estimate_pose_and_triangulate_cv2()`.
   - Perhatikan juga bagaimana skala antar-frame dijaga (`step_scale`) serta kapan file `.json`, `.txt`, `.ply`, dan `.mp4` ditulis.
2. [ ] **[`sw/host/src/vslam_fpga_driver.py`](sw/host/src/vslam_fpga_driver.py)** *(fokus di `_RegisterVslamDriverBase.extract_frame`, `match_job`, dan `abort_all`)*:
   - Pahami **3 aturan hardware wajib**:
     1. Alokasi memori DMA **uncached CMA** di bawah batas **2 GB (`< 0x8000_0000`)** karena DMA dikonfigurasi 32-bit dan non-coherent (`HP0`/`HP1`).
     2. Urutan wajib anti-deadlock: **`arm_s2mm()` dulu -> `CTRL.start` di PL -> `start_mm2s()`**.
     3. Mekanisme `abort_all()` (`CTRL[1]`) agar PL mengirim `TLAST` penutup legal saat timeout.
3. [ ] **[`sw/host/src/orb_records.py`](sw/host/src/orb_records.py)** *(fokus di `parse_frame_bytes` dan `pack_matcher_job_stream`)*:
   - Lihat bagaimana `64-byte` header `"ORBK"` + `40-byte` record dibongkar memakai `numpy`, dan bagaimana `Buffer B` disusun menjadi `[257 ratio_lim] + [5*n_train] + [6*n_query]` kata `64-bit`.
4. [ ] **[`sw/host/src/orb_backend.py`](sw/host/src/orb_backend.py)** *(fokus di `distribute_oct_tree`, `undistort_points`, dan `estimate_pose_and_triangulate_cv2`)*:
   - Bandingkan sekilas `estimate_pose_and_triangulate()` (SciPy lambat) vs `estimate_pose_and_triangulate_cv2()` (`findEssentialMat` + `decomposeEssentialMat` + `triangulatePoints` tanpa batas sembarang `Z < 50`).

### B. Bandingkan dengan Backend C++ (`sw/orbslam3/` + `ORB-SLAM3`)
Sekarang Anda sudah paham alur Python (`sw/host/`), versi C++ akan terasa sangat mudah karena **protokol hardware-nya 100% identik** — bedanya hanya pemindahan loop lambat Python ke C++ dan menukar VO sederhana dengan `ORB-SLAM3` penuh:

| Komponen | Versi Python (`sw/host/`) | Versi C++ (`sw/orbslam3/` + `ORB_SLAM3`) |
|---|---|---|
| **Driver Register & DMA** | `vslam_fpga_driver.py` (memakai PYNQ `allocate(..., cacheable=False)`) | `fpga_vslam_driver.cpp` (`DevMemMmio` + `XrtDmaBuf` via `libxrt_core.so.2` + barrier `dsb sy`) |
| **Parsing Buffer A + OctTree** | `orb_records.py` + `orb_backend.py` (`~115 ms/frame` di Python) | `parseBufferA()` + `distributeOctTree()` di `fpga_vslam_driver.cpp` (`2,73 ms/frame` total incl. DMA0!) |
| **Integrasi ke SLAM** | Pipa VO mandiri (`run_kr260_vslam.py` → `cv2.findEssentialMat`) | `orbslam3_bridge.hpp` + `apply_fpga_hooks.py` menyambung langsung ke `ORBextractor.cc` (DMA0) & `ORBmatcher.cc::SearchForInitialization()` (DMA1), dikontrol saat runtime lewat `VSLAM_USE_FPGA=0\|1` |
| **Otak Belakang (Backend)** | Visual Odometry antar-frame (tanpa Local BA / Loop Closure) | `ORB_SLAM3` penuh (Keyframes, g2o Local/Global BA, DBoW2 Loop Closure) |
| **Hasil TUM `fr1/xyz`** | `5,27 FPS`, ATE **`15,12 cm`** | **`14,10–14,45 FPS`** (`2,20×` vs CPU), ATE **`1,02 cm`** (`r = +0,998`) |

- [ ] Buka [`sw/orbslam3/pl_interface_contract.hpp`](sw/orbslam3/pl_interface_contract.hpp) dan [`sw/orbslam3/fpga_vslam_driver.cpp`](sw/orbslam3/fpga_vslam_driver.cpp) (lihat kelas `XrtDmaBuf`, `dmaMemoryBarrier()` `dsb sy`, `distributeOctTree()`, serta `extractFrame`/`matchJob`).
- [ ] Buka [`sw/orbslam3/orbslam3_bridge.hpp`](sw/orbslam3/orbslam3_bridge.hpp) dan [`sw/orbslam3/kr260_deploy/apply_fpga_hooks.py`](sw/orbslam3/kr260_deploy/apply_fpga_hooks.py) untuk melihat bagaimana `fpgaExtractToOrbSlam3` & `fpgaMatchSearchForInit` masuk ke `ORB_SLAM3` (termasuk pelajaran penting bug `vLappingArea = {0, 1000}` untuk kamera monokular dan cara memverifikasi eksekusi FPGA lewat register `EXT_FRAME_ID` di `0xA0020008` — lihat [`progress12Dec.md`](progress12Dec.md)).

### C. Praktik Jalan di Laptop (Tanpa Butuh Board KR260)
- [ ] Jalankan tiga suite verifikasi PS (Python + C++) di laptop Anda:
  ```bash
  python3 sw/host/test/test_backend.py     # Ekspektasi: BACKEND_TEST: PASS (Tests A-F)
  python3 sw/host/test/test_ps_driver.py   # Ekspektasi: PS_DRIVER_TEST: PASS (Tests 1-5)
  make -C sw/orbslam3 test                 # Ekspektasi: CPP_DRIVER_TEST: PASS (Tests 1-7)
  ```
- [ ] Baca [`changes.md`](changes.md) (5 menit) supaya tahu persis library apa saja yang dipasang di papan Kria dan bagaimana cara mem-flash ulang image SD card portabel (`~/kria_vslam_kr260.img.zst`).

---

## Tahap 4 — Bedah Sisi PL / FPGA: Golden Model Dulu, Baru RTL (60–90 Menit)

**Aturan Emas Belajar Hardware:** Jangan mulai dari file `.sv`. Selalu baca **`README.md` + model golden (Python/C)** lebih dulu untuk paham *apa yang dihitung*, baru buka **`.sv`** untuk melihat *bagaimana dihitung tiap clock cycle secara streaming*.

Ikuti urutan perjalanan piksel dari input ke output:

1. [ ] **Sub-sistem 1 — Input FIFO & Piramida 4 Skala (`hw/pyramid/`, Timothy):**
   - Baca [`hw/pyramid/README.md`](hw/pyramid/README.md) -> [`hw/pyramid/model/orb_pyramid_golden.py`](hw/pyramid/model/orb_pyramid_golden.py) -> intip [`hw/pyramid/rtl/orb_pyr_scaler.sv`](hw/pyramid/rtl/orb_pyr_scaler.sv).
   - *Poin yang dicari:* Bagaimana rasio `5/6` (`1/1,2`) menghasilkan 4 skala paralel memakai interpolasi bilinear dan *line buffer* tanpa menyimpan gambar penuh di DDR.
2. [ ] **Sub-sistem 2 — Jendela 7×7, FAST-16, NMS & Gaussian Blur (`hw/fast/` & `hw/gaussian/`, Fadhly):**
   - Baca [`hw/fast/README.md`](hw/fast/README.md) dan [`hw/gaussian/README.md`](hw/gaussian/README.md).
   - *Poin yang dicari:* Mengapa jalur blur Gaussian `7×7` berjalan paralel dengan detektor sudut FAST `3×3` NMS, dan bagaimana `>> 12` + penjumlahan menggantikan pengali DSP (`0 DSP`).
3. [ ] **Sub-sistem 3 — Orientasi `IC_Angle` (`hw/orientation/`, Raegrand):**
   - Baca [`hw/orientation/README.md`](hw/orientation/README.md) -> sekilas [`hw/orientation/model/orientation_only.py`](hw/orientation/model/orientation_only.py).
   - *Poin yang dicari:* Trik *sliding column sums* pada jendela `37×37` untuk menghitung momen `m10, m01` dan konversi ke 64 sektor sudut lewat tabel tangen (`TAN_TABLE`, `Q5.8`) tanpa `atan2` atau pembagi mahal.
4. [ ] **Sub-sistem 4 — Sidik Jari 256-bit `rbrief_fast` (`hw/rbrief/`, Kenny & Raegrand):**
   - Baca [`hw/rbrief/README.md`](hw/rbrief/README.md) -> bandingkan ide `rbrief.sv` (257 clock/titik) vs [`hw/rbrief/rtl/rbrief_fast.sv`](hw/rbrief/rtl/rbrief_fast.sv).
   - *Poin yang dicari:* Bagaimana *pre-rotated LUT* 64 arah membuat throughput naik jadi **1 keypoint per clock (`II=1`)** sehingga 1 modul cukup melayani keempat level piramida (memangkas pemakaian LUT chip dari ~87% menjadi `52,94%` pada sintesis OOC `200 MHz`).
5. [ ] **Sub-sistem 5 — Penyatuan Ekstraktor & Top-Level (`hw/frontend_top/`):**
   - Baca [`hw/frontend_top/README.md`](hw/frontend_top/README.md) -> buka [`hw/frontend_top/rtl/vslam_pl_top.sv`](hw/frontend_top/rtl/vslam_pl_top.sv).
   - *Poin yang dicari:* Arbiter round-robin 4 level, pengemas UltraRAM [`orb_record_writer.sv`](hw/frontend_top/rtl/orb_record_writer.sv) (`8.192` record `"ORBK"`), dan splitter AXI4-Lite 1-ke-2 pada `addr[8]`.
6. [ ] **Sub-sistem 6 — Pencocok 8-Jalur Paralel (`hw/matcher/`, Zaki):**
   - Baca [`hw/matcher/README.md`](hw/matcher/README.md), [`hw/matcher/rtl/README.md`](hw/matcher/rtl/README.md), dan [`docs/notes/W8_Feature_Matching_FPGA.md`](docs/notes/W8_Feature_Matching_FPGA.md).
   - *Poin yang dicari:* Mengapa 8 jalur paralel (`orb_lane.sv`) dengan `40` URAM mampu menguji `2.048 bit/clock`, menerapkan filter grid `lo..hi`, `0.9` ratio LUT, *1-to-1 steal*, dan histogram orientasi 30-bin sama persis dengan C reference (`orb_match_ref.c`).
7. [ ] **Opsional Pendalaman & Simulasi RTL Lokal:**
   - Untuk detail matematika & gelombang timing: [`docs/notes/explanation_indepth.md`](docs/notes/explanation_indepth.md) serta paper referensi `local_assets/2207.08405v1.pdf` (*VSLAM2022*, cukup bagian Abstract, Figure 1–3, dan Section III).
   - Untuk melihat simulasi RTL berjalan nyata di PC: jalankan `bash scripts/run_all.sh` (atau `make -C sw/orbslam3 all test` untuk driver C++).

---

## Tahap 5 — Uji Pemahaman & Contekan Pertanyaan Sidang/Demo (30 Menit)

Jika Anda sudah bisa menjawab 10 pertanyaan berikut dengan kata-kata sendiri tanpa membaca catatan, berarti Anda sudah benar-benar menguasai seluruh sistem:

1. **Mengapa hanya Ekstraktor + Matcher yang dipindah ke FPGA, sedangkan OctTree, RANSAC, dan BA tetap di ARM?**  
   *Kunci:* Ekstraktor & matcher adalah komputasi berulang terstruktur pada jutaan piksel/bit yang cocok diparalelkan di sirkuit (*pipeline streaming*). OctTree, RANSAC, dan BA bersifat bercabang, acak/iteratif, dan lebih efisien dijalankan di CPU umum (PS).
2. **Bagaimana mencegah data korup atau deadlock antara ARM dan FPGA?**  
   *Kunci:* Pakai memori kontigu bebas cache `< 2 GB` (PYNQ uncached CMA atau `XrtDmaBuf` + `dsb sy` di C++), dan selalu ikuti urutan **`arm_s2mm` -> `CTRL.start` -> `start_mm2s`** plus tombol darurat `CTRL[1]` (`abort_all`).
3. **Mengapa kecepatan raw DMA0 FPGA mencapai `533 FPS` (`1,875 ms`), tetapi di Jupyter PYNQ tercatat `~8,5 FPS`?**  
   *Kunci:* Waktu kerja FPGA-nya sendiri hanya ~9 ms (`~6 ms` extract + `~3 ms` match), namun `PS Prep` (loop OctTree & penyusunan Buffer B di Python) masih memakai `~86 ms` per frame. Driver C++ yang sudah diuji di KR260 memangkas ekstraksi+parse menjadi `4,27 ms` (`234 FPS`) dan matching `3,82 ms` (`261 FPS`).
4. **Apa bedanya `Buffer A` dan `Buffer B`?**  
   *Kunci:* `Buffer A` (`"ORBK"`, `64 B` header + `40 B`/fitur) adalah **keluaran FPGA Ekstraktor (`DMA0` S2MM)**; `Buffer B` (`257 ratio_lim` + `5×N_tr` + `6×N_q` kata 64-bit terurut kisi `64×48` format `Q11.8`) adalah **masukan terstruktur untuk FPGA Matcher (`DMA1` MM2S)**.
5. **Mengapa `rbrief_fast.sv` penting untuk chip Kria K26?**  
   *Kunci:* Mengganti 4 engine `rbrief` sekuensial (257 clock/titik) menjadi 1 engine *pipelined* (`II=1`, `0 DSP`) yang di-share 4 level, menurunkan estimasi LUT dari ~87% menjadi `52,94%` (sintesis OOC `200 MHz`).
6. **Mengapa kita men-center-crop video HP `720×1280` ke `640×480` (`4:3`), bukan sekadar resize paksa?**  
   *Kunci:* Hardware `IMG_DIM` tersintesis tetap di `640×480`; *stretch* langsung akan merusak rasio aspek sehingga asumsi piksel persegi (`fx ≈ fy`) dan sudut fitur/pose 3D melenceng.
7. **Bagaimana kalian membuktikan implementasi FPGA benar secara matematis?**  
   *Kunci:* Verifikasi *bit-exact* terhadap model golden software pada chip KR260 asli: `DMA0` **`7.952 / 7.952`** fitur & deskriptor identik pada `640×480`, `DMA1` **`310 / 310`** cocok identik pada EuRoC `mh01_300_1` (serta `69/69` & `265/265`), dan kecocokan polaritas OpenCV/`ORBvoc.txt` median Hamming **`23 / 256` bit**.
8. **Mengapa `cv2.recoverPose` sempat menghasilkan `0` inlier saat uji shift kecil `640×480`, lalu bagaimana diperbaiki?**  
   *Kunci:* `cv2.recoverPose` punya batas keras internal `Z < 50`, padahal pergeseran kecil `5 px` pada `fx=576` menghasilkan kedalaman `Z ≈ 115`. Diperbaiki dengan `cv2.decomposeEssentialMat` + `cv2.triangulatePoints` tanpa pemotongan `Z < 50` (naik ke `120/120` inlier dan `78/60` inlier pada uji tertutup KR260).
9. **Apa perbedaan Visual Odometry (Tahap 1 PYNQ) dibanding `ORB-SLAM3` penuh (Tahap 2 C++) — dan berapa bedanya di KR260?**  
   *Kunci:* VO di PYNQ melacak antar-frame tanpa Local BA atau Loop Closure (`5,27 FPS`, ATE `15,12 cm` pada TUM `fr1/xyz`), sedangkan Tahap 2 C++ `ORB-SLAM3 + FPGA` menambahkan Keyframe, g2o Local/Global BA, dan relokalisasi `DBoW2` sehingga melompat ke **`14,10–14,45 FPS`** (`2,20×` lebih cepat dari CPU `ORB-SLAM3` `6,41 FPS`) dengan ATE turun 14,8× menjadi **`1,02 cm`** (`r = +0,998`, hanya `+2 mm` dari CPU `0,82 cm`).
10. **Bagaimana cara membuktikan secara objektif bahwa `ORB-SLAM3` benar-benar memakai FPGA (bukan diam-diam fallback ke CPU)?**  
    *Kunci:* Baca langsung register hardware PL via `/dev/mem` di `0xA0020000` setelah run (`EXT_FRAME_ID = 797`, `EXT_N_PIXELS = 307200`, `EXT_ERR = 0x0`, `MAT_N_MATCHES = 847`) serta telemetry `[KR260_ORBSLAM3_STATS] extract_calls=798 avg_ext_ms=2.73ms`. Cara ini jugalah yang menangkap bug `vLappingArea = {0, 1000}` pada kamera monokular!

### Contekan 1 Menit (Angka Kunci yang Sudah Terukur di KR260 @ `200 MHz`)
| Komponen | Hasil Terukur |
|---|---|
| Resolusi PL (`IMG_DIM`) | `640 × 480`, 4 level piramida (`×1,2`), 64 sektor orientasi, 256-bit rBRIEF |
| Alamat AXI-Lite | `0xA000_0000` (DMA0), `0xA001_0000` (DMA1), `0xA002_0000` (PL: `+0x000` Ext, `+0x100` Mat) |
| Kecepatan DMA0 Ekstraktor | `1,875 ms` raw (`533,4 FPS`) · `2,73 ms` di C++ `ORB-SLAM3` (`366 FPS`) · `7.952/7.952` bit-exact |
| Kecepatan DMA1 Matcher | `1,91–2,85 ms` (PYNQ) · `2,99 ms` init `ORB-SLAM3` (`5000×5000→847`) · `310/310` bit-exact EuRoC |
| Tahap 1 PYNQ (`sw/host/`) | `dummy.mp4`: `10,19 FPS` (`152×` vs Python konv.) · TUM `fr1/xyz`: `5,27 FPS`, ATE **`15,12 cm`** |
| **Tahap 2 C++ `ORB-SLAM3` (`sw/orbslam3/`)** | TUM `fr1/xyz` (`798` frame): **`14,10–14,45 FPS`** (**`2,20×`** vs CPU `6,41 FPS`), ATE **`1,02 cm`** (CPU `0,82 cm`, Max `2,43 cm` < CPU `2,79 cm`, `r = +0,998`) |

> **Tips belajar aktif:** Kalau ada satu bagian di atas yang masih terasa mengganjal, tanya langsung bagian spesifiknya di chat (misal *"jelasin line buffer piramida pakai analogi"*), atau ketik **`/grill-me`** untuk sesi simulasi tanya-jawab interaktif satu per satu!
