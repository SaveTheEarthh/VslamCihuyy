# VslamCihuyy — Penjelasan Lengkap Sistem (Bahasa Manusiawi)

> **Untuk siapa dokumen ini?** Untuk siapa saja yang ingin memahami **cara kerja lengkap VslamCihuyy dari awal sampai akhir** — bahkan jika belum akrab dengan istilah FPGA, desain rangkaian digital, atau algoritma Visual SLAM.

**Ringkasan 30 Detik:**  
**VslamCihuyy** adalah sistem pemetaan dan pelacakan posisi 3D berbasis kamera (tanpa GPS) yang dipercepat menggunakan chip FPGA **AMD/Xilinx Kria KR260** (K26 SOM, sama dengan KV260). Bagian yang berulang dan berat (mencari titik ciri gambar lewat `DMA0` dan mencocokkan sidik jarinya lewat `DMA1`) dipindahkan ke **rangkaian hardware khusus di FPGA**, sementara bagian logika geometri 3D dijalankan di **prosesor ARM Linux** di papan yang sama. Hasilnya sudah berjalan nyata di papan Kria KR260 — baik pada **Tahap 1 (Python/PYNQ)** maupun **Tahap 2 (C++ `ORB-SLAM3` penuh)** dengan kecepatan ekstraksi mentah **`~533 FPS` (`1,88 ms`)**, **`2,73 ms`** di dalam `ORB-SLAM3` C++, **`2,20×` lebih cepat** dari CPU `ORB-SLAM3` (`14,1–14,5 FPS` vs `6,4 FPS`), dan akurasi **ATE RMSE `1,02 cm`** pada dataset TUM `freiburg1_xyz`!

---

## 1. Mengenal 3 Konsep Dasar (Tanpa Istilah Rumit)

### Apa itu VSLAM? (*Visual Simultaneous Localization and Mapping*)
Bayangkan Anda berjalan masuk ke sebuah ruangan yang belum pernah Anda lihat sambil membawa kamera:
1. **Mapping (Memetakan):** Anda mengingat benda/sudut yang mencolok di ruangan (ujung meja, bingkai foto, sudut ubin) beserta perkiraan jaraknya.
2. **Localization (Melacak Posisi):** Saat Anda melangkah ke depan atau menoleh, Anda melihat posisi benda-benda tadi bergeser di layar kamera, lalu menghitung ke mana dan seberapa jauh Anda berpindah.

Gabungan keduanya — **mengetahui posisi diri sekaligus menggambar peta 3D lingkungan secara bersamaan hanya dari video kamera** — disebut **Visual SLAM (VSLAM)**. Ini adalah teknologi "mata dan kompas" bagi robot otonom, drone dalam ruangan, AGV gudang, dan headset AR/VR.

### Mengapa Tidak Pakai CPU Biasa Saja?
Algoritma standar dunia untuk VSLAM adalah **ORB-SLAM3**. Namun di prosesor kecil (*embedded ARM CPU* seperti pada robot), ~60–70% waktu kerja CPU habis hanya untuk memindai ratusan ribu piksel per frame untuk mencari ratusan titik sudut dan membandingkan sidik jarinya satu per satu. Akibatnya, sistem menjadi lambat dan tidak *real-time*.

### Apa itu FPGA, PL, PS, dan DMA?
Di papan **Kria KR260** (`xck26-sfvc784-2LV-c`), terdapat dua "otak" berbeda di dalam satu chip (**SoC / System-on-Chip**) yang berbagi RAM DDR4 (4 GB):

- **PS (*Processing System* — Prosesor ARM Cortex-A53 + Ubuntu Linux):**  
  Bayangkan PS seperti **koki pintar** yang fleksibel: sangat bagus menjalankan sistem operasi (Linux), membaca kamera USB/video, membuat keputusan cerdas, dan menghitung matematika geometri 3D. Namun ia lambat jika harus mengerjakan hal yang sama berulang-ulang pada ratusan ribu piksel.
- **PL (*Programmable Logic* — Kain Sirkuit FPGA, ditulis dalam SystemVerilog):**  
  Bayangkan PL seperti **jalur ban berjalan pabrik kustom** yang kita rancang sendiri sirkuit digitalnya. Begitu piksel masuk dari satu ujung, setiap stasiun memproses ratusan data **secara paralel dalam hitungan nanodetik** setiap detak jam (*clock cycle* `200 MHz`, alias 200 juta langkah per detik).
- **DMA (*Direct Memory Access*):**  
  Kurir super cepat yang memindahkan data gambar dan hasil ciri antara **RAM DDR4** dan **FPGA (PL)** secara langsung tanpa membebani CPU ARM.
- **Bitstream (`vslam.bit`):**  
  File "cetak biru" hasil kompilasi Vivado yang diunggah ke PL untuk mengubah FPGA kosong menjadi akselerator VSLAM khusus milik kita.

---

## 2. Alur Lengkap Sistem (Dari 1 Frame Video ke Peta 3D)

Sistem ini bekerja seperti **dua kali perjalanan ban berjalan** antara RAM DDR4, FPGA (PL), dan prosesor ARM (PS):

```mermaid
flowchart TD
    CAM["1. Sumber Gambar\n(Kamera USB / Video / Dataset -> RAM DDR4)"] -->|"Perjalanan 1: DMA0 kirim piksel"| PYR["2. Piramida 4 Skala (PL)\nGambar 640x480 diperkecil bertahap"]
    PYR -->|"4 jalur paralel"| FAST["3. Deteksi Sudut FAST + Blur (PL)\nCari pojok tajam & haluskan noise"]
    FAST --> ORI["4. Arah Hadap IC_Angle (PL)\nUkur sudut kemiringan tiap titik"]
    ORI --> BRIEF["5. Sidik Jari rBRIEF 256-bit (PL)\nBuat kode biner unik tiap titik"]
    BRIEF --> BUFA["6. Pengemas Buffer A (PL)\nSimpan hingga 8.192 titik -> DMA0 kembali ke RAM"]
    BUFA --> PS1["7. Penataan di ARM (PS)\nSaring titik merata (OctTree), perbaiki distorsi lensa,\n& susun kisi pencarian 64x48 (Buffer B)"]
    PS1 -->|"Perjalanan 2: DMA1 kirim Buffer B"| MAT["8. Pencocok 8-Jalur Paralel (PL)\nBandingkan sidik jari frame lalu vs sekarang"]
    MAT -->|"DMA1 kembalikan daftar pasangan"| PS2["9. Estimasi Gerak & Peta 3D (PS)\nHitung rotasi, posisi 3D, & tampilkan visual"]
```

---

## 3. Bedah 8 Tahap Cara Kerja (Langkah demi Langkah)

### Perjalanan 1: FPGA Mengekstrak Titik Ciri ("Ekstraktor")
Begitu frame hitam-putih berukuran **`640×480`** dikirim ke FPGA via **`axi_dma_0`**, piksel mengalir *streaming* (tidak menunggu satu gambar penuh tersimpan di chip):

1. **Piramida Gambar 4 Skala (`hw/pyramid/` — Timothy):**  
   Objek terlihat besar saat dekat dan kecil saat jauh. Modul ini mengalirkan 4 ukuran gambar secara bersamaan (`L0` asli `640×480` lalu mengecil bertahap `1/1,2` hingga `L3`), hanya memakai memori baris tipis (*line buffer*), tanpa menyimpan frame utuh.
2. **Detektor Sudut FAST-16 + Blur Gaussian (`hw/fast/`, `hw/gaussian/` — Fadhly):**  
   Di setiap skala, sebuah jendela `7×7` piksel memindai gambar sambil bercabang menjadi dua jalur paralel:
   - **FAST-16 + NMS:** Menandai titik sudut tajam (pojok benda) lalu membuang titik berdempetan agar hanya titik paling kuat yang tersisa.
   - **Gaussian Blur `7×7`:** Menghaluskan bintik *noise* gambar **tanpa pengali DSP sama sekali** (hanya memakai pergeseran bit dan penjumlahan).
3. **Pengukur Arah Hadap `IC_Angle` (`hw/orientation/` — Raegrand):**  
   Agar titik tetap dikenali walaupun kamera dimiringkan, tiap titik diukur arah hadapnya (dibagi menjadi **64 sektor sudut**) memakai jendela `37×37` dan tabel tangen, tanpa pembagian trigonometri yang lambat.
4. **Pembuat Sidik Jari 256-bit `rbrief_fast` (`hw/rbrief/` — Kenny & Raegrand):**  
   Setiap titik ciri diubah menjadi kode biner **256-bit** (deretan 256 angka `0`/`1`) dengan membandingkan kecerahan pasangan piksel di sekitarnya sesuai pola resmi OpenCV.  
   *Keunggulan desain:* Versi awal membutuhkan 257 detak jam per titik sehingga butuh 4 mesin terpisah. Versi **`rbrief_fast.sv`** menggunakan tabel pola pra-rotasi untuk 64 arah sehingga mampu menghasilkan **1 sidik jari setiap 1 detak jam** (`0` DSP) dan cukup **1 mesin** dipakai bergantian oleh keempat level piramida.
5. **Pengemas Paket `Buffer A` (`orb_record_writer.sv`):**  
   Mengumpulkan maksimal **`8.192` titik ciri per frame** ke memori UltraRAM berkecepatan tinggi lalu mengirimkannya kembali ke RAM DDR4 lewat DMA0 dalam format **Buffer A**: kepala paket `"ORBK"` (`64 byte`) + `40 byte` per titik (koordinat `x, y`, skala, skor, sudut, dan sidik jari 256-bit).

### Perjalanan 2: ARM Merapikan & FPGA Mencocokkan Titik ("Matcher")
6. **Penyaringan & Persiapan di ARM (`sw/host/` & `sw/orbslam3/`):**  
   ARM menerima ribuan titik mentah dari Buffer A, lalu melakukan 4 tugas cerdas:
   - **OctTree Culling:** Memilih ~200–450 titik terbaik yang tersebar merata di seluruh layar (agar titik tidak menumpuk di satu tempat).
   - **Skala & Kalibrasi Lensa:** Mengembalikan koordinat level `L1..L3` ke ukuran asli `L0` (`×1,2^level`) dan meluruskan lengkungan lensa kamera jika sudah dikalibrasi.
   - **Pengurutan Kisi `64×48` (`Buffer B`):** Mengelompokkan titik frame baru ke dalam kisi kotak `64×48` dengan format bilangan tetap `Q11.8` agar FPGA tidak perlu membandingkan semua titik ke semua titik.
7. **Pencocok 8-Jalur Paralel (`hw/matcher/` — Zaki):**  
   ARM mengirim **Buffer B** (fitur frame sebelumnya vs frame sekarang) ke FPGA lewat **`axi_dma_1`**. Di dalam FPGA, **8 jalur pembanding paralel** (didukung 40 blok UltraRAM) mengecek 8 pasang sidik jari sekaligus tiap detak jam (**`2.048 bit/clock`**) lengkap dengan:
   - **Jarak Hamming:** Menghitung berapa banyak dari 256 bit yang berbeda (semakin kecil semakin mirip).
   - **Lowe Ratio Test & 1-to-1 Steal:** Memastikan kecocokan benar-benar unik (jauh lebih baik daripada kandidat terbaik kedua) dan tidak ada dua titik berebut satu pasangan yang sama.
   - **Histogram Rotasi 30-bin:** Membuang pasangan liar yang arah perputarannya tidak konsisten dengan mayoritas titik lain.
8. **Estimasi Gerak 3D & Output Visual (ARM PS):**  
   Dari daftar pasangan cocok yang dikembalikan DMA1, ARM menghitung pergerakan kamera (rotasi `R` dan arah gerak `t`) sambil membuang sisa outlier menggunakan **RANSAC**, melakukan **triangulasi** untuk memperoleh kedalaman 3D benda-benda di depan kamera, lalu menghasilkan tampilan langsung, video overlay `.mp4`, lintasan kamera `.txt`, dan model titik 3D `.ply`.

### Satu File Pengatur Pusat (*Single Source of Truth*)
Semua konstanta penting (resolusi `640×480`, jumlah level piramida, ambang sudut FAST, format fixed-point, ukuran batas DMA) disimpan di **satu file pusat**: [`common/rtl/vslam_cfg_pkg.sv`](common/rtl/vslam_cfg_pkg.sv). Script otomatis memastikan setting Verilog, Python, dan C++ selalu sinkron 100%.

---

## 4. Bedah Mendalam Sisi PS (Otak ARM Linux: Dari Kamera sampai Peta 3D)

Jika FPGA (PL) adalah **mesin pabrik super cepat** yang hanya menelan angka piksel lalu memuntahkan daftar titik ciri dan pasangan cocok, maka **PS (*Processing System* — prosesor ARM Cortex-A53 yang menjalankan Ubuntu Linux)** adalah **dirigen orkestra**. PS mengatur dari mana gambar datang, memerintahkan FPGA kapan mulai bekerja, menyaring hasil mentah secara cerdas, menghitung posisi 3D kamera, lalu menampilkannya ke manusia.

Secara arsitektur, software PS dibagi menjadi **4 lapisan berurutan** (terdapat di `sw/host/` untuk Python/PYNQ dan `sw/orbslam3/` untuk C++):

```mermaid
flowchart TD
    L1["Lapisan 1: Input & Pra-pemrosesan\n(Webcam USB /dev/video0, video .mp4, atau folder gambar)\nCenter-crop 4:3 -> 640x480 Hitam-Putih"] --> L2["Lapisan 2: Driver PS ke PL\n(vslam_fpga_driver.py / fpga_vslam_driver.cpp)\nKirim perintah AXI-Lite & transfer RAM tanpa cache (CMA)"]
    L2 -->|"Tukar Buffer A & Buffer B lewat DMA"| L3["Lapisan 3: Otak Geometri 3D\n(orb_records.py + orb_backend.py / C++ ORB-SLAM3)\nOctTree, Undistort, Grid 64x48, RANSAC Pose & Triangulasi"]
    L3 --> L4["Lapisan 4: Visualisasi & Penyimpanan\nLive Jupyter (<ip-kria>:9090), Video .mp4, Peta 3D .ply,\nLintasan .txt, JSON Telemetry (atau ROS 2 / RViz2)"]
```

### Lapisan 1: Pengambil Gambar & Pra-pemrosesan (`_iter_frames`)
- **Sumber Fleksibel:** Bisa membaca **webcam USB langsung** (`--camera 0` dari `/dev/video0`), **file rekaman** (`--video dummy.mp4`), atau **kumpulan foto berurutan** (`--frames ...` untuk dataset ilmiah).
- **Menjaga Bentuk Gambar (`--resize-mode crop`):** FPGA selalu dirancang menerima ukuran tepat **`640×480`** (rasio `4:3`). Jika Anda merekam video vertikal dari HP (`720×1280`), PS otomatis memotong bagian atas/bawah di tengah (*center-crop*) ke `4:3` terlebih dahulu sebelum mengecilkannya ke `640×480`. Tujuannya: benda tidak menjadi gepeng/melar sehingga hitungan sudut dan jarak 3D tetap akurat.
- **Anti-Delay Webcam Live:** Untuk kamera USB, PS mengatur `CAP_PROP_BUFFERSIZE = 1` agar OpenCV tidak menumpuk frame lama di antrean — gambar yang masuk ke FPGA selalu frame terbaru (*real-time*).

### Lapisan 2: Jembatan Komunikasi PS ↔ PL (`vslam_fpga_driver.py` & `fpga_vslam_driver.cpp`)
Bagaimana program Python/C++ di Linux bisa menyuruh sirkuit FPGA bekerja tanpa bentrok memori? Ada 3 aturan penting di lapisan ini:

1. **Panel Tombol (AXI-Lite MMIO):**  
   FPGA muncul di peta memori ARM seperti alamat tombol kendali:
   - `0xA0020000` (**Ekstraktor & Matcher PL**): Untuk mengatur ambang sudut (`THR`), nomor frame (`FRAME_ID`), menekan tombol `START`, membaca status `DONE`, serta mengecek alarm kesalahan (`ERR_STAT`).
   - `0xA0000000` (**DMA0**) & `0xA0010000` (**DMA1**): Untuk memberi tahu kurir DMA di alamat RAM mana ia harus mengambil gambar/Buffer B dan menaruh hasil Buffer A/pencocokan.
   - **Tombol Darurat (`CTRL[1] = ABORT`):** Jika suatu transfer macet/timeout, driver menekan tombol `abort_all()` agar FPGA mengirim penutup paket legal (`TLAST`) lalu mereset DMA secara aman sehingga sistem pulih bersih tanpa perlu *reboot* board.
2. **Memori Khusus Tanpa Cache (Uncached CMA `< 2 GB`):**  
   Di Linux biasa, memori program (*heap*) terpecah-pecah dan sering tertahan sementara di *cache* CPU. Jika kurir DMA membaca/menulis langsung ke RAM, FPGA bisa membaca data basi. Karena itu PS mengalokasikan satu blok memori fisik yang **berurutan (kontigu)**, **bebas *cache*** (`cacheable=False` di PYNQ atau `XrtDmaBuf` via `libxrt_core.so.2` + instruksi penghalang `dsb sy` di C++), dan dijamin berada **di bawah batas `2 GB`** (`< 0x8000_0000`) karena kedua DMA bekerja dalam mode alamat 32-bit.
3. **Aturan Emas Urutan Handshake (Anti-Macet):**  
   Driver selalu wajib menjalankan urutan yang sama persis:
   1. **Siapkan ember penerima (`arm_s2mm`) terlebih dahulu** agar saat hasil keluar dari FPGA, tujuannya sudah siap.
   2. **Tekan tombol `START`** di register kontrol PL (`0x000` / `0x100`).
   3. **Baru luncurkan kurir pengirim (`start_mm2s`)** untuk mengalirkan piksel/Buffer B ke FPGA.  
   *(Jika kebalik — mengirim dulu sebelum penerima siap — aliran data bisa tersumbat balik dan menggantung.)*
4. **Satu Antarmuka untuk Laptop & KR260 (`Mock` / `PYNQ` / `C++`):**  
   Driver dirancang modular (*pluggable*). Kode VSLAM yang sama persis bisa diuji dulu di laptop biasa memakai `MockVslamDriver` (emulasi golden bit-exact tanpa FPGA), lalu tinggal diganti `--backend pynq` atau dijalankan lewat driver C++ saat dipindah ke papan KR260 asli.

### Lapisan 3: Otak Geometri 3D (`orb_records.py`, `orb_backend.py`, & `ORB_SLAM3`)
Begitu FPGA mengembalikan ribuan titik ciri lewat DMA0 dan pasangan cocok lewat DMA1, PS menjalankan 6 langkah matematika pintar:

1. **Membaca Paket `Buffer A` (`parse_frame_bytes`):**  
   Mengubah deretan byte mentah `"ORBK"` dari DMA0 menjadi tabel koordinat `(x, y, level, score, angle)` dan matriks sidik jari `256-bit`. Dengan opsi `include_desc_hex=False` + `memoryview`, PS tidak perlu membuat ribuan teks heksadesimal yang tak terpakai, sehingga parsing jauh lebih cepat.
2. **Pemerataan Titik (`distribute_oct_tree`):**  
   Satu frame `640×480` sering menghasilkan hingga `7.000–8.000` titik mentah yang sering menumpuk di satu objek bertekstur. **OctTree** membagi layar menjadi 4 kotak berulang-ulang secara cerdas dan mengambil titik berskor tertinggi di tiap kotak hingga tersisa ~200–450 titik yang tersebar merata di seluruh layar.
3. **Skala Ulang & Pelurusan Lensa (`scale_to_level0` + `undistort_points`):**  
   Titik yang ditemukan di gambar piramida kecil (`L1..L3`) dikalikan kembali dengan `1,2^level` supaya sejajar di koordinat `640×480`. Jika kamera sudah dikalibrasi (`calibrate_camera.py`), lengkungan lensa cembung (*barrel distortion*) ikut diluruskan.
4. **Mengemas `Buffer B` untuk Matcher FPGA (`pack_matcher_job_stream`):**  
   Menyusun titik frame baru ke kisi kotak `64×48` dengan format bilangan tetap `Q11.8` dan menyertakan tabel batas Lowe ratio (di-*cache* via `@lru_cache` dan vektorisasi NumPy) supaya pencocok 8-jalur di FPGA bisa menyaring pasangan secara instan.
5. **Menebak Gerak Kamera 3D dengan RANSAC & Cheirality (`estimate_pose_and_triangulate_cv2`):**  
   Dari daftar pasangan cocok yang dikirim DMA1, PS memakai OpenCV (`findEssentialMat` + `decomposeEssentialMat`) dengan algoritma **RANSAC**: berulang kali mengambil sampel pasangan titik untuk menemukan rotasi (`R`) dan arah perpindahan (`t`) kamera yang konsisten dengan mayoritas latar belakang ruangan — sekaligus membuang pasangan liar (misalnya kaki/orang yang bergerak). Setelah itu dilakukan uji **Cheirality** agar dari 4 solusi matematika yang mungkin, hanya solusi di mana semua benda benar-benar berada **di depan lensa kamera** yang dipilih.
6. **Menghubungkan Skala & Menggambar Peta 3D (Triangulasi):**  
   Satu kamera (*monocular*) secara alami belum tahu satuan meter absolut (bisa terlihat dekat dan kecil, atau jauh dan besar). PS membandingkan kedalaman titik-titik yang sama antara langkah lalu dan sekarang (*scale propagation*) supaya panjang langkah antar-frame tetap nyambung, lalu menghitung koordinat 3D `(X, Y, Z)` titik di ruangan melalui **triangulasi** sudut pandang dua posisi kamera.

### Lapisan 4: Visualisasi Live & Output Data
Hasil akhir dari PS dapat langsung dinikmati dalam beberapa bentuk:
- **Live Streaming di Browser (`kr260_live_camera.ipynb` via `http://<ip-kria>:9090`):** Mengompresi gambar webcam + titik hijau PL + garis pasangan cyan + peta lintasan atas (`X-Z`) menjadi frame JPEG dan memperbaruinya terus-menerus tanpa kedip melalui `DisplayHandle` Jupyter, lengkap dengan tombol **Stop (■)** yang menutup kamera dan memori DMA secara rapi.
- **4 File Hasil Otomatis** setiap selesai satu sesi (`run_kr260_vslam.py`):
  - `*_overlay.mp4`: Video rekaman tampilan gabungan kamera + lintasan.
  - `*_map.ply`: Peta titik awan 3D berwarna (bisa dibuka di CloudCompare / MeshLab / Blender atau viewer HTML browser).
  - `*_traj.txt`: File lintasan kamera 6-DoF format standar TUM (siap diuji akurasinya dengan `evo_ape` / `evo_rpe`).
  - `*_run.json`: Catatan lengkap posisi tiap frame, waktu tiap stasiun (ms), jumlah keypoint/inlier, dan status alarm PL.

---

## 5. Dua Versi Backend di ARM: Memahami Versi Python (PYNQ) vs. Versi C++ (`ORB-SLAM3`)

Keduanya berbicara dengan **bitstream FPGA yang sama persis (`vslam.bit`)**, alamat register AXI-Lite yang sama (`0xA000_0000`, `0xA001_0000`, `0xA002_0000`), dan format paket biner **Buffer A / Buffer B** yang sama. Bedanya ada di **cara software ARM mengolah hasil FPGA**:

| Aspek | Tahap 1: Backend Python / PYNQ (`sw/host/`) — *Selesai* | Tahap 2: Backend C++17 + `ORB-SLAM3` (`sw/orbslam3/`) — *Selesai & Terverifikasi* |
|---|---|---|
| **Tujuan** | Pembuktian sistem *end-to-end*, visualisasi cepat, live webcam USB, & demo browser (`http://<ip-kria>:9090`). | Performa *real-time* penuh & akurasi SLAM standar publikasi. |
| **Cara Bicara ke FPGA** | `vslam_fpga_driver.py` (`PynqVslamDriver`) memakai `pynq.allocate(..., cacheable=False)` untuk memori DMA `< 2 GB`. | `fpga_vslam_driver.cpp` (`DevMemMmio` + `XrtDmaBuf` lewat `dlopen("libxrt_core.so.2")` + barrier `dsb sy` ARM64 — tanpa butuh PYNQ saat runtime!). |
| **Cara Mengolah Fitur** | `orb_records.py` + `orb_backend.py`: parsing Buffer A & OctTree di Python/NumPy (`~115 ms/frame` menjadi bottleneck utama). | `orbslam3_bridge.hpp` + `fpga_vslam_driver.cpp`: parsing Buffer A + OctTree + salin deskriptor langsung dalam C++ (`2,73 ms/frame` rata-rata **sudah termasuk DMA0**!). |
| **Cara Menyambung ke SLAM** | Pipa mandiri di `run_kr260_vslam.py` — memanggil DMA0 dan DMA1 setiap frame, lalu estimasi gerak frame-ke-frame (*Visual Odometry*) dengan `cv2.findEssentialMat` + `reseed_kf`. | **Hook reversibel** (`apply_fpga_hooks.py`) disisipkan ke `ORBextractor.cc` (DMA0) dan `ORBmatcher.cc::SearchForInitialization()` (DMA1). Cukup ganti env var `VSLAM_USE_FPGA=0` (CPU) atau `1` (FPGA) **tanpa kompilasi ulang**! |
| **Otak Geometri 3D** | *Visual Odometry* frame-ke-frame (belum ada Local BA atau Loop Closure → rentan *scale drift* monokular). | **ORB-SLAM3 penuh**: Keyframe, Local Mapping, optimasi peta g2o (*Local/Global Bundle Adjustment*), relokalisasi `DBoW2` (`ORBvoc.txt`), dan **Loop Closure**. |
| **Hasil Nyata di KR260 (TUM `fr1/xyz`)** | **`5,27 FPS`** (`189,9 ms/f`), **ATE RMSE `15,12 cm`** (`0,1512 m`), `796` frame. | **`14,10–14,45 FPS`** (`69,2 ms` med, **`2,20×`** lebih cepat dari CPU `6,41 FPS`), **ATE RMSE `1,02 cm`** (`0,0102 m` — **`14,8×`** lebih akurat dari Tahap 1, hanya `+2 mm` dari CPU `0,82 cm`!). |

### Ringkasnya: Kapan Memakai Versi Python vs. Versi C++?
- **Pakai Versi Python (`sw/host/`):** saat ingin **demo cepat di browser (Jupyter)**, uji webcam USB langsung, atau ekspor cepat video overlay `.mp4`, awan titik 3D `.ply`, dan telemetry per-frame `.json`.
- **Pakai Versi C++ (`sw/orbslam3/` + `ORB_SLAM3`):** saat ingin **akurasi SLAM sesungguhnya (`~1 cm` ATE)**, kecepatan 2× lebih tinggi, dan perbandingan ilmiah *apple-to-apple* melawan CPU `ORB-SLAM3` pada dataset TUM/EuRoC (dengan tombol instan `VSLAM_USE_FPGA=0` vs `1`).

### Apa yang Dilakukan `ORB-SLAM3` di Belakang Layar (Termasuk `Optimizer.cc`)?
Banyak orang bertanya: *"Mengapa akurasi langsung turun drastis dari `15,12 cm` (Tahap 1 Python) menjadi `1,02 cm` (Tahap 2 C++), padahal keduanya memakai titik ciri dari FPGA yang sama?"* Jawabannya ada pada **3 thread paralel C++** di `ORB_SLAM3` dan file utamanya **`src/Optimizer.cc`** (berbasis pustaka graf **g2o** + **Eigen3**):

1. **Thread 1 — `Tracking.cc` (Setiap Frame, Memakai FPGA `DMA0` + `DMA1`):**
   - Memanggil FPGA `DMA0` (`ORBextractor.cc` hook) untuk mengekstrak titik ciri (`2,73 ms`).
   - Pada frame awal, memanggil FPGA `DMA1` (`ORBmatcher.cc` hook) untuk inisialisasi peta 3D pertama (`609` titik).
   - Pada frame selanjutnya, memproyeksikan titik peta 3D ke frame baru lalu memanggil **`Optimizer::PoseOptimization()`** (di `Optimizer.cc`): mengoptimalkan **hanya posisi kamera saat ini (6-DoF)** sambil menjaga titik peta 3D tetap diam, meminimalkan kesalahan proyeksi ulang (*reprojection error*) dengan fungsi robust **Huber** agar outlier dibuang.
2. **Thread 2 — `LocalMapping.cc` (Setiap KeyFrame Baru):**
   - Memilih frame penting (*KeyFrame*), melakukan triangulasi titik peta 3D baru, lalu memanggil **`Optimizer::LocalBundleAdjustment()`** (di `Optimizer.cc`): mengoptimalkan **posisi beberapa KeyFrame terakhir + ribuan titik 3D lokal secara bersamaan** memakai solver *Levenberg-Marquardt* di g2o. Inilah yang mengunci skala monokular dan memangkas drift dari belasan sentimeter menjadi ~1 cm!
3. **Thread 3 — `LoopClosing.cc` (Saat Kembali ke Tempat Lama):**
   - Menggunakan kamus visual **`DBoW2` (`ORBvoc.txt`)** untuk mengenali apakah kamera pernah melihat ruangan ini sebelumnya.
   - Jika terdeteksi *loop*, memanggil **`Optimizer::OptimizeSim3()`**, **`Optimizer::OptimizeEssentialGraph()`**, dan **`Optimizer::GlobalBundleAdjustment()`** (di `Optimizer.cc`) untuk "menjahit" seluruh lintasan dari awal sampai akhir agar drift kumulatif hilang.

*(Catatan praktis kompilasi: Karena `Optimizer.cc` (~5.400 baris) menginstansiasi banyak template matriks `Eigen3` + `g2o` untuk 6 fungsi optimasi di atas, GCC 11 di ARM64 sempat memakai >4 GB RAM saat `-O3`; itulah mengapa kita mengompilasi `Optimizer.cc` memakai `-O2 --param ggc-min-expand=10 --param ggc-min-heapsize=32768` seperti dicatat di [`changes.md`](changes.md).)*

---

## 6. Hasil Nyata yang Sudah Terverifikasi di Papan Kria KR260

Semua angka di bawah ini adalah **pengukuran langsung di chip KR260** (bukan perkiraan):

### A. Verifikasi Pada Chip Asli (Kria KR260 @ `200 MHz`, `640×480`)
- **Ekstraksi Fitur FPGA (DMA0):**
  - Mode Python DMA mentah: **`1,875 ms` median (`533,4 FPS`)**, `0` kesalahan frame (`dropped=0`, `tlast_err=False`), **100% bit-exact** (`7.952 / 7.952` titik & sidik jari sama persis dengan model golden software).
  - Mode C++ Driver (`kr260_hw_smoke --devmem` + XRT CMA): **`4,270 ms` median (`234,2 FPS`)** sudah termasuk parsing penuh `8.192` record.
  - Di dalam `ORB-SLAM3` C++ nyata (`798` frame TUM `fr1/xyz`): **`2,73 ms` rata-rata (`366 FPS`)** (`EXT_FRAME_ID = 797`, `EXT_N_PIXELS = 307200`, `EXT_ERR = 0x0`).
- **Pencocokan Fitur 8-Jalur (DMA1):**
  - `100% bit-exact` dengan model ORB-SLAM3: **`69/69`** (`1,910 ms`), **`265/265`** (`2,845 ms`), **`310/310`** pasangan EuRoC `mh01_300_1` (`3,823 ms`, `261,6 FPS`), serta **`2,99 ms/call`** (`5000×5000 → 847` cocok) saat inisialisasi `ORB-SLAM3` di TUM `fr1/xyz`.
- **Tahap 1 — Sistem PYNQ End-to-End (`sw/host/`):**
  - Pada video penuh `dummy.mp4` (`stride=2`, `246` frame dengan auto-recovery `reseed_kf`), sistem memulihkan **`227/245` pose (`92,7%`)**, `reseed=4`, **`26.467` titik peta 3D** pada **`10,19 FPS`** — tercatat **`152,0×` lebih cepat** dibandingkan Python konvensional ([`compareHasil/hasilNew.xlsx`](compareHasil/hasilNew.xlsx)) pada 50 frame identik (`6,10 dtk` vs `927,13 dtk`), dengan kecocokan fitur mentah `99,93%`.
  - Pada TUM RGB-D `freiburg1_xyz` (`798` frame): **`794/797` `accepted`** (`0` hilang), **RPE RMSE `9,79 mm` & `0,721°`**, **Sim(3) ATE RMSE `15,12 cm` (`0,1512 m`)** pada **`5,27 FPS`**.
- **Tahap 2 — Sistem C++ `ORB-SLAM3` End-to-End pada TUM RGB-D `freiburg1_xyz` (`798` frame, Terverifikasi 12 Des 2026):**
  - **`ORBSLAM3_CPU` (`VSLAM_USE_FPGA=0`):** `147,5 ms` med / `156,0 ms` mean (**`6,41–6,78 FPS`**), **Sim(3) ATE RMSE `0,82 cm` (`0,0082 m`)**, Max `2,79 cm`, korelasi **`r = +0,999`** (X/Y/Z, 29 KeyFrame).
  - **`ORBSLAM3_FPGA` (`VSLAM_USE_FPGA=1`, DMA0+DMA1):** **`69,2 ms` med / `70,9 ms` mean (`14,10–14,45 FPS`, `2,20×` lebih cepat!)**, **Sim(3) ATE RMSE `1,02 cm` (`0,0102 m`, `14,8×` lebih akurat dari Tahap 1!)**, Max **`2,43 cm`** (lebih rendah dari CPU), korelasi **`r = +0,998`** (X/Y/Z, 22 KeyFrame).
- **Kompatibilitas Kamus ORB-SLAM3 (`ORBvoc.txt`):**
  - Verifikasi silang `check_opencv_polarity.py` menunjukkan jarak Hamming median hanya **`23 / 256` bit** terhadap OpenCV asli (vs `128` acak / `233` terbalik) — artinya **siap pakai untuk DBoW2 relocalization tanpa mengubah RTL FPGA**.

### B. Pemakaian Sumber Daya Chip FPGA Kria K26
*(Catatan jujur: angka berikut berasal dari **sintesis Vivado 2026.1 OOC pra-routing @ `200 MHz`**; laporan formal pasca-routing/`power` untuk `vslam.bit` lengkap masih dalam antrean tim PL.)*

| Sumber Daya FPGA | Terpakai (OOC `200 MHz`) | Keterangan Singkat |
|---|---:|---|
| **LUT** (Gerbang Logika) | `52,94%` (`62.005 / 117.120`) | Turun jauh dari `87%` berkat berbagi 1 modul `rbrief_fast` |
| **Flip-Flop** (Register) | `33,81%` (`79.207 / 234.240`) | `0` latch, `0` reset asinkron |
| **BRAM36** (Memori Baris) | `36,46%` (`52,5 / 144`) | Untuk line buffer piramida, jendela `37×37`, dan antrean |
| **URAM288** (UltraRAM) | `78,13%` (`50 / 64`) | `40` di matcher 8-jalur + `10` di penulis Buffer A |
| **DSP48E2** (Pengali Keras) | `4,41%` (`55 / 1.248`) | Hampir seluruh blur, rBRIEF, & matcher bebas DSP (`0` DSP) |

---

## 7. Status Proyek & Batasan Desain

### Yang Sudah Jalan
- Seluruh pipeline RTL FPGA (`vslam_pl_top`) + bitstream KR260 `200 MHz` (`vslam.bit` + `vslam.hwh`).
- **Tahap 1 PYNQ Selesai Penuh di Chip KR260 (`sw/host/`):** driver PYNQ/UIO/Mock, runner video/dataset/kamera dengan auto-recovery `reseed_kf`, demo Jupyter (`kr260_vslam_demo.ipynb` & `kr260_live_camera.ipynb` via USB webcam `/dev/video0`), exporter `.ply`/`.mp4`, serta evaluator akurasi TUM RGB-D (`eval_tum_ate.py` & `compare_tum.py`).
- **Tahap 2 C++17 + `ORB-SLAM3` Selesai & Terverifikasi di Chip KR260 (`sw/orbslam3/`):** `ORB_SLAM3` (`mono_tum`) terintegrasi penuh dengan DMA0 + DMA1 (`EXT_FRAME_ID = 797`, `2,20×` lebih cepat di `14,1–14,5 FPS`, **ATE RMSE `1,02 cm`** pada TUM `freiburg1_xyz`), lengkap dengan backup SD card portabel (`kria_vslam_kr260.img.zst`, `5,3 GB`).

### Yang Sedang & Akan Dikerjakan
1. **Pengukuran Pelengkap Slide Metrik (`progress12Dec.md`):** Mengukur daya nyata di papan KR260 (`sudo xmutil platformstats -p`, target `< 5 W`), mengukur FPS *headless* tanpa beban render OpenGL Pangolin (`bUseViewer = false`), serta mengambil median 5 percobaan pada TUM `fr1/xyz`, TUM `fr1/desk`, EuRoC `MH_01_easy`, dan perbandingan 4-jalur dengan Python konvensional.
2. **Tugas Paralel Tim PL:** Menyetor laporan resmi *post-route* timing/resource/daya dari Vivado untuk `vslam.bit` lengkap serta script reproduksi Block Design (`recreate_bd.tcl`).
3. **Opsional Demo Lanjutan:** Ekspor pose penuh `798` frame (`CameraTrajectory.txt`) untuk viewer 3D super mulus, `dummy.mp4` Tahap 2 (`run_stage2_dummy_bench.sh`), kalibrasi lensa USB pribadi (`calibrate_camera.py`), dan node ROS 2 untuk RViz2.

### Batasan Desain yang Disengaja (Trade-Off Hardware)
- **4 level piramida (`L0..L3`)**, bukan 8 level seperti standar ORB-SLAM3 CPU, agar muat di LUT/BRAM chip K26 tanpa mengantrekan ulang frame.
- **Satu ambang FAST (`FAST_THR=20`)** tanpa *retry* ambang rendah (`thr=7`), tetap dapat diubah secara *runtime* lewat register AXI-Lite oleh ARM jika pemandangan terlalu sepi/ramai.

---

## 8. Peta Folder & Kamus Istilah Singkat

### Struktur Folder Utama
| Folder | Isi & Peran |
|---|---|
| `common/` | Konfigurasi pusat `vslam_cfg_pkg.sv` & parser Python `vslam_cfg.py` |
| `hw/` | Kode RTL SystemVerilog tiap blok (`pyramid/`, `fast/`, `gaussian/`, `orientation/`, `rbrief/`, `matcher/`, `frontend_top/`) + model golden & testbench |
| `sw/host/` | Driver Python PYNQ/UIO/Mock, kalibrasi kamera, exporter 3D `.ply`, dan Jupyter Notebook (`notebooks/`) |
| `sw/orbslam3/` | Driver C++17 berkecepatan tinggi, bridge ke `ORB_SLAM3`, paket ROS 2 (`ros2_vslam_node/`), dan skrip deploy KR260 |
| `impl/` | Proyek & skrip Vivado Block Design untuk membangun bitstream |
| `docs/` | Dokumentasi arsitektur, peta modul (`docs/integration.md`), dan catatan teknis |

### Kamus Mini Istilah
- **AXI-Lite / Register:** "Panel tombol kendali" di memori agar software ARM bisa menyalakan/mematikan modul FPGA dan membaca statusnya.
- **CMA (*Contiguous Memory Allocator*) & Cache:** Blok RAM fisik berurutan yang dibebaskan dari *cache* CPU supaya data gambar/fitur bisa langsung ditukar dengan aman lewat DMA tanpa korup.
- **Keypoint (Titik Ciri):** Titik sudut khas pada gambar yang mudah dikenali ulang di frame berikutnya.
- **OctTree:** Teknik membagi gambar menjadi kotak-kotak yang makin kecil agar titik ciri yang dipilih tersebar merata, tidak menumpuk di satu tempat.
- **Descriptor (Sidik Jari):** Kode biner 256-bit yang menggambarkan pola kecerahan di sekitar sebuah keypoint.
- **Hamming Distance:** Jumlah posisi bit yang berbeda antara dua sidik jari (0 = identik sempurna).
- **RANSAC:** Metode menyaring "pasangan bohong" (outlier, misalnya orang lewat) supaya perhitungan gerak kamera tidak melenceng.
- **Triangulasi:** Menghitung posisi kedalaman 3D `(X, Y, Z)` suatu titik benda dengan membandingkan sudut pandangnya dari dua posisi kamera yang berbeda.
- **Visual Odometry (VO) vs SLAM Penuh:** VO menghitung langkah dari frame ke frame (bisa sedikit meleset seiring waktu), sedangkan **SLAM penuh** (`ORB-SLAM3`) mengingat peta global dan mengoreksi kesalahan saat kembali ke tempat lama (*Loop Closure*).
- **Bit-exact:** Hasil hitungan hardware FPGA sama persis bit demi bit dengan referensi software tanpa selisih pembulatan.
- **PYNQ:** Kerangka Python dari Xilinx/AMD agar pengguna dapat mengakses chip FPGA lewat Python & Jupyter Notebook di browser.
- **ROS 2:** Sistem komunikasi standar robotika (dipakai di Tahap 2 jika ingin mengirim peta & posisi kamera ke RViz2 di laptop).

---
*Lihat [`Plan.md`](Plan.md) untuk daftar langkah pengerjaan terkini, [`Context.md`](Context.md) untuk ringkasan teknis bagi AI agent, dan [`docs/integration.md`](docs/integration.md) untuk spesifikasi port setiap modul.*
