"""
rbrief_only.py : model Python (golden model) untuk modul rBRIEF

Tugas modul rBRIEF:
    Untuk SATU keypoint, hasilkan descriptor 256-bit. Caranya: ambil 256 pasang
    titik (A, B) di sekitar keypoint, lalu bandingkan kecerahan A dan B. Kalau A
    lebih terang dari B, bit descriptor-nya 1, selain itu 0. Sebelum dibandingkan,
    pola titik diputar mengikuti arah (sudut) keypoint.

Input:
    window   : tabel 37x37, tiap isi = kecerahan piksel 6-bit (0..63).
               Sudah melewati Gaussian dan kuantisasi (dikerjakan modul lain).
    cos_val  : cos sudut keypoint, bilangan bulat bertanda, dikali 128 (-128..+128)
    sin_val  : sin sudut keypoint, bilangan bulat bertanda, dikali 128 (-128..+128)
               (cos_val dan sin_val dikirim oleh modul orientasi)

Output:
    descriptor 256-bit (bilangan bulat Python), bit ke-i berasal dari pasangan ke-i.

Tujuan file ini:
    1. Jadi acuan yang benar untuk membandingkan hasil RTL SystemVerilog.
    2. Membuat file vektor tes (.hex) yang dibaca testbench.

Cara pakai:
    1. Atur NAMA_GAMBAR di bagian PENGATURAN (di bawah import):
         NAMA_GAMBAR = None              -> window tes berisi angka acak
         NAMA_GAMBAR = "tes_gambar.jpg"  -> window tes dipotong dari gambar itu
                                            (butuh: pip install numpy opencv-python)
    2. Jalankan file ini (tombol Run, atau: python rbrief_only.py)
    Hasilnya folder vectors/ (di samping file ini) berisi pattern_rom.hex,
    windows.hex, params.hex, dan expected.hex
"""
import math
import os
import random
import sys

_COMMON_MODEL = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../../common/model"))
if _COMMON_MODEL not in sys.path:
    sys.path.insert(0, _COMMON_MODEL)
from vslam_cfg import CFG

# =============================================================================
# PENGATURAN (satu-satunya yang perlu kamu ubah)
# =============================================================================
# Sumber window untuk vektor tes:
#   NAMA_GAMBAR = None              -> tanpa gambar, window berisi angka acak
#   NAMA_GAMBAR = "tes_gambar.jpg"  -> window dipotong dari gambar ini
# Cukup nama file kalau gambarnya satu folder dengan file .py ini. Kalau gambarnya
# di tempat lain, tulis path lengkap, misalnya r"C:\folder\tes_gambar.jpg".
FOLDER_SKRIP = os.path.dirname(os.path.abspath(__file__))
NAMA_GAMBAR = os.path.join(FOLDER_SKRIP, "../sim/tes_gambar.jpg")

# =============================================================================
# 1. KONSTANTA
# =============================================================================
HALF = int(CFG.PATCH_HALF)      # jarak dari pusat window ke tepinya (piksel).
                                # Koordinat relatif titik ada di rentang -18..+18.
WIN = int(CFG.PATCH_WIN)        # lebar window = 18 kiri + 1 pusat + 18 kanan = 37
N_BITS = int(CFG.BRIEF_BITS)    # jumlah pasangan titik = jumlah perbandingan = panjang descriptor
SCALE_BITS = int(CFG.BRIEF_SCALE_BITS) # cos dan sin dikali 2^7 = 128 agar menjadi bilangan bulat.
                                # Contoh: cos = 0,866 disimpan sebagai 111 (0,866 x 128).


# =============================================================================
# 2. POLA TITIK (di hardware disimpan sebagai ROM)
# =============================================================================
OPENCV_BIT_PATTERN_31 = (
    # Official OpenCV / ORB-SLAM3 bit_pattern_31_[256*4]: (x1, y1, x2, y2) per bit, range [-13, 12].
    8, -3, 9, 5, 4, 2, 7, -12, -11, 9, -8, 2, 7, -12, 12, -13, 2, -13, 2, 12, 1, -7, 1, 6, -2, -10, -2, -4, -13, -13, -11, -8,
    -13, -3, -12, -9, 10, 4, 11, 9, -13, -8, -8, -9, -11, 7, -9, 12, 7, 7, 12, 6, -4, -5, -3, 0, -13, 2, -12, -3, -9, 0, -7, 5,
    12, -6, 12, -1, -3, 6, -2, 12, -6, -13, -4, -8, 11, -13, 12, -8, 4, 7, 5, 1, 5, -3, 10, -3, 3, -7, 6, 12, -8, -7, -6, -2,
    -2, 11, -1, -10, -13, 12, -8, 10, -7, 3, -5, -3, -4, 2, -3, 7, -10, -12, -6, 11, 5, -12, 6, -7, 5, -6, 7, -1, 1, 0, 4, -5,
    9, 11, 11, -13, 4, 7, 4, 12, 2, -1, 4, 4, -4, -12, -2, 7, -8, -5, -7, -10, 4, 11, 9, 12, 0, -8, 1, -13, -13, -2, -8, 2,
    -3, -2, -2, 3, -6, 9, -4, -9, 8, 12, 10, 7, 0, 9, 1, 3, 7, -5, 11, -10, -13, -6, -11, 0, 10, 7, 12, 1, -6, -3, -6, 12,
    10, -9, 12, -4, -13, 8, -8, -12, -13, 0, -8, -4, 3, 3, 7, 8, 5, 7, 10, -7, -1, 7, 1, -12, 3, -10, 5, 6, 2, -4, 3, -10,
    -13, 0, -13, 5, -13, -7, -12, 12, -13, 3, -11, 8, -7, 12, -4, 7, 6, -10, 12, 8, -9, -1, -7, -6, -2, -5, 0, 12, -12, 5, -7, 5,
    3, -10, 8, -13, -7, -7, -4, 5, -3, -2, -1, -7, 2, 9, 5, -11, -11, -13, -5, -13, -1, 6, 0, -1, 5, -3, 5, 2, -4, -13, -4, 12,
    -9, -6, -9, 6, -12, -10, -8, -4, 10, 2, 12, -3, 7, 12, 12, 12, -7, -13, -6, 5, -4, 9, -3, 4, 7, -1, 12, 2, -7, 6, -5, 1,
    -13, 11, -12, 5, -3, 7, -2, -6, 7, -8, 12, -7, -13, -7, -11, -12, 1, -3, 12, 12, 2, -6, 3, 0, -4, 3, -2, -13, -1, -13, 1, 9,
    7, 1, 8, -6, 1, -1, 3, 12, 9, 1, 12, 6, -1, -9, -1, 3, -13, -13, -10, 5, 7, 7, 10, 12, 12, -5, 12, 9, 6, 3, 7, 11,
    5, -13, 6, 10, 2, -12, 2, 3, 3, 8, 4, -6, 2, 6, 12, -13, 9, -12, 10, 3, -8, 4, -7, 9, -11, 12, -4, -6, 1, 12, 2, -8,
    6, -9, 7, -4, 2, 3, 3, -2, 6, 3, 11, 0, 3, -3, 8, -8, 7, 8, 9, 3, -11, -5, -6, -4, -10, 11, -5, 10, -5, -8, -3, 12,
    -10, 5, -9, 0, 8, -1, 12, -6, 4, -6, 6, -11, -10, 12, -8, 7, 4, -2, 6, 7, -2, 0, -2, 12, -5, -8, -5, 2, 7, -6, 10, 12,
    -9, -13, -8, -8, -5, -13, -5, -2, 8, -8, 9, -13, -9, -11, -9, 0, 1, -8, 1, -2, 7, -4, 9, 1, -2, 1, -1, -4, 11, -6, 12, -11,
    -12, -9, -6, 4, 3, 7, 7, 12, 5, 5, 10, 8, 0, -4, 2, 8, -9, 12, -5, -13, 0, 7, 2, 12, -1, 2, 1, 7, 5, 11, 7, -9,
    3, 5, 6, -8, -13, -4, -8, 9, -5, 9, -3, -3, -4, -7, -3, -12, 6, 5, 8, 0, -7, 6, -6, 12, -13, 6, -5, -2, 1, -10, 3, 10,
    4, 1, 8, -4, -2, -2, 2, -13, 2, -12, 12, 12, -2, -13, 0, -6, 4, 1, 9, 3, -6, -10, -3, -5, -3, -13, -1, 1, 7, 5, 12, -11,
    4, -2, 5, -7, -13, 9, -9, -5, 7, 1, 8, 6, 7, -8, 7, 6, -7, -4, -7, 1, -8, 11, -7, -8, -13, 6, -12, -8, 2, 4, 3, 9,
    10, -5, 12, 3, -6, -5, -6, 7, 8, -3, 9, -8, 2, -12, 2, 8, -11, -2, -10, 3, -12, -13, -7, -9, -11, 0, -10, -5, 5, -3, 11, 8,
    -2, -13, -1, 12, -1, -8, 0, 9, -13, -11, -12, -5, -10, -2, -10, 11, -3, 9, -2, -13, 2, -3, 3, 2, -9, -13, -4, 0, -4, 6, -3, -10,
    -4, 12, -2, -7, -6, -11, -4, 9, 6, -3, 6, 11, -13, 11, -5, 5, 11, 11, 12, 6, 7, -5, 12, -2, -1, 12, 0, 7, -4, -8, -3, -2,
    -7, 1, -6, 7, -13, -12, -8, -13, -7, -2, -6, -8, -8, 5, -6, -9, -5, -1, -4, 5, -13, 7, -8, 10, 1, 5, 5, -13, 1, 0, 10, -13,
    9, 12, 10, -1, 5, -8, 10, -9, -1, 11, 1, -13, -9, -3, -6, 2, -1, -10, 1, 12, -13, 1, -8, -10, 8, -11, 10, -6, 2, -13, 3, -6,
    7, -13, 12, -9, -10, -10, -5, -7, -10, -8, -8, -13, 4, -6, 8, 5, 3, 12, 8, -13, -4, 2, -3, -3, 5, -13, 10, -12, 4, -13, 5, -1,
    -9, 9, -4, 3, 0, 3, 3, -9, -12, 1, -6, 1, 3, 2, 4, -8, -10, -10, -10, 9, 8, -13, 12, 12, -8, -12, -6, -5, 2, 2, 3, 7,
    10, 6, 11, -8, 6, 8, 8, -12, -7, 10, -6, 5, -3, -9, -3, 9, -1, -13, -1, 5, -3, -7, -3, 4, -8, -2, -8, 3, 4, 2, 12, 12,
    2, -5, 3, 11, 6, -9, 11, -13, 3, -1, 7, 12, 11, -1, 12, 4, -3, 0, -3, 6, 4, -11, 4, 12, 2, -4, 2, 1, -10, -6, -8, 1,
    -13, 7, -11, 1, -13, 12, -11, -13, 6, 0, 11, -13, 0, -1, 1, 4, -13, 3, -9, -2, -9, 8, -6, -3, -13, -6, -8, -2, 5, -9, 8, 10,
    2, 7, 3, -9, -1, -6, -1, -1, 9, 5, 11, -2, 11, -3, 12, -8, 3, 0, 3, 5, -1, 4, 0, 10, 3, -6, 4, 5, -13, 0, -10, 5,
    5, 8, 12, 11, 8, 9, 9, -6, 7, -4, 8, -12, -10, 4, -10, 9, 7, 3, 12, 4, 9, -7, 10, -2, 7, 0, 12, -2, -1, -6, 0, -11,
)


def make_pattern(seed=int(CFG.PATTERN_SEED), use_opencv=None):
    """Buat 256 pasangan titik (A, B). Tiap titik berbentuk (x, y) relatif
    terhadap pusat keypoint, dengan x dan y antara -13 dan +13.

    Return: list berisi 256 elemen, masing-masing ((x1, y1), (x2, y2)).
        (x1, y1) = titik A, (x2, y2) = titik B.

    use_opencv=None -> ikut CFG.PATTERN_USE_OPENCV (1 = tabel resmi OpenCV
    bit_pattern_31_ dari orb.cpp, 0 = pola acak seed PATTERN_SEED).
    """
    if use_opencv is None:
        use_opencv = bool(CFG.PATTERN_USE_OPENCV)
    if use_opencv:
        assert len(OPENCV_BIT_PATTERN_31) == N_BITS * 4, "OpenCV pattern must have 256*4 entries"
        assert all(-13 <= v <= 13 for v in OPENCV_BIT_PATTERN_31), "OpenCV pattern value out of [-13, 13]"
        p = OPENCV_BIT_PATTERN_31
        return [((p[4 * i], p[4 * i + 1]), (p[4 * i + 2], p[4 * i + 3])) for i in range(N_BITS)]
    rng = random.Random(seed)       # seed tetap -> pola selalu sama tiap dijalankan
    pattern = []
    for _ in range(N_BITS):
        titik_a = (rng.randint(-13, 13), rng.randint(-13, 13))
        titik_b = (rng.randint(-13, 13), rng.randint(-13, 13))
        pattern.append((titik_a, titik_b))
    return pattern


# =============================================================================
# 3. INTI rBRIEF
# =============================================================================
def rotate(x, y, c, s):
    """Putar satu titik (x, y) sebesar sudut yang diwakili c (cos) dan s (sin).

    c dan s sudah dikali 128, jadi hasil perkalian juga 128 kali lebih besar
    dari nilai sebenarnya. Geser kanan sebanyak SCALE_BITS (>> 7) berarti dibagi
    128, yang mengembalikan hasil ke satuan piksel.

    Return: (xr, yr) = koordinat titik setelah diputar (bilangan bulat).
    """
    # Penambah pembulatan. Geser kanan selalu membulatkan ke bawah. Dengan
    # menambah 0,5 sebelum dibagi, hasilnya menjadi pembulatan ke bilangan bulat
    # terdekat. Karena kita bekerja dalam skala 128, 0,5 ditulis sebagai 64.
    round_offset = 1 << (SCALE_BITS - 1)        # = 64

    # Rumus rotasi 2D:  x' = x*cos - y*sin     y' = x*sin + y*cos
    # Python menggeser bilangan negatif secara aritmetik (>>), sama dengan >>>
    # pada variabel signed di SystemVerilog.
    xr = (x * c - y * s + round_offset) >> SCALE_BITS
    yr = (x * s + y * c + round_offset) >> SCALE_BITS
    return xr, yr


def rbrief(window, pattern, cos_val, sin_val):
    """Hitung descriptor 256-bit untuk satu keypoint.

    window  : tabel 37x37, diakses sebagai window[baris][kolom].
              Baris 0 = paling atas (y = -18), kolom 0 = paling kiri (x = -18).
    pattern : 256 pasangan titik dari make_pattern().
    cos_val, sin_val : arah keypoint (lihat keterangan di atas file).

    Return: bilangan bulat 256-bit. Bit ke-i bernilai 1 kalau titik A pasangan
            ke-i lebih terang dari titik B, selain itu 0.
    """
    desc = 0    # descriptor mulai dari 256 bit nol

    # Ulangi untuk setiap pasangan titik. i = nomor pasangan = nomor bit.
    for i, ((x1, y1), (x2, y2)) in enumerate(pattern):

        # Langkah 1: putar titik A dan titik B. cos_val dan sin_val sama untuk
        # seluruh 256 pasangan, karena sudutnya milik keypoint, bukan milik pasangan.
        xa, ya = rotate(x1, y1, cos_val, sin_val)
        xb, yb = rotate(x2, y2, cos_val, sin_val)

        # Langkah 2: geser titik pusat dari (0,0) ke (18,18). Koordinat relatif
        # bisa negatif (-18..+18), sedangkan indeks tabel harus 0..36.
        # c = kolom (dari x), r = baris (dari y).
        kolom_a, baris_a = xa + HALF, ya + HALF
        kolom_b, baris_b = xb + HALF, yb + HALF

        # Langkah 3: pengaman. Pastikan keempat indeks ada di dalam window (0..36).
        # Secara matematis tidak akan pernah gagal (lihat check_range). Tanpa ini,
        # indeks negatif di Python diam-diam membaca dari belakang tabel.
        assert 0 <= kolom_a < WIN and 0 <= baris_a < WIN, f"titik A di luar window (pasangan {i})"
        assert 0 <= kolom_b < WIN and 0 <= baris_b < WIN, f"titik B di luar window (pasangan {i})"

        # Langkah 4: bandingkan kecerahan. Urutan indeks: [baris][kolom].
        # CFG.BRIEF_CMP_LT=1 -> OpenCV bit_pattern_31_ (pix_a < pix_b); 0 -> legacy (pix_a > pix_b).
        cmp_lt = int(CFG.BRIEF_CMP_LT) != 0
        va = window[baris_a][kolom_a]
        vb = window[baris_b][kolom_b]
        if (va < vb) if cmp_lt else (va > vb):
            desc |= 1 << i      # 1 << i = angka yang hanya bit ke-i bernilai 1

    return desc


# =============================================================================
# 4. BANTUAN UNTUK TES (bukan bagian modul rBRIEF)
#    Bagian ini hanya membuat data dummy untuk menguji RTL. Pada sistem asli,
#    window datang dari modul Gaussian, dan cos/sin dari modul orientasi.
# =============================================================================
def sample_trig_pairs():
    """Buat semua pasangan (cos, sin) yang mungkin dikirim modul orientasi.

    Lingkaran dibagi 64 sektor. Cukup dibuat 16 sektor untuk kuadran pertama
    (0..90 derajat), lalu kuadran lain didapat dengan membalik tanda.
    Total: 16 sektor x 4 kombinasi tanda = 64 pasangan.
    """
    pairs = []
    for k in range(16):                                 # k = nomor sektor
        # Sudut tengah sektor ke-k. Tiap sektor selebar 90/16 = 5,625 derajat.
        sudut = math.radians((k + 0.5) * 90.0 / 16)
        # Dikali 128 lalu dibulatkan menjadi bilangan bulat.
        c = round(math.cos(sudut) * 128)
        s = round(math.sin(sudut) * 128)
        # Variasi tanda mewakili keempat kuadran.
        for tanda_c in (1, -1):
            for tanda_s in (1, -1):
                pairs.append((tanda_c * c, tanda_s * s))
    return pairs


def check_range():
    """Buktikan bahwa titik hasil rotasi tidak pernah keluar dari window.

    Coba semua titik di kotak 27x27 (-13..+13) dengan semua 64 pasangan sudut,
    lalu catat koordinat hasil rotasi yang paling jauh dari pusat.
    Harus <= 18 (batas window 37x37).
    """
    terjauh = 0
    for c, s in sample_trig_pairs():
        for x in range(-13, 14):
            for y in range(-13, 14):
                xr, yr = rotate(x, y, c, s)
                terjauh = max(terjauh, abs(xr), abs(yr))
    assert terjauh <= HALF, "ada titik yang keluar dari window"
    return terjauh


def s5(v):
    """Ubah bilangan bulat (boleh negatif) menjadi 5 bit two's complement.
    Contoh: -5 -> 0b11011 (27). Format ini dipakai hardware untuk bilangan negatif."""
    return v & 0x1F


def s9(v):
    """Sama seperti s5, tetapi 9 bit (untuk cos dan sin yang rentangnya -128..+128)."""
    return v & 0x1FF


def dump_pattern_rom(pattern, path):
    """Tulis isi ROM pola ke file hex (dibaca $readmemh di SystemVerilog).

    Satu baris = satu pasangan titik. Empat koordinat (x1, y1, x2, y2) masing-masing
    5 bit digabung menjadi 20 bit, ditulis sebagai 5 digit hex.
    """
    with open(path, "w") as f:
        for (x1, y1), (x2, y2) in pattern:
            word = (s5(x1) << 15) | (s5(y1) << 10) | (s5(x2) << 5) | s5(y2)
            f.write(f"{word:05X}\n")


def dump_rbrief_lut_svh(pattern, path):
    """Generate rbrief_lut.svh: pre-rotated constant window_flat offsets per 6-bit angle_idx.

    Eliminates runtime rotation multipliers and variable 1369:1 muxes in rbrief_fast.sv.
    With `define RBRIEF_LUT_PARAMS it declares RBRIEF_N_UPTS and pair index LUTs; without it
    it emits the 64-arm `case (angle_idx)` for Stage-1 always_ff sampling.
    """
    from trig_decoder import decode_trig

    uniq_pts = []
    pt_to_idx = {}
    for pa, pb in pattern:
        for p in (pa, pb):
            if p not in pt_to_idx:
                pt_to_idx[p] = len(uniq_pts)
                uniq_pts.append(p)

    pair_a = [pt_to_idx[pa] for pa, _ in pattern]
    pair_b = [pt_to_idx[pb] for _, pb in pattern]
    n_upts = len(uniq_pts)
    n_pairs = len(pattern)
    assert n_upts <= 512, "9-bit unique-point index overflow"

    a_val = 0
    b_val = 0
    for i in range(n_pairs):
        a_val |= (pair_a[i] & 0x1FF) << (9 * i)
        b_val |= (pair_b[i] & 0x1FF) << (9 * i)

    lines = [
        "// Auto-generated by hw/rbrief/model/rbrief_python.py - do not edit by hand.",
        "`ifdef RBRIEF_LUT_PARAMS",
        f"localparam int RBRIEF_N_UPTS = {n_upts};",
        f"localparam int RBRIEF_PATTERN_OPENCV = {int(CFG.PATTERN_USE_OPENCV)};",
        f"localparam int RBRIEF_CMP_LT_GEN = {int(CFG.BRIEF_CMP_LT)};",
        f"localparam logic [{n_pairs * 9 - 1}:0] RBRIEF_PAIR_A = {n_pairs * 9}'h{a_val:0{(n_pairs * 9 + 3) // 4}x};",
        f"localparam logic [{n_pairs * 9 - 1}:0] RBRIEF_PAIR_B = {n_pairs * 9}'h{b_val:0{(n_pairs * 9 + 3) // 4}x};",
        "`else",
    ]
    trig_64 = [decode_trig((ang >> 4) & 0x3, ang & 0xF) for ang in range(64)]
    for u, (x, y) in enumerate(uniq_pts):
        slices = []
        for ang in range(63, -1, -1):
            c_val, s_val = trig_64[ang]
            xr, yr = rotate(x, y, c_val, s_val)
            pos = (yr + HALF) * WIN + (xr + HALF)
            assert 0 <= pos < WIN * WIN
            slices.append(f"window_flat[{pos * 6} +: 6]")
        lines.append(f"assign cand[{u}] = {{{', '.join(slices)}}};")
    lines.append("`endif")

    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


def load_image_quantized(path):
    """Baca gambar lalu siapkan seperti yang dikerjakan modul Gaussian.

    Langkah: ubah ke grayscale (0..255) -> haluskan dengan Gaussian binomial 7x7
    (kernel dibagi 4096, paper Fig. 9) -> kuantisasi ke 6 bit (buang 2 bit bawah,
    paper Section 5.2).

    Return: array numpy 2D berisi piksel 0..63, seukuran gambar asli.
    Butuh numpy dan opencv-python. Pembulatan Gaussian di sini dibuang pecahannya
    (>> 12); samakan dengan modul Gaussian temanmu kalau berbeda.
    """
    import numpy as np
    try:
        import cv2
        img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
    except ImportError:
        from PIL import Image
        img = np.asarray(Image.open(path).convert("L"), dtype=np.uint8) if os.path.exists(path) else None
    if img is None:
        raise SystemExit(f"gambar tidak bisa dibaca: {path}")
    if min(img.shape) < WIN:
        raise SystemExit(f"gambar terlalu kecil, minimal {WIN}x{WIN} piksel")

    # Kernel 7x7 = perkalian luar dari baris [1 6 15 20 15 6 1]; jumlahnya 4096.
    k1d = np.array([1, 6, 15, 20, 15, 6, 1], dtype=np.int32)
    k2d = np.outer(k1d, k1d)

    # Konvolusi: untuk tiap piksel, jumlahkan 49 tetangganya dikali bobot kernel.
    # Tepi gambar diperluas dengan mengulang piksel terluar (mode "edge").
    tinggi, lebar = img.shape
    padded = np.pad(img.astype(np.int32), 3, mode="edge")
    acc = np.zeros((tinggi, lebar), dtype=np.int32)
    for dy in range(7):
        for dx in range(7):
            acc += k2d[dy, dx] * padded[dy:dy + tinggi, dx:dx + lebar]

    halus = acc >> 12       # bagi 4096 (kembali ke rentang 0..255)
    return halus >> 2       # 8 bit -> 6 bit (0..63)


def generate_vectors(pattern, n, outdir, seed=1, image_q=None):
    """Buat n vektor tes dan tulis ke tiga file di folder outdir.

    Satu vektor tes = satu keypoint, berisi:
        - window 37x37                 -> windows.hex  (1369 baris per tes)
        - sepasang (cos, sin) acak     -> params.hex   (1 baris per tes)
        - descriptor yang benar        -> expected.hex (1 baris per tes)

    image_q = None      : window diisi angka acak 0..63.
    image_q = array 2D  : window dipotong dari gambar (hasil load_image_quantized)
                          di posisi keypoint acak.
    """
    os.makedirs(outdir, exist_ok=True)
    rng = random.Random(seed)
    pairs = sample_trig_pairs()

    with open(f"{outdir}/windows.hex", "w") as fw, \
         open(f"{outdir}/params.hex", "w") as fp, \
         open(f"{outdir}/expected.hex", "w") as fe:

        for _ in range(n):
            # a) Window. Dua sumber:
            if image_q is None:
                # Window dummy: 37x37 piksel acak 0..63.
                window = [[rng.randint(0, 63) for _ in range(WIN)] for _ in range(WIN)]
            else:
                # Window dari gambar: pilih titik pusat (keypoint) acak yang
                # jaraknya minimal 18 piksel dari tepi, lalu potong 37x37 di sekitarnya.
                tinggi, lebar = image_q.shape
                kx = rng.randint(HALF, lebar - HALF - 1)
                ky = rng.randint(HALF, tinggi - HALF - 1)
                window = image_q[ky - HALF: ky + HALF + 1,
                                 kx - HALF: kx + HALF + 1].tolist()

            # b) Sudut dummy: pilih satu pasangan (cos, sin) secara acak.
            c, s = rng.choice(pairs)

            # c) Jawaban yang benar, dihitung oleh model rBRIEF di atas.
            desc = rbrief(window, pattern, c, s)

            # d) Tulis ke file.
            # windows.hex: satu piksel per baris, urut baris demi baris (row-major).
            for row in window:
                for px in row:
                    fw.write(f"{px:02X}\n")
            # params.hex: sin di 9 bit atas, cos di 9 bit bawah -> {sin[8:0], cos[8:0]}.
            fp.write(f"{(s9(s) << 9) | s9(c):05X}\n")
            # expected.hex: descriptor 256-bit = 64 digit hex. Bit ke-i descriptor
            # adalah bit ke-i dari angka ini.
            fe.write(f"{desc:064X}\n")


# =============================================================================
# 5. PROGRAM UTAMA (jalan saat file dieksekusi langsung)
# =============================================================================
if __name__ == "__main__":
    # a) Cek bahwa titik hasil rotasi tidak pernah keluar window (harus 18).
    print("koordinat terjauh setelah rotasi:", check_range())

    # b) Kalau NAMA_GAMBAR diisi, siapkan gambarnya (Gaussian + 6 bit).
    #    Kalau None, gambar tidak dipakai dan window tes berisi angka acak.
    gambar = None
    if NAMA_GAMBAR is not None:
        # os.path.join(FOLDER_SKRIP, ...) mencari di folder file ini; kalau
        # NAMA_GAMBAR sudah berupa path lengkap, path itu yang dipakai.
        path_gambar = os.path.join(FOLDER_SKRIP, NAMA_GAMBAR)
        gambar = load_image_quantized(path_gambar)
        print(f"gambar dipakai: {path_gambar} (ukuran {gambar.shape[1]}x{gambar.shape[0]})")

    # c) Buat pola titik, lalu simpan sebagai isi ROM.
    pattern = make_pattern()
    folder_vektor = os.path.join(FOLDER_SKRIP, "../sim/vectors")
    os.makedirs(folder_vektor, exist_ok=True)
    dump_pattern_rom(pattern, os.path.join(folder_vektor, "pattern_rom.hex"))
    dump_rbrief_lut_svh(pattern, os.path.normpath(os.path.join(FOLDER_SKRIP, "../rtl/rbrief_lut.svh")))

    # d) Buat vektor tes (input + jawaban yang benar).
    n_tests = int(CFG.RBRIEF_N_TESTS)
    generate_vectors(pattern, n_tests, folder_vektor, image_q=gambar)
    sumber = "potongan gambar" if gambar is not None else "window acak"
    print(f"{n_tests} vektor tes dari {sumber} ditulis ke {folder_vektor}")

    # e) Tampilkan descriptor dari tes ke-0 (baca kembali dari expected.hex).
    with open(os.path.join(folder_vektor, "expected.hex")) as f:
        desc0 = int(f.readline(), 16)
    biner = f"{desc0:0256b}"
    print()
    print("Descriptor tes ke-0")
    print("  hex             :", f"{desc0:064X}")
    print("  jumlah bit '1'  :", bin(desc0).count("1"), "dari", N_BITS)
    print("  biner (bit ke-255 di kiri, bit ke-0 di kanan):")
    for i in range(0, N_BITS, 64):
        print("   ", biner[i:i + 64])
