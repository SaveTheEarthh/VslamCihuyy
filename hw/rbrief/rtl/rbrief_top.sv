// =============================================================================
// rbrief_top.sv : pembungkus yang menyambung trig_decoder ke rbrief
//
// Tugas modul:
//   Menerima arah keypoint dalam bentuk (kuadran, sektor) dari modul orientasi,
//   menerjemahkannya jadi cos_val dan sin_val dengan trig_decoder, lalu
//   meneruskannya ke rbrief. Kedua modul di dalamnya tidak diubah.
//
//   quadrant, sector ──► [trig_decoder] ──cos_val, sin_val──► [rbrief] ──► descriptor
//
// Port:
//   clk, rst_n, start, window_flat, busy, done, descriptor : sama seperti rbrief
//   quadrant : 0..3, dari modul orientasi
//   sector   : 0..15, dari modul orientasi
//
// Catatan:
//   - rbrief menyimpan cos_val dan sin_val saat start, jadi quadrant dan sector
//     cukup valid pada saat start.
//   - Kalau nanti ada beberapa rbrief paralel, satu trig_decoder bisa dipakai
//     bersama (modul ini cukup untuk satu rbrief).
// =============================================================================
module rbrief_top #(
    parameter PATTERN_FILE = vslam_cfg_pkg::PATTERN_FILE
) (
    input  wire                  clk,
    input  wire                  rst_n,
    input  wire                  start,
    input  wire [1369*6-1:0]     window_flat,
    input  wire [1:0]            quadrant,
    input  wire [3:0]            sector,
    output logic                 busy,
    output logic                 done,
    output logic [255:0]         descriptor
);

    // Unused parameter kept for backward compatibility; rbrief_fast embeds pattern in rbrief_lut.svh.
    rbrief_fast u_rbrief_fast (
        .clk         (clk),
        .rst_n       (rst_n),
        .start       (start),
        .window_flat (window_flat),
        .angle_idx   ({quadrant, sector}),
        .busy        (busy),
        .done        (done),
        .descriptor  (descriptor)
    );

endmodule