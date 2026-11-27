// =============================================================================
// rbrief.sv : 2-stage pipelined parallel rBRIEF (256 pairs/clock, II = 1)
//
// Tugas modul:
//   Untuk satu keypoint, hasilkan descriptor 256-bit dalam 2 clock (latency 2,
//   initiation interval II = 1) tanpa FSM 256-siklus, sehingga tidak butuh
//   window FIFO penyangga antar-keypoint.
//
// Pipeline (synchronous active-low reset rst_n):
//   Stage 1 (saat start=1) : putar 256 pasang koordinat ROM dan sample 256
//                            pasang piksel 6-bit (pix_a_s1, pix_b_s1)
//   Stage 2 (clock +1)     : bandingkan pix_a_s1 > pix_b_s1 -> descriptor + done
// =============================================================================
`default_nettype none

module rbrief #(
    // File isi ROM pola titik, dibuat oleh rbrief_python.py
    parameter PATTERN_FILE = vslam_cfg_pkg::PATTERN_FILE
) (
    input  wire                  clk,
    input  wire                  rst_n,
    input  wire                  start,
    input  wire [1369*6-1:0]     window_flat,
    input  wire signed [8:0]     cos_val,
    input  wire signed [8:0]     sin_val,
    output logic                 busy,
    output logic                 done,
    output logic [255:0]         descriptor
);

    // -------------------------------------------------------------------------
    // Konstanta
    // -------------------------------------------------------------------------
    localparam int                 BRIEF_BITS   = vslam_cfg_pkg::BRIEF_BITS;
    localparam logic [13:0]        WIN          = 14'(vslam_cfg_pkg::PATCH_WIN);
    localparam logic [5:0]         HALF         = vslam_cfg_pkg::PATCH_HALF[5:0];
    localparam int                 SCALE_BITS   = vslam_cfg_pkg::BRIEF_SCALE_BITS;
    localparam logic signed [15:0] ROUND_OFFSET = 16'sd64;

    // -------------------------------------------------------------------------
    // ROM pola titik
    // Satu baris = satu pasangan, 20 bit: {x1, y1, x2, y2}, tiap koordinat
    // 5 bit signed (-13..+13). Diisi dari file saat simulasi dimulai.
    // -------------------------------------------------------------------------
    logic [19:0] pattern_rom [0:BRIEF_BITS-1];
    initial $readmemh(PATTERN_FILE, pattern_rom);

    // Rotate 5-bit signed pattern coordinate by Q1.7 (cos, sin) and return the
    // flattened 6-bit pixel base bit offset inside window_flat (0..8208).
    function automatic logic [13:0] rot_bit_off(
        input logic [4:0]        x_u,
        input logic [4:0]        y_u,
        input logic signed [8:0] c_in,
        input logic signed [8:0] s_in
    );
        logic signed [15:0] xe, ye, ce, se;
        logic signed [15:0] xr_acc, yr_acc, xr, yr;
        logic [5:0]         kolom, baris;
        logic [13:0]        pos;
        begin
            xe     = {{11{x_u[4]}}, x_u};
            ye     = {{11{y_u[4]}}, y_u};
            ce     = {{7{c_in[8]}}, c_in};
            se     = {{7{s_in[8]}}, s_in};
            xr_acc = xe * ce - ye * se + ROUND_OFFSET;
            yr_acc = xe * se + ye * ce + ROUND_OFFSET;
            xr     = xr_acc >>> SCALE_BITS;
            yr     = yr_acc >>> SCALE_BITS;
            kolom  = xr[5:0] + HALF;
            baris  = yr[5:0] + HALF;
            pos    = {8'd0, baris} * WIN + {8'd0, kolom};
            return (pos << 2) + (pos << 1);
        end
    endfunction

    // -------------------------------------------------------------------------
    // 2-stage pipeline registers (II = 1)
    // -------------------------------------------------------------------------
    logic       v1;
    logic [5:0] pix_a_s1 [0:BRIEF_BITS-1];
    logic [5:0] pix_b_s1 [0:BRIEF_BITS-1];

    assign busy = v1;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            v1         <= 1'b0;
            done       <= 1'b0;
            descriptor <= '0;
        end else begin
            // Stage 1: rotate all 256 point pairs and sample window_flat
            v1 <= start;
            if (start) begin
                for (int i = 0; i < BRIEF_BITS; i++) begin
                    pix_a_s1[i] <= window_flat[rot_bit_off(pattern_rom[i][19:15], pattern_rom[i][14:10], cos_val, sin_val) +: 6];
                    pix_b_s1[i] <= window_flat[rot_bit_off(pattern_rom[i][9:5],   pattern_rom[i][4:0],   cos_val, sin_val) +: 6];
                end
            end

            // Stage 2: compare all 256 sampled pairs
            done <= v1;
            if (v1) begin
                for (int i = 0; i < BRIEF_BITS; i++) begin
                    descriptor[i] <= (vslam_cfg_pkg::BRIEF_CMP_LT != 0)
                                     ? (pix_a_s1[i] < pix_b_s1[i])
                                     : (pix_a_s1[i] > pix_b_s1[i]);
                end
            end
        end
    end

endmodule

`default_nettype wire