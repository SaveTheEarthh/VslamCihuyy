// ============================================================================
// orb_tile_gate.sv
// Streaming 32x32 per-tile dual-threshold keypoint quota gate.
//
// Exploits strict raster order from orb_nms3x3: stores only ONE tile-row of
// counters (hi_cnt[tx], lo_cnt[tx]) and an 8-bit running-max score tracker
// (lo_best[tx]), clearing them whenever y[11:5] advances. Border keypoints
// outside [BORDER, IMG_W-1-BORDER] / [BORDER, IMG_H-1-BORDER] are ignored
// before counting when tile_en==1 so border tiles do not waste quota on
// points orient_top will discard.
//
// Admission rule (tile_en == 1):
//   * Effective high cap: eff_max_hi = (max_hi == 0) ? HI_LENIENT_CAP : max_hi
//     (lenient default 32/tile prevents raster top-row eviction while bounding
//     extreme-texture URAM bursts; max_hi=1..15 preserves explicit hard cap).
//   * High-threshold (is_hi == 1): admit while hi_cnt[tx] < eff_max_hi
//   * Low-threshold  (is_hi == 0): admit while hi_cnt[tx] < max_lo &&
//                                  (lo_cnt[tx] < max_lo ||
//                                   (sc8 > lo_best[tx] && lo_cnt[tx] < 2*max_lo))
// Bypass rule (tile_en == 0):
//   * Passes in_valid / in_kp untouched (registered, 1-cycle latency).
//
// Synchronous active-high reset (`rst`).
// ============================================================================
`timescale 1ns/1ps
`default_nettype none

module orb_tile_gate #(
    parameter int IMG_W          = vslam_cfg_pkg::IMG_W,
    parameter int IMG_H          = vslam_cfg_pkg::IMG_H,
    parameter int BORDER         = vslam_cfg_pkg::NMS_BORDER + vslam_cfg_pkg::PATCH_HALF,
    parameter int HI_LENIENT_CAP = 32
)(
    input  wire         clk,
    input  wire         rst,

    input  wire         tile_en,
    input  wire [3:0]   max_hi,
    input  wire [3:0]   max_lo,

    input  wire         in_valid,
    input  wire [35:0]  in_kp,      // {score[11:0], y[11:0], x[11:0]}
    input  wire         in_is_hi,

    output logic        out_valid,
    output logic [35:0] out_kp
);

    localparam int N_TILES_X = (IMG_W + 31) / 32;
    localparam int TX_W      = (N_TILES_X > 1) ? $clog2(N_TILES_X) : 1;
    localparam int MAX_X     = (IMG_W > BORDER) ? (IMG_W - 1 - BORDER) : 0;
    localparam int MAX_Y     = (IMG_H > BORDER) ? (IMG_H - 1 - BORDER) : 0;

    wire [11:0]     kp_x = in_kp[11:0];
    wire [11:0]     kp_y = in_kp[23:12];
    wire [7:0]      sc8  = in_kp[35:28];
    wire [6:0]      ty   = kp_y[11:5];
    wire [TX_W-1:0] tx   = kp_x[5 +: TX_W];

    wire border_ok = (kp_x >= 12'(BORDER)) && (kp_x <= 12'(MAX_X)) &&
                     (kp_y >= 12'(BORDER)) && (kp_y <= 12'(MAX_Y));

    logic [6:0] cur_ty;
    logic [5:0] hi_cnt  [0:N_TILES_X-1];
    logic [4:0] lo_cnt  [0:N_TILES_X-1];
    logic [7:0] lo_best [0:N_TILES_X-1];

    wire [5:0] eff_max_hi  = (max_hi == 4'd0) ? 6'(HI_LENIENT_CAP) : {2'd0, max_hi};
    wire [4:0] lo_cap_ext  = {max_lo, 1'b0};
    wire       new_row     = (ty != cur_ty);
    wire [5:0] cur_hi      = new_row ? 6'd0 : hi_cnt[tx];
    wire [4:0] cur_lo      = new_row ? 5'd0 : lo_cnt[tx];
    wire [7:0] cur_lo_best = new_row ? 8'd0 : lo_best[tx];
    wire       admit_hi    =  in_is_hi && (cur_hi < eff_max_hi);
    wire       admit_lo    = !in_is_hi && (cur_hi < {2'd0, max_lo}) &&
                             ((cur_lo < {1'b0, max_lo}) ||
                              ((sc8 > cur_lo_best) && (cur_lo < lo_cap_ext)));
    wire       admit       = tile_en ? (in_valid && border_ok && (admit_hi || admit_lo)) : in_valid;

    always_ff @(posedge clk) begin
        if (rst) begin
            out_valid <= 1'b0;
            out_kp    <= 36'd0;
            cur_ty    <= 7'd0;
            for (int i = 0; i < N_TILES_X; i++) begin
                hi_cnt[i]  <= 6'd0;
                lo_cnt[i]  <= 5'd0;
                lo_best[i] <= 8'd0;
            end
        end else begin
            out_valid <= admit;
            if (admit) begin
                out_kp <= in_kp;
            end

            if (tile_en && in_valid && border_ok) begin
                if (new_row) begin
                    cur_ty <= ty;
                    for (int i = 0; i < N_TILES_X; i++) begin
                        if (i == int'(tx)) begin
                            hi_cnt[i]  <= admit_hi ? 6'd1 : 6'd0;
                            lo_cnt[i]  <= admit_lo ? 5'd1 : 5'd0;
                            lo_best[i] <= admit_lo ? sc8  : 8'd0;
                        end else begin
                            hi_cnt[i]  <= 6'd0;
                            lo_cnt[i]  <= 5'd0;
                            lo_best[i] <= 8'd0;
                        end
                    end
                end else begin
                    if (admit_hi) begin
                        hi_cnt[tx] <= cur_hi + 6'd1;
                    end else if (admit_lo) begin
                        lo_cnt[tx] <= cur_lo + 5'd1;
                        if (sc8 > cur_lo_best) lo_best[tx] <= sc8;
                    end
                end
            end
        end
    end

endmodule

`default_nettype wire
