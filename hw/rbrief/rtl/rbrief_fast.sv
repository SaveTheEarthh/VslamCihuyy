// =============================================================================
// rbrief_fast.sv : Zero-multiplier 2-stage pipelined parallel rBRIEF (II = 1)
//
// Pre-computes all 64 sector rotations in rbrief_lut.svh (generated from
// vslam_cfg_pkg by hw/rbrief/model/rbrief_python.py), eliminating runtime
// trig_decoder + 512x rot_bit_off() multipliers + 512x 1369:1 variable muxes.
//   Stage 1 (start=1): sample RBRIEF_N_UPTS pre-rotated points via 64:1 mux
//   Stage 2 (v1=1)   : compare 256 (A, B) pairs -> descriptor[255:0] + done
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module rbrief_fast (
    input  wire                  clk,
    input  wire                  rst_n,
    input  wire                  start,
    input  wire [1369*6-1:0]     window_flat,
    input  wire [5:0]            angle_idx,
    output logic                 busy,
    output logic                 done,
    output logic [255:0]         descriptor
);

`define RBRIEF_LUT_PARAMS
`include "rbrief_lut.svh"
`undef RBRIEF_LUT_PARAMS

    logic                       v1;
    wire  [64*6-1:0]            cand   [0:RBRIEF_N_UPTS-1];
    logic [5:0]                 pix_s1 [0:RBRIEF_N_UPTS-1];

    assign busy = v1;

`include "rbrief_lut.svh"

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            v1         <= 1'b0;
            done       <= 1'b0;
            descriptor <= '0;
        end else begin
            v1 <= start;
            if (start) begin
                for (int u = 0; u < RBRIEF_N_UPTS; u++) begin
                    pix_s1[u] <= cand[u][({3'd0, angle_idx} * 9'd6) +: 6];
                end
            end

            done <= v1;
            if (v1) begin
                for (int i = 0; i < 256; i++) begin : g_cmp
                    if (vslam_cfg_pkg::BRIEF_CMP_LT != 0)
                        descriptor[i] <= (pix_s1[RBRIEF_PAIR_A[i*9 +: 9]] < pix_s1[RBRIEF_PAIR_B[i*9 +: 9]]);
                    else
                        descriptor[i] <= (pix_s1[RBRIEF_PAIR_A[i*9 +: 9]] > pix_s1[RBRIEF_PAIR_B[i*9 +: 9]]);
                end
            end
        end
    end

endmodule

`default_nettype wire
