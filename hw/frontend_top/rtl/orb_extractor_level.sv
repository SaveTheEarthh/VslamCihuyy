// ============================================================================
// orb_extractor_level.sv
// Full single-level ORB feature extractor integrating:
//   1. orb_frontend_level : 7x7 window + FAST-16 + 3x3 NMS + 7x7 Gaussian
//   2. orient_top         : 37x37 intensity-centroid orientation (64 sectors)
//   3. orient_linebuf     : 37x37x6-bit quantized Gaussian window delay-aligned
//                           with orient_top output (SRL-friendly shift delay)
//   4. rbrief_top         : 2-stage pipelined parallel rBRIEF (II = 1, 2 clk)
//                           reading directly from win37_cols (no patch FIFO)
//
// Latency / coordination:
//   * orb_frontend_level produces Gaussian pixels (G_W = IMG_W-6, G_H = IMG_H-6)
//     and NMS keypoints in full-level coords (offset by +3 from Gaussian coords).
//   * Coordinates are translated by (-3,-3) into Gaussian coords for orient_top,
//     then translated back (+3,+3) at feature output.
//   * orient_top latency (16 clks) matches orient_linebuf (2) + dly_col (13)
//     + win37_cols shift (1), so win37_cols holds the exact 37x37 patch when
//     ori_out_valid fires. rbrief_top runs at II = 1 (2 clks) with parallel
//     2-stage metadata alignment, eliminating the patch window FIFO completely.
//
// Synchronous active-high reset (`rst`), inverted internally for rst_n modules.
// ============================================================================
`timescale 1ns/1ps
`default_nettype none

module orb_extractor_level #(
    parameter int IMG_W           = vslam_cfg_pkg::IMG_W,
    parameter int IMG_H           = vslam_cfg_pkg::IMG_H,
    parameter int N_SECT          = vslam_cfg_pkg::N_SECT,
    parameter int KP_FIFO_AW      = vslam_cfg_pkg::KP_FIFO_AW,
    parameter     PATTERN_FILE    = vslam_cfg_pkg::PATTERN_FILE,
    parameter int EXTERNAL_RBRIEF = 0
)(
    input  wire         clk,
    input  wire         rst,

    // Level pixel stream (Q8.0 unsigned) + FAST threshold (Q8.0 unsigned)
    input  wire         in_valid,
    input  wire [7:0]   in_pixel,
    input  wire [7:0]   thr,
    input  wire [31:0]  tile_cfg = 32'd0,

    // Intermediate frontend streams (Q8.0 Gauss, Q12.0 FAST score, 36-bit NMS kp)
    output wire         g_valid,
    output wire [7:0]   g_pixel,
    output wire         fs_valid,
    output wire [11:0]  fs_score,
    output wire         kp_valid,
    output wire [35:0]  kp_data,

    // Intermediate orientation outputs (level coordinates, Q12.0 unsigned)
    output wire         ori_valid,
    output wire [11:0]  ori_x,
    output wire [11:0]  ori_y,
    output wire [11:0]  ori_score,
    output wire [1:0]   ori_quad,
    output wire [3:0]   ori_sector,
    output wire [vslam_cfg_pkg::PATCH_WIN * vslam_cfg_pkg::PATCH_WIN * vslam_cfg_pkg::BRIEF_PIX_W - 1 : 0] ori_win_flat,

    // Final ORB feature output (level coordinates Q12.0, 256-bit descriptor)
    output logic        feat_valid,
    output logic [11:0] feat_x,
    output logic [11:0] feat_y,
    output logic [11:0] feat_score,
    output logic [1:0]  feat_quad,
    output logic [3:0]  feat_sector,
    output logic [255:0] feat_desc,
    output wire         busy,
    output logic        kp_ovf
);

    localparam int G_W      = IMG_W - 6;
    localparam int G_H      = IMG_H - 6;
    localparam int GCW      = $clog2(G_W);
    localparam int GRW      = $clog2(G_H);
    localparam int SEC_W    = $clog2(N_SECT / 4);
    localparam int COL_BITS = vslam_cfg_pkg::PATCH_WIN * vslam_cfg_pkg::BRIEF_PIX_W; // 222 bits per 37-px column
    localparam int WIN_BITS = vslam_cfg_pkg::PATCH_WIN * COL_BITS;                   // 8214 bits per 37x37x6-bit window

    logic rst_n;
    assign rst_n = ~rst;

    // ------------------------------------------------------------------------
    // 1. Frontend stage: 7x7 window, FAST-16, 3x3 NMS, 7x7 Gaussian
    // ------------------------------------------------------------------------
    orb_frontend_level #(
        .IMG_W (IMG_W),
        .IMG_H (IMG_H)
    ) u_fe (
        .clk      (clk),
        .rst      (rst),
        .in_valid (in_valid),
        .in_pixel (in_pixel),
        .thr      (thr),
        .tile_cfg (tile_cfg),
        .g_valid  (g_valid),
        .g_pixel  (g_pixel),
        .fs_valid (fs_valid),
        .fs_score (fs_score),
        .kp_valid (kp_valid),
        .kp_data  (kp_data)
    );

    // ------------------------------------------------------------------------
    // 2. Gaussian raster coordinate & SOF generator (G_W x G_H)
    // ------------------------------------------------------------------------
    logic [GCW-1:0] g_col;
    logic [GRW-1:0] g_row;
    logic           g_sof;

    always_ff @(posedge clk) begin
        if (rst) begin
            g_col <= '0;
            g_row <= '0;
        end else if (g_valid) begin
            if (g_col == GCW'(G_W - 1)) begin
                g_col <= '0;
                g_row <= (g_row == GRW'(G_H - 1)) ? '0 : (g_row + 1'b1);
            end else begin
                g_col <= g_col + 1'b1;
            end
        end
    end

    assign g_sof = g_valid && (g_col == '0) && (g_row == '0);

    // ------------------------------------------------------------------------
    // 3. Keypoint coordinate translation (level -> Gaussian) & orient_top
    // ------------------------------------------------------------------------
    logic [11:0]    kp_raw_x, kp_raw_y, kp_raw_score;
    logic [11:0]    kp_gx_full, kp_gy_full;
    logic [GCW-1:0] kp_gx;
    logic [GRW-1:0] kp_gy;

    assign kp_raw_x     = kp_data[11:0];
    assign kp_raw_y     = kp_data[23:12];
    assign kp_raw_score = kp_data[35:24];
    assign kp_gx_full   = kp_raw_x - 12'd3;
    assign kp_gy_full   = kp_raw_y - 12'd3;
    assign kp_gx        = kp_gx_full[GCW-1:0];
    assign kp_gy        = kp_gy_full[GRW-1:0];

    logic             ori_out_valid;
    logic [GCW-1:0]   ori_gx;
    logic [GRW-1:0]   ori_gy;
    logic [1:0]       ori_out_quad;
    logic [SEC_W-1:0] ori_out_sector;
    logic [11:0]      ori_out_score;
    logic             ori_kp_push, ori_kp_pop, ori_kp_drop;
    logic             ori_lb_valid;
    logic [37*8-1:0]  ori_lb_data;

    orient_top #(
        .PIX_W  (8),
        .IMG_W  (G_W),
        .IMG_H  (G_H),
        .N_SECT (N_SECT),
        .KP_AW  (KP_FIFO_AW),
        .AUX_W  (12)
    ) u_orient (
        .clk            (clk),
        .rst_n          (rst_n),
        .pix_valid      (g_valid),
        .pix_sof        (g_sof),
        .pix_data       (g_pixel),
        .kp_in_valid    (kp_valid && (kp_raw_x >= 12'd3) && (kp_raw_y >= 12'd3)),
        .kp_in_x        (kp_gx),
        .kp_in_y        (kp_gy),
        .kp_in_aux      (kp_raw_score),
        .kp_in_ready    (),
        .kp_flush       (1'b0),
        .out_valid      (ori_out_valid),
        .out_x          (ori_gx),
        .out_y          (ori_gy),
        .out_quad       (ori_out_quad),
        .out_sector     (ori_out_sector),
        .out_aux        (ori_out_score),
        .kp_push_o      (ori_kp_push),
        .kp_pop_o       (ori_kp_pop),
        .kp_drop_o      (ori_kp_drop),
        .lb_col_valid_o (ori_lb_valid),
        .lb_col_data_o  (ori_lb_data)
    );

    always_ff @(posedge clk) begin
        if (rst) begin
            kp_ovf <= 1'b0;
        end else if (ori_kp_drop) begin
            kp_ovf <= 1'b1;
        end
    end

    assign ori_valid  = ori_out_valid;
    assign ori_x      = {{(12-GCW){1'b0}}, ori_gx} + 12'd3;
    assign ori_y      = {{(12-GRW){1'b0}}, ori_gy} + 12'd3;
    assign ori_score  = ori_out_score;
    assign ori_quad   = ori_out_quad;
    assign ori_sector = 4'(ori_out_sector);

    // ------------------------------------------------------------------------
    // 4. Shared 37x37x6-bit window buffer aligned with orient_top output
    //    Reuses u_orient's 37-row orient_linebuf (2 clk, top 6 bits per pixel)
    //    -> 13-clk SRL delay -> 37-col SR = 16 clocks total (no duplicate BRAM).
    // ------------------------------------------------------------------------
    logic                lb6_valid;
    logic [COL_BITS-1:0] lb6_col;

    assign lb6_valid = ori_lb_valid;
    always_comb begin
        for (int r = 0; r < 37; r++) begin
            lb6_col[r*6 +: 6] = ori_lb_data[r*8 + 2 +: 6]; // Quantize Q8.0 -> Q6.0
        end
    end

    // Split validity from data shift chain so dly_col infers SRL16E instead of FFs
    logic [12:0]         dly_v;
    logic [COL_BITS-1:0] dly_col [0:12];

    always_ff @(posedge clk) begin
        if (rst) dly_v <= '0;
        else     dly_v <= {dly_v[11:0], lb6_valid};
    end

    always_ff @(posedge clk) begin
        dly_col[0] <= lb6_col;
        for (int i = 1; i < 13; i++) begin
            dly_col[i] <= dly_col[i-1];
        end
    end

    // Unreset data window SR (valid pixels fill all 37 cols long before first ori_out_valid)
    logic [COL_BITS-1:0] win37_cols [0:36];
    always_ff @(posedge clk) begin
        if (dly_v[12]) begin
            for (int c = 0; c < 36; c++) win37_cols[c] <= win37_cols[c+1];
            win37_cols[36] <= dly_col[12];
        end
    end

    // Zero-FF combinational transpose: column-major (col c, row r) -> row-major (r*37 + c)
    logic [WIN_BITS-1:0] win_rowmajor_bus;
    genvar gr, gc;
    generate
        for (gr = 0; gr < 37; gr++) begin : g_win_row
            for (gc = 0; gc < 37; gc++) begin : g_win_col
                assign win_rowmajor_bus[(gr*37 + gc)*6 +: 6] = win37_cols[gc][gr*6 +: 6];
            end
        end
    endgenerate
    assign ori_win_flat = win_rowmajor_bus;

    // ------------------------------------------------------------------------
    // 5. Optional internal rbrief_top (EXTERNAL_RBRIEF=0) vs shared top-level rBRIEF
    // ------------------------------------------------------------------------
    logic [23:0] in_flight_sr;
    always_ff @(posedge clk) begin
        if (rst) in_flight_sr <= '0;
        else     in_flight_sr <= {in_flight_sr[22:0], in_valid};
    end

    generate
        if (EXTERNAL_RBRIEF == 0) begin : g_local_rbrief
            logic         rbrief_busy;
            logic         rbrief_done;
            logic [255:0] rbrief_desc;

            rbrief_top #(
                .PATTERN_FILE (PATTERN_FILE)
            ) u_rbrief (
                .clk         (clk),
                .rst_n       (rst_n),
                .start       (ori_out_valid),
                .window_flat (win_rowmajor_bus),
                .quadrant    (ori_out_quad),
                .sector      (4'(ori_out_sector)),
                .busy        (rbrief_busy),
                .done        (rbrief_done),
                .descriptor  (rbrief_desc)
            );

            logic [11:0] m1_x, m1_y, m1_score;
            logic [1:0]  m1_quad;
            logic [3:0]  m1_sector;
            logic [11:0] m2_x, m2_y, m2_score;
            logic [1:0]  m2_quad;
            logic [3:0]  m2_sector;

            always_ff @(posedge clk) begin
                if (rst) begin
                    m1_x      <= '0;
                    m1_y      <= '0;
                    m1_score  <= '0;
                    m1_quad   <= '0;
                    m1_sector <= '0;
                    m2_x      <= '0;
                    m2_y      <= '0;
                    m2_score  <= '0;
                    m2_quad   <= '0;
                    m2_sector <= '0;
                end else begin
                    if (ori_out_valid) begin
                        m1_x      <= ori_x;
                        m1_y      <= ori_y;
                        m1_score  <= ori_score;
                        m1_quad   <= ori_out_quad;
                        m1_sector <= 4'(ori_out_sector);
                    end
                    m2_x      <= m1_x;
                    m2_y      <= m1_y;
                    m2_score  <= m1_score;
                    m2_quad   <= m1_quad;
                    m2_sector <= m1_sector;
                end
            end

            assign feat_valid  = rbrief_done;
            assign feat_x      = m2_x;
            assign feat_y      = m2_y;
            assign feat_score  = m2_score;
            assign feat_quad   = m2_quad;
            assign feat_sector = m2_sector;
            assign feat_desc   = rbrief_desc;
            assign busy        = in_valid || (|in_flight_sr) || ori_out_valid || rbrief_busy || rbrief_done;
        end else begin : g_ext_rbrief
            assign feat_valid  = 1'b0;
            assign feat_x      = '0;
            assign feat_y      = '0;
            assign feat_score  = '0;
            assign feat_quad   = '0;
            assign feat_sector = '0;
            assign feat_desc   = '0;
            assign busy        = in_valid || (|in_flight_sr) || ori_out_valid;
        end
    endgenerate

endmodule

`default_nettype wire
