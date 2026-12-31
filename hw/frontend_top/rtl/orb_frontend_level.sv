// ============================================================================
// orb_frontend_level.v
// ORB front end for ONE pyramid level (VSLAM2022 Fig. 8):
//
//   in_pixel/in_valid ─► orb_window7 ─┬─► orb_fast_core ─┬─► fs_valid/fs_score
//   (IMG_W x IMG_H)                   │                  └─► orb_nms3x3 ─► kp_valid/kp_data
//                                     └─► orb_gauss7 ─────► g_valid/g_pixel
//
//  * IMG_W / IMG_H are the size of THIS level's valid-pixel raster (the number
//    of valid beats per row / rows per frame), not of the original image.
//  * g_*  : 7x7 Gaussian of the interior pixels, (W-6)x(H-6), raster order
//           (= levelN_gauss.hex)
//  * fs_* : FAST score of the interior pixels, (W-6)x(H-6), raster order
//           (= levelN_fastscore.hex)
//  * kp_* : keypoints after 3x3 NMS, {score[11:0], y[11:0], x[11:0]}, raster
//           order, image coordinates of the level (= levelN_kp.hex)
//  The three streams are independent (different latencies, no alignment).
// ============================================================================
`timescale 1ns/1ps

module orb_frontend_level #(
    parameter IMG_W = vslam_cfg_pkg::IMG_W,
    parameter IMG_H = vslam_cfg_pkg::IMG_H
)(
    input  wire         clk,
    input  wire         rst,

    input  wire         in_valid,
    input  wire [7:0]   in_pixel,
    input  wire [7:0]   thr,            // FAST threshold
    input  wire [31:0]  tile_cfg = 32'd0, // {15'd0, en, max_hi[3:0], max_lo[3:0], thr_lo[7:0]}

    output wire         g_valid,
    output wire [7:0]   g_pixel,

    output wire         fs_valid,
    output wire [11:0]  fs_score,

    output wire         kp_valid,
    output wire [35:0]  kp_data
);

    wire         win_valid;
    wire [391:0] win_data;
    wire [11:0]  win_x_unused, win_y_unused;
    wire         fs_is_hi;
    wire         nms_kp_valid;
    wire [35:0]  nms_kp_data;
    wire         nms_kp_is_hi;

    // Local per-level config registers isolate central CSR fanout from FAST comparators
    (* equivalent_register_removal = "no", max_fanout = 32 *) logic [7:0]  thr_q;
    (* equivalent_register_removal = "no", max_fanout = 32 *) logic [16:0] tile_cfg_q;
    always_ff @(posedge clk) begin
        if (rst) begin
            thr_q      <= 8'(vslam_cfg_pkg::FAST_THR);
            tile_cfg_q <= 17'd0;
        end else begin
            thr_q      <= thr;
            tile_cfg_q <= tile_cfg[16:0];
        end
    end

    orb_window7 #(.IMG_W(IMG_W), .IMG_H(IMG_H)) u_win (
        .clk(clk), .rst(rst),
        .in_valid(in_valid), .in_pixel(in_pixel),
        .win_valid(win_valid), .win_x(win_x_unused), .win_y(win_y_unused),
        .win_data(win_data)
    );

    orb_fast_core u_fast (
        .clk(clk), .rst(rst),
        .in_valid(win_valid), .win(win_data), .thr(thr_q),
        .dual_en(tile_cfg_q[16]), .thr_lo(tile_cfg_q[7:0]),
        .out_valid(fs_valid), .out_score(fs_score), .out_is_hi(fs_is_hi)
    );

    orb_nms3x3 #(
        .MAP_W(IMG_W - 2*vslam_cfg_pkg::NMS_BORDER),
        .MAP_H(IMG_H - 2*vslam_cfg_pkg::NMS_BORDER),
        .X_OFF(vslam_cfg_pkg::NMS_BORDER),
        .Y_OFF(vslam_cfg_pkg::NMS_BORDER)
    ) u_nms (
        .clk(clk), .rst(rst),
        .in_valid(fs_valid), .in_score(fs_score), .in_is_hi(fs_is_hi),
        .out_valid(nms_kp_valid), .out_kp(nms_kp_data), .out_is_hi(nms_kp_is_hi)
    );

    orb_tile_gate #(
        .IMG_W(IMG_W),
        .IMG_H(IMG_H)
    ) u_tile_gate (
        .clk(clk), .rst(rst),
        .tile_en(tile_cfg_q[16]),
        .max_hi(tile_cfg_q[15:12]),
        .max_lo(tile_cfg_q[11:8]),
        .in_valid(nms_kp_valid),
        .in_kp(nms_kp_data),
        .in_is_hi(nms_kp_is_hi),
        .out_valid(kp_valid),
        .out_kp(kp_data)
    );

    orb_gauss7 u_gauss (
        .clk(clk), .rst(rst),
        .in_valid(win_valid), .win(win_data),
        .out_valid(g_valid), .out_pixel(g_pixel)
    );

endmodule
