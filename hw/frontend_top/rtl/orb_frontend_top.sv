// ============================================================================
// orb_frontend_top.sv
// Integrated ORB front-end top level:
//   * 4-level image pyramid (L0 = input stream, L1..L3 = cascaded 1.2x scalers)
//   * Per-level ORB extractor (ENABLE_EXTRACTOR=1):
//       orb_window7 + orb_fast_core + orb_nms3x3 + orb_gauss7
//       -> orient_top (64-sector intensity centroid) + 37x37x6-bit window buffer
//       -> rbrief_top (trig_decoder + 256-bit descriptor)
//   * Multi-level round-robin arbiter (L0..L3) producing a unified feature
//     stream (`feat_*`) for downstream Matcher / Record Writer.
//
// Setting ENABLE_EXTRACTOR=0 builds only the pyramid + FAST + NMS + Gaussian
// datapath (for fast standalone frontend verification).
//
// Synchronous active-high reset (`rst`).
// ============================================================================
`timescale 1ns/1ps
`default_nettype none

module orb_frontend_top #(
    parameter int IMG_W            = vslam_cfg_pkg::IMG_W,
    parameter int IMG_H            = vslam_cfg_pkg::IMG_H,
    parameter int ROUND            = vslam_cfg_pkg::PYR_ROUND,
    parameter int ENABLE_EXTRACTOR = vslam_cfg_pkg::ENABLE_EXTRACTOR,
    parameter int N_SECT           = vslam_cfg_pkg::N_SECT,
    parameter int KP_FIFO_AW       = vslam_cfg_pkg::KP_FIFO_AW,
    parameter int OUT_FIFO_AW      = vslam_cfg_pkg::OUT_FIFO_AW,
    parameter     PATTERN_FILE     = vslam_cfg_pkg::PATTERN_FILE
)(
    input  wire         clk,
    input  wire         rst,

    input  wire         in_valid,
    input  wire [7:0]   in_pixel,      // Q8.0 unsigned grayscale input
    input  wire [7:0]   thr,           // Q8.0 unsigned FAST threshold
    input  wire [31:0]  tile_cfg = 32'd0, // {15'd0, en, max_hi[3:0], max_lo[3:0], thr_lo[7:0]}

    // Level 0 intermediate streams
    output wire         l0_g_valid,   output wire [7:0]   l0_g_pixel,
    output wire         l0_fs_valid,  output wire [11:0]  l0_fs_score,
    output wire         l0_kp_valid,  output wire [35:0]  l0_kp_data,
    // Level 1 intermediate streams
    output wire         l1_g_valid,   output wire [7:0]   l1_g_pixel,
    output wire         l1_fs_valid,  output wire [11:0]  l1_fs_score,
    output wire         l1_kp_valid,  output wire [35:0]  l1_kp_data,
    // Level 2 intermediate streams
    output wire         l2_g_valid,   output wire [7:0]   l2_g_pixel,
    output wire         l2_fs_valid,  output wire [11:0]  l2_fs_score,
    output wire         l2_kp_valid,  output wire [35:0]  l2_kp_data,
    // Level 3 intermediate streams
    output wire         l3_g_valid,   output wire [7:0]   l3_g_pixel,
    output wire         l3_fs_valid,  output wire [11:0]  l3_fs_score,
    output wire         l3_kp_valid,  output wire [35:0]  l3_kp_data,

    // Per-level extracted features (level coordinates, angle bin, 256-bit descriptor)
    output wire         l0_feat_valid,
    output wire [11:0]  l0_feat_x,
    output wire [11:0]  l0_feat_y,
    output wire [11:0]  l0_feat_score,
    output wire [1:0]   l0_feat_quad,
    output wire [3:0]   l0_feat_sector,
    output wire [255:0] l0_feat_desc,

    output wire         l1_feat_valid,
    output wire [11:0]  l1_feat_x,
    output wire [11:0]  l1_feat_y,
    output wire [11:0]  l1_feat_score,
    output wire [1:0]   l1_feat_quad,
    output wire [3:0]   l1_feat_sector,
    output wire [255:0] l1_feat_desc,

    output wire         l2_feat_valid,
    output wire [11:0]  l2_feat_x,
    output wire [11:0]  l2_feat_y,
    output wire [11:0]  l2_feat_score,
    output wire [1:0]   l2_feat_quad,
    output wire [3:0]   l2_feat_sector,
    output wire [255:0] l2_feat_desc,

    output wire         l3_feat_valid,
    output wire [11:0]  l3_feat_x,
    output wire [11:0]  l3_feat_y,
    output wire [11:0]  l3_feat_score,
    output wire [1:0]   l3_feat_quad,
    output wire [3:0]   l3_feat_sector,
    output wire [255:0] l3_feat_desc,

    // Unified arbitrated feature stream (to Matcher / Record Writer)
    output logic         feat_valid,
    output logic [1:0]   feat_level,
    output logic [11:0]  feat_x,
    output logic [11:0]  feat_y,
    output logic [11:0]  feat_score,
    output logic [1:0]   feat_quad,
    output logic [3:0]   feat_sector,
    output logic [255:0] feat_desc,
    output logic         busy,
    output logic [3:0]   kp_ovf,
    output logic [3:0]   arb_ovf
);

    // Same size rule as orb_image_pyramid
    function integer osz;
        input integer n;
        integer m;
        begin
            m   = n - 1;
            osz = m - (m / 6);
        end
    endfunction

    localparam int W1 = osz(IMG_W);
    localparam int H1 = osz(IMG_H);
    localparam int W2 = osz(W1);
    localparam int H2 = osz(H1);
    localparam int W3 = osz(W2);
    localparam int H3 = osz(H2);
    localparam int WIN_BITS = vslam_cfg_pkg::PATCH_WIN * vslam_cfg_pkg::PATCH_WIN * vslam_cfg_pkg::BRIEF_PIX_W; // 8214 bits
    localparam int META_W   = 12 + 12 + 12 + 2 + 4; // {score[11:0], y[11:0], x[11:0], quad[1:0], sector[3:0]}
    // BRAM-neutral kp_fifo rebalance (at default KP_FIFO_AW=10 -> 2+1+0.5+0.5 = 4 BRAM36)
    localparam int KP_AW_L0 = KP_FIFO_AW + 1;
    localparam int KP_AW_L1 = KP_FIFO_AW;
    localparam int KP_AW_L2 = (KP_FIFO_AW > 2) ? (KP_FIFO_AW - 1) : KP_FIFO_AW;
    localparam int KP_AW_L3 = (KP_FIFO_AW > 2) ? (KP_FIFO_AW - 1) : KP_FIFO_AW;

    // ---- Image pyramid -----------------------------------------------------
    wire       p1_valid, p2_valid, p3_valid;
    wire [7:0] p1_pixel, p2_pixel, p3_pixel;

    orb_image_pyramid #(
        .IMG_W (IMG_W),
        .IMG_H (IMG_H),
        .ROUND (ROUND)
    ) u_pyr (
        .clk       (clk),
        .rst       (rst),
        .in_valid  (in_valid),
        .in_pixel  (in_pixel),
        .l1_valid  (p1_valid), .l1_pixel (p1_pixel), .l1_acc (), .l1_eol (), .l1_eof (),
        .l2_valid  (p2_valid), .l2_pixel (p2_pixel), .l2_acc (), .l2_eol (), .l2_eof (),
        .l3_valid  (p3_valid), .l3_pixel (p3_pixel), .l3_acc (), .l3_eol (), .l3_eof ()
    );

    // ---- Per-level processing ----------------------------------------------
    generate
        if (ENABLE_EXTRACTOR != 0) begin : g_full_extractor
            logic [3:0]          lvl_ovalid;
            logic [3:0]          lvl_busy;
            logic [3:0]          lvl_kp_ovf;
            logic [11:0]         lvl_ox      [0:3];
            logic [11:0]         lvl_oy      [0:3];
            logic [11:0]         lvl_oscore  [0:3];
            logic [1:0]          lvl_oquad   [0:3];
            logic [3:0]          lvl_osector [0:3];
            logic [WIN_BITS-1:0] lvl_owin    [0:3];

            orb_extractor_level #(
                .IMG_W           (IMG_W),
                .IMG_H           (IMG_H),
                .N_SECT          (N_SECT),
                .KP_FIFO_AW      (KP_AW_L0),
                .PATTERN_FILE    (PATTERN_FILE),
                .EXTERNAL_RBRIEF (1)
            ) u_ext0 (
                .clk          (clk),
                .rst          (rst),
                .in_valid     (in_valid),
                .in_pixel     (in_pixel),
                .thr          (thr),
                .tile_cfg     (tile_cfg),
                .g_valid      (l0_g_valid),   .g_pixel    (l0_g_pixel),
                .fs_valid     (l0_fs_valid),  .fs_score   (l0_fs_score),
                .kp_valid     (l0_kp_valid),  .kp_data    (l0_kp_data),
                .ori_valid    (lvl_ovalid[0]),
                .ori_x        (lvl_ox[0]),
                .ori_y        (lvl_oy[0]),
                .ori_score    (lvl_oscore[0]),
                .ori_quad     (lvl_oquad[0]),
                .ori_sector   (lvl_osector[0]),
                .ori_win_flat (lvl_owin[0]),
                .feat_valid   (), .feat_x (), .feat_y (), .feat_score (),
                .feat_quad    (), .feat_sector (), .feat_desc (),
                .busy         (lvl_busy[0]),
                .kp_ovf       (lvl_kp_ovf[0])
            );

            orb_extractor_level #(
                .IMG_W           (W1),
                .IMG_H           (H1),
                .N_SECT          (N_SECT),
                .KP_FIFO_AW      (KP_AW_L1),
                .PATTERN_FILE    (PATTERN_FILE),
                .EXTERNAL_RBRIEF (1)
            ) u_ext1 (
                .clk          (clk),
                .rst          (rst),
                .in_valid     (p1_valid),
                .in_pixel     (p1_pixel),
                .thr          (thr),
                .tile_cfg     (tile_cfg),
                .g_valid      (l1_g_valid),   .g_pixel    (l1_g_pixel),
                .fs_valid     (l1_fs_valid),  .fs_score   (l1_fs_score),
                .kp_valid     (l1_kp_valid),  .kp_data    (l1_kp_data),
                .ori_valid    (lvl_ovalid[1]),
                .ori_x        (lvl_ox[1]),
                .ori_y        (lvl_oy[1]),
                .ori_score    (lvl_oscore[1]),
                .ori_quad     (lvl_oquad[1]),
                .ori_sector   (lvl_osector[1]),
                .ori_win_flat (lvl_owin[1]),
                .feat_valid   (), .feat_x (), .feat_y (), .feat_score (),
                .feat_quad    (), .feat_sector (), .feat_desc (),
                .busy         (lvl_busy[1]),
                .kp_ovf       (lvl_kp_ovf[1])
            );

            orb_extractor_level #(
                .IMG_W           (W2),
                .IMG_H           (H2),
                .N_SECT          (N_SECT),
                .KP_FIFO_AW      (KP_AW_L2),
                .PATTERN_FILE    (PATTERN_FILE),
                .EXTERNAL_RBRIEF (1)
            ) u_ext2 (
                .clk          (clk),
                .rst          (rst),
                .in_valid     (p2_valid),
                .in_pixel     (p2_pixel),
                .thr          (thr),
                .tile_cfg     (tile_cfg),
                .g_valid      (l2_g_valid),   .g_pixel    (l2_g_pixel),
                .fs_valid     (l2_fs_valid),  .fs_score   (l2_fs_score),
                .kp_valid     (l2_kp_valid),  .kp_data    (l2_kp_data),
                .ori_valid    (lvl_ovalid[2]),
                .ori_x        (lvl_ox[2]),
                .ori_y        (lvl_oy[2]),
                .ori_score    (lvl_oscore[2]),
                .ori_quad     (lvl_oquad[2]),
                .ori_sector   (lvl_osector[2]),
                .ori_win_flat (lvl_owin[2]),
                .feat_valid   (), .feat_x (), .feat_y (), .feat_score (),
                .feat_quad    (), .feat_sector (), .feat_desc (),
                .busy         (lvl_busy[2]),
                .kp_ovf       (lvl_kp_ovf[2])
            );

            orb_extractor_level #(
                .IMG_W           (W3),
                .IMG_H           (H3),
                .N_SECT          (N_SECT),
                .KP_FIFO_AW      (KP_AW_L3),
                .PATTERN_FILE    (PATTERN_FILE),
                .EXTERNAL_RBRIEF (1)
            ) u_ext3 (
                .clk          (clk),
                .rst          (rst),
                .in_valid     (p3_valid),
                .in_pixel     (p3_pixel),
                .thr          (thr),
                .tile_cfg     (tile_cfg),
                .g_valid      (l3_g_valid),   .g_pixel    (l3_g_pixel),
                .fs_valid     (l3_fs_valid),  .fs_score   (l3_fs_score),
                .kp_valid     (l3_kp_valid),  .kp_data    (l3_kp_data),
                .ori_valid    (lvl_ovalid[3]),
                .ori_x        (lvl_ox[3]),
                .ori_y        (lvl_oy[3]),
                .ori_score    (lvl_oscore[3]),
                .ori_quad     (lvl_oquad[3]),
                .ori_sector   (lvl_osector[3]),
                .ori_win_flat (lvl_owin[3]),
                .feat_valid   (), .feat_x (), .feat_y (), .feat_score (),
                .feat_quad    (), .feat_sector (), .feat_desc (),
                .busy         (lvl_busy[3]),
                .kp_ovf       (lvl_kp_ovf[3])
            );

            assign kp_ovf = lvl_kp_ovf;

            // ---- 2-deep non-shifting CE ring FIFOs (4 levels) -> fullness-first aged RR -> 1x shared rbrief_fast ----
            logic [META_W-1:0]                   lvl_ometa [0:3];
            logic [1:0]                          q_cnt     [0:3];
            logic [3:0]                          q_rptr, q_wptr, aged, h_ovf;
            (* max_fanout = 256 *) logic [3:0]   grant;
            logic [3:0]                          q_req, q_full;
            logic [1:0]                          rr_ptr, sel_lvl;
            logic [META_W-1:0]                   head_meta [0:3];
            logic [WIN_BITS-1:0]                 head_win  [0:3];

            for (genvar m = 0; m < 4; m++) begin : g_meta_pack
                assign lvl_ometa[m] = {lvl_oscore[m], lvl_oy[m], lvl_ox[m], lvl_oquad[m], lvl_osector[m]};
                assign q_req[m]     = (q_cnt[m] != 2'd0);
                assign q_full[m]    = (q_cnt[m] == 2'd2);
            end

            (* max_fanout = 256 *) wire any_req  = |q_req;
            wire [3:0]                  aged_req = q_req & aged;

            always_comb begin
                grant   = 4'b0000;
                sel_lvl = rr_ptr;
                if (|q_full) begin
                    // Full 2-deep rings are drained first (L0->L1->L2->L3 tie-break) so
                    // back-to-back 2-cycle NMS bursts never trigger arb_ovf.
                    if      (q_full[0]) begin grant = 4'b0001; sel_lvl = 2'd0; end
                    else if (q_full[1]) begin grant = 4'b0010; sel_lvl = 2'd1; end
                    else if (q_full[2]) begin grant = 4'b0100; sel_lvl = 2'd2; end
                    else                begin grant = 4'b1000; sel_lvl = 2'd3; end
                end else if (|aged_req) begin
                    if      (aged_req[0]) begin grant = 4'b0001; sel_lvl = 2'd0; end
                    else if (aged_req[1]) begin grant = 4'b0010; sel_lvl = 2'd1; end
                    else if (aged_req[2]) begin grant = 4'b0100; sel_lvl = 2'd2; end
                    else                  begin grant = 4'b1000; sel_lvl = 2'd3; end
                end else begin
                    case (rr_ptr)
                        2'd0: begin
                            if      (q_req[0]) begin grant = 4'b0001; sel_lvl = 2'd0; end
                            else if (q_req[1]) begin grant = 4'b0010; sel_lvl = 2'd1; end
                            else if (q_req[2]) begin grant = 4'b0100; sel_lvl = 2'd2; end
                            else if (q_req[3]) begin grant = 4'b1000; sel_lvl = 2'd3; end
                        end
                        2'd1: begin
                            if      (q_req[1]) begin grant = 4'b0010; sel_lvl = 2'd1; end
                            else if (q_req[2]) begin grant = 4'b0100; sel_lvl = 2'd2; end
                            else if (q_req[3]) begin grant = 4'b1000; sel_lvl = 2'd3; end
                            else if (q_req[0]) begin grant = 4'b0001; sel_lvl = 2'd0; end
                        end
                        2'd2: begin
                            if      (q_req[2]) begin grant = 4'b0100; sel_lvl = 2'd2; end
                            else if (q_req[3]) begin grant = 4'b1000; sel_lvl = 2'd3; end
                            else if (q_req[0]) begin grant = 4'b0001; sel_lvl = 2'd0; end
                            else if (q_req[1]) begin grant = 4'b0010; sel_lvl = 2'd1; end
                        end
                        default: begin
                            if      (q_req[3]) begin grant = 4'b1000; sel_lvl = 2'd3; end
                            else if (q_req[0]) begin grant = 4'b0001; sel_lvl = 2'd0; end
                            else if (q_req[1]) begin grant = 4'b0010; sel_lvl = 2'd1; end
                            else if (q_req[2]) begin grant = 4'b0100; sel_lvl = 2'd2; end
                        end
                    endcase
                end
            end

            always_ff @(posedge clk) begin
                if (rst) begin
                    q_rptr <= 4'b0000;
                    q_wptr <= 4'b0000;
                    aged   <= 4'b0000;
                    h_ovf  <= 4'b0000;
                    rr_ptr <= 2'd0;
                    for (int s = 0; s < 4; s++) begin
                        q_cnt[s] <= 2'd0;
                    end
                end else begin
                    if (any_req) rr_ptr <= sel_lvl + 2'd1;
                    for (int s = 0; s < 4; s++) begin
                        logic do_push, do_pop;
                        do_push = lvl_ovalid[s] && (!q_full[s] || grant[s]);
                        do_pop  = grant[s];
                        if (do_push) q_wptr[s] <= ~q_wptr[s];
                        if (do_pop)  q_rptr[s] <= ~q_rptr[s];
                        if (do_push && !do_pop)      q_cnt[s] <= q_cnt[s] + 2'd1;
                        else if (!do_push && do_pop) q_cnt[s] <= q_cnt[s] - 2'd1;
                        if (lvl_ovalid[s] && q_full[s] && !grant[s])
                            h_ovf[s] <= 1'b1;
                        if (do_pop || ((q_cnt[s] == 2'd0) && !do_push))
                            aged[s] <= 1'b0;
                        else if (q_req[s])
                            aged[s] <= 1'b1;
                    end
                end
            end

            // Unreset 2-slot CE-only ring storage per level -> zero shift mux LUTs
            // Replicated read pointers + max_fanout CEs cap routing load on 8214-bit patches
            localparam int N_WIN_REP = 32;
            localparam int WIN_CHUNK = (WIN_BITS + N_WIN_REP - 1) / N_WIN_REP;

            for (genvar s = 0; s < 4; s++) begin : g_hold
                logic [META_W-1:0]                                  slot_meta0, slot_meta1;
                logic [WIN_BITS-1:0]                                slot_win0,  slot_win1;
                (* equivalent_register_removal = "no" *) logic [N_WIN_REP-1:0] q_rptr_rep;

                wire do_push_s = lvl_ovalid[s] && (!q_full[s] || grant[s]);
                (* max_fanout = 256 *) wire slot_ce0 = do_push_s && !q_wptr[s];
                (* max_fanout = 256 *) wire slot_ce1 = do_push_s &&  q_wptr[s];

                always_ff @(posedge clk) begin
                    if (rst) begin
                        q_rptr_rep <= '0;
                    end else if (grant[s]) begin
                        q_rptr_rep <= ~q_rptr_rep;
                    end
                    if (slot_ce0) begin
                        slot_meta0 <= lvl_ometa[s];
                        slot_win0  <= lvl_owin[s];
                    end
                    if (slot_ce1) begin
                        slot_meta1 <= lvl_ometa[s];
                        slot_win1  <= lvl_owin[s];
                    end
                end
                assign head_meta[s] = q_rptr[s] ? slot_meta1 : slot_meta0;
                for (genvar c = 0; c < N_WIN_REP; c++) begin : g_win_mux
                    localparam int LO = c * WIN_CHUNK;
                    localparam int HI = (LO + WIN_CHUNK <= WIN_BITS) ? (LO + WIN_CHUNK - 1) : (WIN_BITS - 1);
                    assign head_win[s][HI:LO] = q_rptr_rep[c] ? slot_win1[HI:LO] : slot_win0[HI:LO];
                end
            end

            wire [META_W-1:0]   sel_meta = grant[0] ? head_meta[0] :
                                           grant[1] ? head_meta[1] :
                                           grant[2] ? head_meta[2] : head_meta[3];
            wire [WIN_BITS-1:0] sel_win  = grant[0] ? head_win[0]  :
                                           grant[1] ? head_win[1]  :
                                           grant[2] ? head_win[2]  : head_win[3];

            // Stage-0 register isolates 4:1 window mux from 64:1 rbrief_fast mux
            logic                rb_v_s0;
            logic [WIN_BITS-1:0] rb_win_s0;
            logic [META_W-1:0]   rb_m0, rb_m1, rb_m2;
            logic [1:0]          rb_lvl0, rb_lvl1, rb_lvl2;
            logic                rb_busy, rb_done;
            logic [255:0]        rb_desc;

            always_ff @(posedge clk) begin
                if (rst) begin
                    rb_v_s0 <= 1'b0;
                    rb_lvl0 <= 2'd0;
                    rb_m0   <= '0;
                    rb_lvl1 <= 2'd0;
                    rb_m1   <= '0;
                    rb_lvl2 <= 2'd0;
                    rb_m2   <= '0;
                    arb_ovf <= 4'b0000;
                end else begin
                    rb_v_s0 <= any_req;
                    if (any_req) begin
                        rb_win_s0 <= sel_win;
                        rb_lvl0   <= sel_lvl;
                        rb_m0     <= sel_meta;
                    end
                    rb_lvl1 <= rb_lvl0;
                    rb_m1   <= rb_m0;
                    rb_lvl2 <= rb_lvl1;
                    rb_m2   <= rb_m1;
                    arb_ovf <= h_ovf;
                end
            end

            rbrief_fast u_rbrief_shared (
                .clk         (clk),
                .rst_n       (~rst),
                .start       (rb_v_s0),
                .window_flat (rb_win_s0),
                .angle_idx   (rb_m0[5:0]),
                .busy        (rb_busy),
                .done        (rb_done),
                .descriptor  (rb_desc)
            );

            assign feat_valid  = rb_done;
            assign feat_level  = rb_lvl2;
            assign feat_desc   = rb_desc;
            assign feat_sector = rb_m2[3:0];
            assign feat_quad   = rb_m2[5:4];
            assign feat_x      = rb_m2[17:6];
            assign feat_y      = rb_m2[29:18];
            assign feat_score  = rb_m2[41:30];

            assign l0_feat_valid  = feat_valid && (feat_level == 2'd0);
            assign l0_feat_x      = feat_x;
            assign l0_feat_y      = feat_y;
            assign l0_feat_score  = feat_score;
            assign l0_feat_quad   = feat_quad;
            assign l0_feat_sector = feat_sector;
            assign l0_feat_desc   = feat_desc;

            assign l1_feat_valid  = feat_valid && (feat_level == 2'd1);
            assign l1_feat_x      = feat_x;
            assign l1_feat_y      = feat_y;
            assign l1_feat_score  = feat_score;
            assign l1_feat_quad   = feat_quad;
            assign l1_feat_sector = feat_sector;
            assign l1_feat_desc   = feat_desc;

            assign l2_feat_valid  = feat_valid && (feat_level == 2'd2);
            assign l2_feat_x      = feat_x;
            assign l2_feat_y      = feat_y;
            assign l2_feat_score  = feat_score;
            assign l2_feat_quad   = feat_quad;
            assign l2_feat_sector = feat_sector;
            assign l2_feat_desc   = feat_desc;

            assign l3_feat_valid  = feat_valid && (feat_level == 2'd3);
            assign l3_feat_x      = feat_x;
            assign l3_feat_y      = feat_y;
            assign l3_feat_score  = feat_score;
            assign l3_feat_quad   = feat_quad;
            assign l3_feat_sector = feat_sector;
            assign l3_feat_desc   = feat_desc;

            assign busy = (|lvl_busy) || any_req || rb_v_s0 || rb_busy || rb_done;

        end else begin : g_fe_only
            orb_frontend_level #(.IMG_W(IMG_W), .IMG_H(IMG_H)) u_fe0 (
                .clk(clk), .rst(rst), .in_valid(in_valid), .in_pixel(in_pixel), .thr(thr), .tile_cfg(tile_cfg),
                .g_valid(l0_g_valid), .g_pixel(l0_g_pixel),
                .fs_valid(l0_fs_valid), .fs_score(l0_fs_score),
                .kp_valid(l0_kp_valid), .kp_data(l0_kp_data)
            );
            orb_frontend_level #(.IMG_W(W1), .IMG_H(H1)) u_fe1 (
                .clk(clk), .rst(rst), .in_valid(p1_valid), .in_pixel(p1_pixel), .thr(thr), .tile_cfg(tile_cfg),
                .g_valid(l1_g_valid), .g_pixel(l1_g_pixel),
                .fs_valid(l1_fs_valid), .fs_score(l1_fs_score),
                .kp_valid(l1_kp_valid), .kp_data(l1_kp_data)
            );
            orb_frontend_level #(.IMG_W(W2), .IMG_H(H2)) u_fe2 (
                .clk(clk), .rst(rst), .in_valid(p2_valid), .in_pixel(p2_pixel), .thr(thr), .tile_cfg(tile_cfg),
                .g_valid(l2_g_valid), .g_pixel(l2_g_pixel),
                .fs_valid(l2_fs_valid), .fs_score(l2_fs_score),
                .kp_valid(l2_kp_valid), .kp_data(l2_kp_data)
            );
            orb_frontend_level #(.IMG_W(W3), .IMG_H(H3)) u_fe3 (
                .clk(clk), .rst(rst), .in_valid(p3_valid), .in_pixel(p3_pixel), .thr(thr), .tile_cfg(tile_cfg),
                .g_valid(l3_g_valid), .g_pixel(l3_g_pixel),
                .fs_valid(l3_fs_valid), .fs_score(l3_fs_score),
                .kp_valid(l3_kp_valid), .kp_data(l3_kp_data)
            );

            assign l0_feat_valid = 1'b0; assign l0_feat_x = '0; assign l0_feat_y = '0;
            assign l0_feat_score = '0;   assign l0_feat_quad = '0; assign l0_feat_sector = '0; assign l0_feat_desc = '0;
            assign l1_feat_valid = 1'b0; assign l1_feat_x = '0; assign l1_feat_y = '0;
            assign l1_feat_score = '0;   assign l1_feat_quad = '0; assign l1_feat_sector = '0; assign l1_feat_desc = '0;
            assign l2_feat_valid = 1'b0; assign l2_feat_x = '0; assign l2_feat_y = '0;
            assign l2_feat_score = '0;   assign l2_feat_quad = '0; assign l2_feat_sector = '0; assign l2_feat_desc = '0;
            assign l3_feat_valid = 1'b0; assign l3_feat_x = '0; assign l3_feat_y = '0;
            assign l3_feat_score = '0;   assign l3_feat_quad = '0; assign l3_feat_sector = '0; assign l3_feat_desc = '0;

            assign feat_valid  = 1'b0;
            assign feat_level  = 2'd0;
            assign feat_x      = '0;
            assign feat_y      = '0;
            assign feat_score  = '0;
            assign feat_quad   = '0;
            assign feat_sector = '0;
            assign feat_desc   = '0;
            assign busy        = 1'b0;
            assign kp_ovf      = 4'b0000;
            assign arb_ovf     = 4'b0000;
        end
    endgenerate

endmodule

`default_nettype wire
