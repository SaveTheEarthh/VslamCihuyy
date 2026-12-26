// ============================================================================
// tb_frontend_fixes.sv
// Pre-fix bug proof & post-fix verification for Frontend Problems #1, #3, #4, #5, #6:
//   Check 3: kp_fifo (AW=10, BRAM FWFT post-fix) edge-case stress
//   Check 4: orb_extractor_ip SW abort (CTRL[1]) mid-ST_EMIT AXI4-Stream compliance
//            (Pre-fix FAILS: drops m_axis_tvalid without m_axis_tlast!)
//   Check 5: orb_extractor_ip s_axis_tlast frame-length mismatch check -> ERR_STAT[8]/CTRL[4]
//            (Pre-fix FAILS: s_axis_tlast missing on orb_extractor_ip!)
//   Check 6: rbrief_top OpenCV (pix_a < pix_b) descriptor bit polarity
//            (Pre-fix FAILS: rbrief computes pix_a > pix_b!)
//   Check 1: (POST_FIX only) rbrief_fast II=1 burst + shared orb_frontend_top arb_ovf==0
//
// Pre-fix run (from hw/rbrief/sim): no -DPOST_FIX
// Post-fix run (from hw/rbrief/sim): -DPOST_FIX
// ============================================================================
`timescale 1ns/1ps
`default_nettype none

module tb_frontend_fixes;

    localparam int PIX_PER = vslam_cfg_pkg::PATCH_WIN * vslam_cfg_pkg::PATCH_WIN; // 1369
    localparam int IMG_W   = 64;
    localparam int IMG_H   = 64;
    localparam int FBEATS  = (IMG_W * IMG_H) / 4; // 1024 beats @ 32-bit AXIS

    int pass_cnt = 0;
    int fail_cnt = 0;
    int c_err    = 0;

    logic clk = 1'b0;
    always #5 clk = ~clk;

    initial begin
        #1_000_000;
        $display("TIMEOUT @%0t in tb_frontend_fixes (pass=%0d fail=%0d)", $time, pass_cnt, fail_cnt);
        $display("TB_RESULT: FAIL");
        $finish;
    end

    // ========================================================================
    // DUT A: kp_fifo #(.DW(20), .AW(10)) for Check 3
    // ========================================================================
    logic        f_rst_n = 1'b0, f_flush = 1'b0, f_wr = 1'b0, f_rd = 1'b0;
    logic [19:0] f_wdata = 20'd0, f_rdata;
    logic        f_full, f_empty;

    kp_fifo #(.DW(20), .AW(10)) dut_fifo (
        .clk     (clk),
        .rst_n   (f_rst_n),
        .flush   (f_flush),
        .wr_en   (f_wr),
        .wr_data (f_wdata),
        .full    (f_full),
        .rd_en   (f_rd),
        .rd_data (f_rdata),
        .empty   (f_empty)
    );

    // ========================================================================
    // DUT B: orb_extractor_ip #(.IMG_W(64), .IMG_H(64)) for Checks 4 & 5
    // ========================================================================
    logic        ip_aresetn = 1'b0;
    logic [5:0]  ip_awaddr = 6'd0, ip_araddr = 6'd0;
    logic        ip_awvalid = 1'b0, ip_wvalid = 1'b0, ip_bready = 1'b0;
    logic        ip_arvalid = 1'b0, ip_rready = 1'b0;
    logic [31:0] ip_wdata = 32'd0;
    logic        ip_awready, ip_wready, ip_bvalid, ip_arready, ip_rvalid;
    logic [1:0]  ip_bresp, ip_rresp;
    logic [31:0] ip_rdata;
    logic [31:0] ip_spix_tdata = 32'd0;
    logic        ip_spix_tvalid = 1'b0, ip_spix_tready;
    logic        ip_spix_tlast = 1'b0;
    logic [63:0] ip_mrec_tdata;
    logic        ip_mrec_tvalid, ip_mrec_tready = 1'b1, ip_mrec_tlast;

    orb_extractor_ip #(
        .IMG_W (IMG_W),
        .IMG_H (IMG_H)
    ) dut_ip (
        .aclk          (clk),
        .aresetn       (ip_aresetn),
        .s_axi_awaddr  (ip_awaddr),
        .s_axi_awvalid (ip_awvalid),
        .s_axi_awready (ip_awready),
        .s_axi_wdata   (ip_wdata),
        .s_axi_wstrb   (4'hF),
        .s_axi_wvalid  (ip_wvalid),
        .s_axi_wready  (ip_wready),
        .s_axi_bresp   (ip_bresp),
        .s_axi_bvalid  (ip_bvalid),
        .s_axi_bready  (ip_bready),
        .s_axi_araddr  (ip_araddr),
        .s_axi_arvalid (ip_arvalid),
        .s_axi_arready (ip_arready),
        .s_axi_rdata   (ip_rdata),
        .s_axi_rresp   (ip_rresp),
        .s_axi_rvalid  (ip_rvalid),
        .s_axi_rready  (ip_rready),
`ifdef POST_FIX
        .s_axis_tlast  (ip_spix_tlast),
`endif
        .s_axis_tdata  (ip_spix_tdata),
        .s_axis_tvalid (ip_spix_tvalid),
        .s_axis_tready (ip_spix_tready),
        .m_axis_tdata  (ip_mrec_tdata),
        .m_axis_tvalid (ip_mrec_tvalid),
        .m_axis_tready (ip_mrec_tready),
        .m_axis_tlast  (ip_mrec_tlast)
    );

    // ========================================================================
    // DUT C: rbrief_top for Check 6 (OpenCV pix_a < pix_b)
    // ========================================================================
    logic              rb_rst_n = 1'b0, rb_start = 1'b0;
    logic [1369*6-1:0] rb_win = '0;
    logic [1:0]        rb_quad = 2'd1;
    logic [3:0]        rb_sec  = 4'd0;
    logic              rb_busy, rb_done;
    logic [255:0]      rb_desc;

    rbrief_top #(.PATTERN_FILE(vslam_cfg_pkg::PATTERN_FILE)) dut_rb (
        .clk        (clk),
        .rst_n      (rb_rst_n),
        .start      (rb_start),
        .window_flat(rb_win),
        .quadrant   (rb_quad),
        .sector     (rb_sec),
        .busy       (rb_busy),
        .done       (rb_done),
        .descriptor (rb_desc)
    );

`ifdef POST_FIX
    // ========================================================================
    // DUT D: orb_frontend_top #(.IMG_W(104), .IMG_H(84)) for Check 1 shared arb
    // ========================================================================
    logic         fe_rst = 1'b1, fe_in_v = 1'b0;
    logic [7:0]   fe_in_p = 8'd0;
    logic         fe_fvalid, fe_busy;
    logic [1:0]   fe_flvl, fe_fquad;
    logic [11:0]  fe_fx, fe_fy, fe_fsc;
    logic [3:0]   fe_fsec, fe_kp_ovf, fe_arb_ovf;
    logic [255:0] fe_fdesc;

    orb_frontend_top #(.IMG_W(104), .IMG_H(84)) dut_fe (
        .clk         (clk),
        .rst         (fe_rst),
        .in_valid    (fe_in_v),
        .in_pixel    (fe_in_p),
        .thr         (8'd20),
        .l0_g_valid  (), .l0_g_pixel (), .l0_fs_valid (), .l0_fs_score (), .l0_kp_valid (), .l0_kp_data (),
        .l1_g_valid  (), .l1_g_pixel (), .l1_fs_valid (), .l1_fs_score (), .l1_kp_valid (), .l1_kp_data (),
        .l2_g_valid  (), .l2_g_pixel (), .l2_fs_valid (), .l2_fs_score (), .l2_kp_valid (), .l2_kp_data (),
        .l3_g_valid  (), .l3_g_pixel (), .l3_fs_valid (), .l3_fs_score (), .l3_kp_valid (), .l3_kp_data (),
        .l0_feat_valid (), .l0_feat_x (), .l0_feat_y (), .l0_feat_score (), .l0_feat_quad (), .l0_feat_sector (), .l0_feat_desc (),
        .l1_feat_valid (), .l1_feat_x (), .l1_feat_y (), .l1_feat_score (), .l1_feat_quad (), .l1_feat_sector (), .l1_feat_desc (),
        .l2_feat_valid (), .l2_feat_x (), .l2_feat_y (), .l2_feat_score (), .l2_feat_quad (), .l2_feat_sector (), .l2_feat_desc (),
        .l3_feat_valid (), .l3_feat_x (), .l3_feat_y (), .l3_feat_score (), .l3_feat_quad (), .l3_feat_sector (), .l3_feat_desc (),
        .feat_valid  (fe_fvalid),
        .feat_level  (fe_flvl),
        .feat_x      (fe_fx),
        .feat_y      (fe_fy),
        .feat_score  (fe_fsc),
        .feat_quad   (fe_fquad),
        .feat_sector (fe_fsec),
        .feat_desc   (fe_fdesc),
        .busy        (fe_busy),
        .kp_ovf      (fe_kp_ovf),
        .arb_ovf     (fe_arb_ovf)
    );

    // ========================================================================
    // DUT E: orb_match_top for Check 7 (SW abort, busy config guard, clamp)
    // ========================================================================
    logic        tg_rst = 1'b1, tg_tile_en = 1'b1, tg_in_v = 1'b0, tg_in_is_hi = 1'b0;
    logic [3:0]  tg_max_hi = 4'd0, tg_max_lo = 4'd2;
    logic [35:0] tg_in_kp = 36'd0, tg_out_kp;
    logic        tg_out_v;

    orb_tile_gate #(.IMG_W(64), .IMG_H(64), .BORDER(0), .HI_LENIENT_CAP(32)) dut_tg (
        .clk       (clk),
        .rst       (tg_rst),
        .tile_en   (tg_tile_en),
        .max_hi    (tg_max_hi),
        .max_lo    (tg_max_lo),
        .in_valid  (tg_in_v),
        .in_kp     (tg_in_kp),
        .in_is_hi  (tg_in_is_hi),
        .out_valid (tg_out_v),
        .out_kp    (tg_out_kp)
    );

    logic        mat_aresetn = 1'b0;
    logic [5:0]  mat_awaddr = 6'd0, mat_araddr = 6'd0;
    logic        mat_awvalid = 1'b0, mat_wvalid = 1'b0, mat_bready = 1'b0;
    logic        mat_arvalid = 1'b0, mat_rready = 1'b0;
    logic [31:0] mat_wdata = 32'd0;
    logic        mat_awready, mat_wready, mat_bvalid, mat_arready, mat_rvalid;
    logic [1:0]  mat_bresp, mat_rresp;
    logic [31:0] mat_rdata;
    logic [63:0] mat_s_tdata = 64'd0;
    logic        mat_s_tvalid = 1'b0, mat_s_tready;
    logic [31:0] mat_m_tdata;
    logic        mat_m_tvalid, mat_m_tready = 1'b1, mat_m_tlast;

    orb_match_top dut_mat (
        .aclk          (clk),
        .aresetn       (mat_aresetn),
        .s_axi_awaddr  (mat_awaddr),
        .s_axi_awvalid (mat_awvalid),
        .s_axi_awready (mat_awready),
        .s_axi_wdata   (mat_wdata),
        .s_axi_wstrb   (4'hF),
        .s_axi_wvalid  (mat_wvalid),
        .s_axi_wready  (mat_wready),
        .s_axi_bresp   (mat_bresp),
        .s_axi_bvalid  (mat_bvalid),
        .s_axi_bready  (mat_bready),
        .s_axi_araddr  (mat_araddr),
        .s_axi_arvalid (mat_arvalid),
        .s_axi_arready (mat_arready),
        .s_axi_rdata   (mat_rdata),
        .s_axi_rresp   (mat_rresp),
        .s_axi_rvalid  (mat_rvalid),
        .s_axi_rready  (mat_rready),
        .s_axis_tdata  (mat_s_tdata),
        .s_axis_tvalid (mat_s_tvalid),
        .s_axis_tready (mat_s_tready),
        .m_axis_tdata  (mat_m_tdata),
        .m_axis_tvalid (mat_m_tvalid),
        .m_axis_tready (mat_m_tready),
        .m_axis_tlast  (mat_m_tlast)
    );

    task automatic mat_write(input logic [5:0] addr, input logic [31:0] data);
        begin
            mat_awaddr  <= addr;
            mat_wdata   <= data;
            mat_awvalid <= 1'b1;
            mat_wvalid  <= 1'b1;
            mat_bready  <= 1'b1;
            @(posedge clk);
            while (!(mat_awready && mat_wready)) @(posedge clk);
            mat_awvalid <= 1'b0;
            mat_wvalid  <= 1'b0;
            while (!mat_bvalid) @(posedge clk);
            mat_bready  <= 1'b0;
            @(posedge clk);
        end
    endtask

    task automatic mat_read(input logic [5:0] addr, output logic [31:0] data);
        begin
            mat_araddr  <= addr;
            mat_arvalid <= 1'b1;
            mat_rready  <= 1'b1;
            @(posedge clk);
            while (!mat_arready) @(posedge clk);
            mat_arvalid <= 1'b0;
            while (!mat_rvalid) @(posedge clk);
            data = mat_rdata;
            mat_rready <= 1'b0;
            @(posedge clk);
        end
    endtask

    task automatic mat_send_word(input logic [63:0] w);
        int wcyc;
        begin
            mat_s_tdata  <= w;
            mat_s_tvalid <= 1'b1;
            @(posedge clk);
            wcyc = 0;
            while (!mat_s_tready && wcyc < 5000) begin
                @(posedge clk);
                wcyc++;
            end
            mat_s_tvalid <= 1'b0;
            if (!mat_s_tready) begin
                $display("FAIL (Check 7): mat_s_tready timeout sending %016x", w);
                c_err++;
            end
        end
    endtask
`endif

    // ---- AXI4-Lite tasks for dut_ip ----------------------------------------
    task automatic ip_write(input logic [5:0] addr, input logic [31:0] data);
        begin
            ip_awaddr  <= addr;
            ip_wdata   <= data;
            ip_awvalid <= 1'b1;
            ip_wvalid  <= 1'b1;
            ip_bready  <= 1'b1;
            @(posedge clk);
            while (!(ip_awready && ip_wready)) @(posedge clk);
            ip_awvalid <= 1'b0;
            ip_wvalid  <= 1'b0;
            while (!ip_bvalid) @(posedge clk);
            ip_bready  <= 1'b0;
            @(posedge clk);
        end
    endtask

    task automatic ip_read(input logic [5:0] addr, output logic [31:0] data);
        begin
            ip_araddr  <= addr;
            ip_arvalid <= 1'b1;
            ip_rready  <= 1'b1;
            @(posedge clk);
            while (!ip_arready) @(posedge clk);
            ip_arvalid <= 1'b0;
            while (!ip_rvalid) @(posedge clk);
            data = ip_rdata;
            ip_rready <= 1'b0;
            @(posedge clk);
        end
    endtask

    logic [31:0] reg_v;
    int          wait_cyc;

    // Stream a 64x64 checker frame:
    //   tlast_mode 0 = exact FBEATS beats, TLAST on beat FBEATS-1
    //   tlast_mode 1 = real short frame (6 beats 0..5, TLAST on beat 5)
    //   tlast_mode 2 = missing TLAST on FBEATS beats
    //   tlast_mode 3 = oversized long frame (FBEATS+8 beats, TLAST on beat FBEATS+7)
    task automatic ip_send_frame(input int tlast_mode);
        int b, target_beats, wait_c;
        begin
            ip_write(6'h00, 32'd1); // start
            target_beats = (tlast_mode == 1) ? 6 :
                           (tlast_mode == 3) ? (FBEATS + 8) : FBEATS;
            b      = 0;
            wait_c = 0;
            while (b < target_beats && wait_c < 20000) begin
                ip_spix_tvalid <= 1'b1;
                ip_spix_tdata  <= {4{((b[0] ^ b[3]) ? 8'd220 : 8'd20)}};
                if (tlast_mode == 0)      ip_spix_tlast <= (b == FBEATS - 1);
                else if (tlast_mode == 1) ip_spix_tlast <= (b == 5);
                else if (tlast_mode == 3) ip_spix_tlast <= (b == target_beats - 1);
                else                      ip_spix_tlast <= 1'b0;
                @(posedge clk);
                if (ip_spix_tready) b++;
                wait_c++;
            end
            ip_spix_tvalid <= 1'b0;
            ip_spix_tlast  <= 1'b0;
            if (b != target_beats) begin
                $display("FAIL: ip_send_frame(%0d) stalled at beat %0d/%0d", tlast_mode, b, target_beats);
                c_err++;
            end
        end
    endtask

    // Stream a 64x64 dot4x4 frame on dut_ip and track L0 per-tile counts
    task automatic ip_run_dot_frame(
        input  int          bg_val,
        input  int          dot_val,
        input  int          do_mid_tcfg_wr,
        input  logic [31:0] mid_tcfg,
        output int          out_nrec,
        output int          out_l0,
        output int          out_t0,
        output int          out_t1,
        output int          out_t2,
        output int          out_t3
    );
        int          b, rx_w, wait_c, got_last, mid_done, px_i, tx_i, ty_i, lv_i;
        logic [7:0]  px_b [0:3];
        logic [63:0] w4;
        begin
            out_nrec = 0; out_l0 = 0;
            out_t0 = 0; out_t1 = 0; out_t2 = 0; out_t3 = 0;
            ip_mrec_tready <= 1'b1;
            ip_write(6'h00, 32'd1); // start (latches THR & TILE_CFG)
            b = 0; rx_w = 0; wait_c = 0; got_last = 0; mid_done = 0;
            while (!got_last && wait_c < 20000) begin
                if (do_mid_tcfg_wr && !mid_done && b == (FBEATS / 2)) begin
                    ip_awaddr  <= 6'h24;
                    ip_wdata   <= mid_tcfg;
                    ip_awvalid <= 1'b1;
                    ip_wvalid  <= 1'b1;
                    ip_bready  <= 1'b1;
                    mid_done   = 1;
                end
                if (ip_awvalid && ip_awready) ip_awvalid <= 1'b0;
                if (ip_wvalid  && ip_wready)  ip_wvalid  <= 1'b0;
                if (ip_bvalid  && ip_bready)  ip_bready  <= 1'b0;

                if (b < FBEATS) begin
                    for (int k = 0; k < 4; k++) begin
                        px_i = 4 * b + k;
                        px_b[k] = (((px_i % IMG_W) % 4 == 0) && ((px_i / IMG_W) % 4 == 0))
                                  ? dot_val[7:0] : bg_val[7:0];
                    end
                    ip_spix_tdata  <= {px_b[3], px_b[2], px_b[1], px_b[0]};
                    ip_spix_tvalid <= 1'b1;
                    ip_spix_tlast  <= (b == FBEATS - 1);
                end else begin
                    ip_spix_tvalid <= 1'b0;
                    ip_spix_tlast  <= 1'b0;
                end
                @(posedge clk);
                if (ip_spix_tvalid && ip_spix_tready) b++;
                if (ip_mrec_tvalid && ip_mrec_tready) begin
                    if (rx_w == 1) out_nrec = int'(ip_mrec_tdata[63:32]);
                    if (rx_w >= 8 && ((rx_w - 8) % 5) == 4) begin
                        w4   = ip_mrec_tdata;
                        lv_i = int'(w4[25:24]);
                        if (lv_i == 0) begin
                            out_l0++;
                            tx_i = int'(w4[5]);
                            ty_i = int'(w4[17]);
                            case ({ty_i[0], tx_i[0]})
                                2'b00: out_t0++;
                                2'b01: out_t1++;
                                2'b10: out_t2++;
                                default: out_t3++;
                            endcase
                        end
                    end
                    rx_w++;
                    if (ip_mrec_tlast) got_last = 1;
                end
                wait_c++;
            end
            ip_spix_tvalid <= 1'b0;
            ip_spix_tlast  <= 1'b0;
            ip_awvalid <= 1'b0; ip_wvalid <= 1'b0; ip_bready <= 1'b0;
            reg_v = 32'd1; wait_c = 0;
            while (reg_v[0] && wait_c < 1000) begin
                ip_read(6'h00, reg_v);
                wait_c++;
            end
        end
    endtask

    initial begin
        // ====================================================================
        // Check 3: kp_fifo (AW=10, 1024-deep) FWFT + bypass + wrap + flush
        // ====================================================================
        c_err   = 0;
        f_rst_n = 1'b0; f_flush = 1'b0; f_wr = 1'b0; f_rd = 1'b0; f_wdata = 20'd0;
        repeat (4) @(posedge clk);
        f_rst_n <= 1'b1;
        repeat (2) @(posedge clk);
        if (!f_empty || f_full) c_err++;

        // Empty -> single push -> FWFT head visible on very next cycle
        f_wr <= 1'b1; f_wdata <= 20'hA0001;
        @(posedge clk);
        f_wr <= 1'b0;
        #1;
        if (f_empty || f_rdata !== 20'hA0001) c_err++;

        // 1-item simultaneous push + pop
        @(posedge clk);
        f_wr <= 1'b1; f_rd <= 1'b1; f_wdata <= 20'hA0002;
        @(posedge clk);
        f_wr <= 1'b0; f_rd <= 1'b0;
        #1;
        if (f_empty || f_rdata !== 20'hA0002) c_err++;

        // Drain to empty, then push 2 items and pop in order
        @(posedge clk);
        f_rd <= 1'b1;
        @(posedge clk);
        f_rd <= 1'b0;
        #1;
        if (!f_empty) c_err++;
        @(posedge clk);
        f_wr <= 1'b1; f_wdata <= 20'hB0010; @(posedge clk);
        f_wr <= 1'b1; f_wdata <= 20'hB0011; @(posedge clk);
        f_wr <= 1'b0;
        #1;
        if (f_rdata !== 20'hB0010) c_err++;
        f_rd <= 1'b1; @(posedge clk); f_rd <= 1'b0;
        #1;
        if (f_rdata !== 20'hB0011) c_err++;
        @(posedge clk);
        f_rd <= 1'b1; @(posedge clk); f_rd <= 1'b0;

        // Fill all 1024 entries + overflow guard + drain all 1024
        for (int i = 0; i < 1025; i++) begin
            @(posedge clk);
            f_wr <= 1'b1; f_wdata <= 20'(i + 1);
        end
        @(posedge clk);
        f_wr <= 1'b0;
        #1;
        if (!f_full) c_err++;
        for (int i = 0; i < 1024; i++) begin
            #1;
            if (f_empty || f_rdata !== 20'(i + 1)) c_err++;
            f_rd <= 1'b1;
            @(posedge clk);
        end
        f_rd <= 1'b0;
        #1;
        if (!f_empty || f_full) c_err++;

        // Flush test
        @(posedge clk);
        f_wr <= 1'b1; f_wdata <= 20'hC1234; @(posedge clk);
        f_wr <= 1'b0; f_flush <= 1'b1; @(posedge clk);
        f_flush <= 1'b0;
        #1;
        if (!f_empty) c_err++;

        if (c_err == 0) begin
            $display("PASS (Check 3): kp_fifo AW=10 FWFT + 1024-deep stress ok");
            pass_cnt++;
        end else begin
            $display("FAIL (Check 3): kp_fifo AW=10 errors=%0d", c_err);
            fail_cnt++;
        end
        $fflush();

        // ====================================================================
        // Check 4: SW Abort (CTRL[1]) mid-ST_EMIT AXIS stability + TLAST
        // ====================================================================
        c_err          = 0;
        ip_aresetn     = 1'b0;
        ip_mrec_tready = 1'b1;
        repeat (6) @(posedge clk);
        ip_aresetn <= 1'b1;
        repeat (4) @(posedge clk);

        ip_send_frame(0);
        // Stall S2MM on first valid beat of header
        wait_cyc = 0;
        while (!ip_mrec_tvalid && wait_cyc < 50000) begin
            @(posedge clk);
            wait_cyc++;
        end
        if (!ip_mrec_tvalid || ip_mrec_tlast) begin
            $display("FAIL (Check 4): did not reach mid-header ST_EMIT (v=%b last=%b)", ip_mrec_tvalid, ip_mrec_tlast);
            c_err++;
        end else begin : g_chk4
            logic [63:0] hold_d;
            logic        hold_l;
            int          saw_last;
            ip_mrec_tready <= 1'b0;
            @(posedge clk);
            hold_d = ip_mrec_tdata;
            hold_l = ip_mrec_tlast;
            // Issue SW abort CTRL[1] while downstream stalled
            ip_write(6'h00, 32'h0000_0002);
            for (int k = 0; k < 4; k++) begin
                @(posedge clk);
                if (!ip_mrec_tvalid || ip_mrec_tdata !== hold_d || ip_mrec_tlast !== hold_l) begin
                    $display("FAIL (Check 4): m_axis_tvalid/data/last changed under backpressure during abort! cyc=%0d v=%b", k, ip_mrec_tvalid);
                    c_err++;
                end
            end
            // Release S2MM ready and expect closing TLAST before busy clears
            saw_last = 0;
            ip_mrec_tready <= 1'b1;
            wait_cyc = 0;
            while ((ip_mrec_tvalid || wait_cyc < 5) && wait_cyc < 100) begin
                @(posedge clk);
                if (ip_mrec_tvalid && ip_mrec_tready && ip_mrec_tlast) saw_last++;
                wait_cyc++;
            end
            if (saw_last != 1) begin
                $display("FAIL (Check 4): abort did not terminate stream cleanly with 1 TLAST (saw_last=%0d)", saw_last);
                c_err++;
            end
            ip_read(6'h00, reg_v);
            if (reg_v[0] !== 1'b0) begin
                $display("FAIL (Check 4): extractor still busy after abort finished");
                c_err++;
            end
        end
        if (c_err == 0) begin
            $display("PASS (Check 4): mid-ST_EMIT SW abort holds AXIS stable and terminates with TLAST");
            pass_cnt++;
        end else begin
            fail_cnt++;
        end
        $fflush();

        // ====================================================================
        // Check 5: s_axis_tlast framing check -> ERR_STAT[8] & CTRL[4]
        // ====================================================================
`ifndef POST_FIX
        $display("FAIL (Check 5): orb_extractor_ip has no s_axis_tlast / tlast_err (ERR_STAT[8]) port or check");
        fail_cnt++;
`else
        c_err = 0;
        // 5a: exact TLAST on last beat -> tlast_err == 0
        ip_mrec_tready <= 1'b1;
        ip_send_frame(0);
        wait_cyc = 0;
        reg_v = 32'd1;
        while ((reg_v[0] || !reg_v[1]) && wait_cyc < 2000) begin
            ip_read(6'h00, reg_v);
            wait_cyc++;
        end
        if (reg_v[4] !== 1'b0) c_err++;
        ip_read(6'h20, reg_v);
        if (reg_v[8] !== 1'b0) c_err++;

        // 5b: real short frame (6 beats, early TLAST at beat 5) -> no hang, tlast_err == 1, done == 1
        ip_send_frame(1);
        ip_read(6'h00, reg_v);
        wait_cyc = 0;
        while ((reg_v[0] || !reg_v[1]) && wait_cyc < 2000) begin
            ip_read(6'h00, reg_v);
            wait_cyc++;
        end
        if (reg_v[0] !== 1'b0 || reg_v[1] !== 1'b1 || reg_v[4] !== 1'b1) c_err++;
        ip_read(6'h20, reg_v);
        if (reg_v[8] !== 1'b1) c_err++;

        // 5c: missing TLAST on final beat -> PL-3 holds ST_DRAIN (busy=1, done=0) while flush_extra=1
        //     until late closing TLAST drains (5c-1) or SW abort CTRL[1] clears it (5c-2).
        begin : g_chk5c
            logic [31:0] err_v;
            int          k_ex, w_ex;
            // 5c-1: late trailing beats drain wait
            ip_send_frame(2);
            repeat (100) @(posedge clk);
            ip_read(6'h00, reg_v);
            ip_read(6'h20, err_v);
            if (reg_v[0] !== 1'b1 || reg_v[1] !== 1'b0 || reg_v[4] !== 1'b1 ||
                err_v[8] !== 1'b1 || ip_spix_tready !== 1'b1) begin
                $display("FAIL (Check 5c-1): expected busy=1 done=0 tlast_err=1 tready=1, got CTRL=%08x ERR=%08x tready=%b",
                         reg_v, err_v, ip_spix_tready);
                c_err++;
            end
            for (k_ex = 0; k_ex < 4; k_ex++) begin
                ip_spix_tvalid <= 1'b1;
                ip_spix_tdata  <= 32'hDEAD_BEEF;
                ip_spix_tlast  <= (k_ex == 3);
                w_ex = 0;
                @(posedge clk);
                while (!ip_spix_tready && w_ex < 100) begin
                    @(posedge clk);
                    w_ex++;
                end
                if (!ip_spix_tready) begin
                    $display("FAIL (Check 5c-1): late trailing beat %0d not accepted", k_ex);
                    c_err++;
                end
            end
            ip_spix_tvalid <= 1'b0;
            ip_spix_tlast  <= 1'b0;
            wait_cyc = 0;
            reg_v = 32'd1;
            while ((reg_v[0] || !reg_v[1]) && wait_cyc < 2000) begin
                ip_read(6'h00, reg_v);
                wait_cyc++;
            end
            if (reg_v[0] !== 1'b0 || reg_v[1] !== 1'b1 || reg_v[4] !== 1'b1 || ip_spix_tready !== 1'b0) begin
                $display("FAIL (Check 5c-1): post-drain state bad CTRL=%08x tready=%b", reg_v, ip_spix_tready);
                c_err++;
            end

            // 5c-2: permanent missing TLAST -> SW CTRL[1] abort recovery
            ip_send_frame(2);
            repeat (100) @(posedge clk);
            ip_read(6'h00, reg_v);
            if (reg_v[0] !== 1'b1 || reg_v[1] !== 1'b0 || reg_v[4] !== 1'b1) begin
                $display("FAIL (Check 5c-2): expected busy=1 done=0 tlast_err=1 before abort, got CTRL=%08x", reg_v);
                c_err++;
            end
            ip_write(6'h00, 32'd2); // SW abort
            repeat (10) @(posedge clk);
            ip_read(6'h00, reg_v);
            if (reg_v[0] !== 1'b0 || reg_v[1] !== 1'b0 || reg_v[4] !== 1'b0 || ip_spix_tready !== 1'b0) begin
                $display("FAIL (Check 5c-2): post-abort state bad CTRL=%08x tready=%b", reg_v, ip_spix_tready);
                c_err++;
            end
        end

        // 5d: oversized long frame (FBEATS + 8 beats, closing TLAST at end) -> drains all excess beats without stalling
        ip_send_frame(3);
        ip_read(6'h00, reg_v);
        wait_cyc = 0;
        while ((reg_v[0] || !reg_v[1]) && wait_cyc < 2000) begin
            ip_read(6'h00, reg_v);
            wait_cyc++;
        end
        if (reg_v[0] !== 1'b0 || reg_v[1] !== 1'b1 || reg_v[4] !== 1'b1) c_err++;

        // 5e: immediate FRAME_ID/TS_LO latch on start_pulse (overwrite while busy does not corrupt header)
        begin : g_chk5e
            int b, wait_c, hidx, got_pkt;
            logic [63:0] hdr0, hdr1, hdr2;
            ip_write(6'h08, 32'hCAFE_0001);
            ip_write(6'h0C, 32'h1234_5678);
            ip_write(6'h10, 32'hABCD_0002);
            ip_write(6'h00, 32'd1); // start_pulse latches FRAME_ID + TS immediately
            ip_write(6'h08, 32'hDEAD_BEEF);
            ip_write(6'h0C, 32'h9999_8888);
            ip_write(6'h10, 32'h7777_6666);

            b = 0; wait_c = 0; hidx = 0; got_pkt = 0; hdr0 = '0; hdr1 = '0; hdr2 = '0;
            while (b < FBEATS && wait_c < 20000) begin
                ip_spix_tvalid <= 1'b1;
                ip_spix_tdata  <= {4{((b[0] ^ b[3]) ? 8'd220 : 8'd20)}};
                ip_spix_tlast  <= (b == FBEATS - 1);
                @(posedge clk);
                if (ip_spix_tready) b++;
                wait_c++;
            end
            ip_spix_tvalid <= 1'b0;
            ip_spix_tlast  <= 1'b0;

            wait_c = 0;
            while (!got_pkt && wait_c < 10000) begin
                @(posedge clk);
                if (ip_mrec_tvalid && ip_mrec_tready) begin
                    if (hidx == 0) hdr0 = ip_mrec_tdata;
                    else if (hidx == 1) hdr1 = ip_mrec_tdata;
                    else if (hidx == 2) hdr2 = ip_mrec_tdata;
                    hidx++;
                    if (ip_mrec_tlast) got_pkt = 1;
                end
                wait_c++;
            end
            if (!got_pkt ||
                hdr0[31:0] !== vslam_cfg_pkg::MAGIC_ORBK ||
                hdr1[31:0] !== 32'hCAFE_0001 ||
                hdr2       !== 64'hABCD_0002_1234_5678) begin
                $display("FAIL (Check 5e): latched header corrupted hdr0=%016x hdr1=%016x hdr2=%016x", hdr0, hdr1, hdr2);
                c_err++;
            end
            ip_read(6'h00, reg_v);
            if (reg_v[4] !== 1'b0) c_err++;
        end

        if (c_err == 0) begin
            $display("PASS (Check 5): s_axis_tlast short/missing/oversized drain + start header latch");
            pass_cnt++;
        end else begin
            $display("FAIL (Check 5): tlast_err / header latch errors=%0d", c_err);
            fail_cnt++;
        end
        $fflush();
`endif

        // ====================================================================
        // Check 6: rbrief_top OpenCV (pix_a < pix_b) descriptor polarity
        // Horizontal ramp window[r][c] = c[5:0] at angle ~0 deg (quad=1, sec=0).
        // OpenCV pair 0: (8,-3) vs (9,5) -> xA=26 < xB=27 -> pix_a < pix_b -> bit 0 MUST be 1.
        // Pre-fix uses pix_a > pix_b so bit 0 is 0 -> FAILS.
        // ====================================================================
        c_err    = 0;
        rb_rst_n = 1'b0; rb_start = 1'b0;
        for (int r = 0; r < 37; r++)
            for (int c = 0; c < 37; c++)
                rb_win[(r * 37 + c) * 6 +: 6] = 6'(c);
        rb_quad = 2'd1;
        rb_sec  = 4'd0;
        repeat (4) @(posedge clk);
        rb_rst_n <= 1'b1;
        repeat (2) @(posedge clk);
        @(posedge clk); rb_start <= 1'b1;
        @(posedge clk); rb_start <= 1'b0;
        @(posedge clk);
        while (!rb_done) @(posedge clk);

        if (rb_desc[0] !== 1'b1) begin
            $display("FAIL (Check 6): rbrief descriptor[0]=%b expected 1 (OpenCV pix_a < pix_b polarity)", rb_desc[0]);
            fail_cnt++;
        end else begin
            $display("PASS (Check 6): rbrief OpenCV pix_a < pix_b polarity confirmed (desc[0]=1)");
            pass_cnt++;
        end

`ifdef POST_FIX
        // ====================================================================
        // Check 1 (POST_FIX): rbrief_fast II=1 burst + shared orb_frontend_top
        // ====================================================================
        begin : g_chk1
            int rx_b, err_b, cyc_b;
            logic [255:0] inv_exp;
            c_err = 0;
            // Drive 4 back-to-back clocks alternating ramp vs zero window
            rx_b = 0; err_b = 0;
            fork
                begin
                    for (int k = 0; k < 4; k++) begin
                        for (int r = 0; r < 37; r++)
                            for (int c = 0; c < 37; c++)
                                rb_win[(r * 37 + c) * 6 +: 6] <= k[0] ? 6'(36 - c) : 6'(c);
                        rb_quad  <= 2'd1;
                        rb_sec   <= 4'd0;
                        rb_start <= 1'b1;
                        @(posedge clk);
                    end
                    rb_start <= 1'b0;
                end
                begin
                    inv_exp = '0;
                    for (int cyc = 0; cyc < 8; cyc++) begin
                        @(posedge clk);
                        if (rb_done) begin
                            if (rx_b[0] == 1'b0 && rb_desc[0] !== 1'b1) err_b++;
                            if (rx_b[0] == 1'b1 && rb_desc[0] !== 1'b0) err_b++;
                            rx_b++;
                        end
                    end
                end
            join
            if (rx_b !== 4 || err_b != 0) c_err++;

            // Also confirm shared orb_frontend_top completes cleanly with 0 arb_ovf/kp_ovf
            fe_rst  <= 1'b1; fe_in_v <= 1'b0; fe_in_p <= 8'd0;
            repeat (4) @(posedge clk);
            fe_rst  <= 1'b0;
            for (int y = 0; y < 84; y++) begin
                for (int x = 0; x < 104; x++) begin
                    @(posedge clk);
                    fe_in_v <= 1'b1;
                    fe_in_p <= ((x ^ y) & 1) ? 8'd200 : 8'd20;
                end
            end
            @(posedge clk);
            fe_in_v <= 1'b0;
            cyc_b = 0;
            @(posedge clk);
            while (fe_busy && cyc_b < 2000) begin
                @(posedge clk);
                cyc_b++;
            end
            if (fe_busy || fe_arb_ovf !== 4'b0000 || fe_kp_ovf !== 4'b0000) c_err++;
            if (c_err == 0) begin
                $display("PASS (Check 1): rbrief_fast II=1 (4/4 burst) + shared orb_frontend_top arb_ovf=0 kp_ovf=0");
                pass_cnt++;
            end else begin
                $display("FAIL (Check 1): c_err=%0d rx=%0d err_b=%0d busy=%b arb=%b kp=%b",
                         c_err, rx_b, err_b, fe_busy, fe_arb_ovf, fe_kp_ovf);
                fail_cnt++;
            end
        end

        // ====================================================================
        // Check 7 (POST_FIX): orb_match_top SW abort, busy cfg guard, clamp
        // ====================================================================
        begin : g_chk7
            int rx_m, saw_l, cyc;
            logic [31:0] m_hold_d;
            logic        m_hold_l;
            logic [63:0] q_meta0, q_meta1, t_meta;
            c_err        = 0;
            mat_aresetn  = 1'b0;
            mat_s_tvalid = 1'b0;
            mat_m_tready = 1'b1;
            repeat (5) @(posedge clk);
            mat_aresetn <= 1'b1;
            repeat (3) @(posedge clk);

            // 7a: SW abort mid-S_LIM
            mat_write(6'h04, 32'd2);
            mat_write(6'h08, 32'd1);
            mat_write(6'h00, 32'd1); // start
            for (int k = 0; k < 5; k++) mat_send_word(64'd200);
            mat_write(6'h00, 32'd2); // CTRL[1]=abort
            mat_read(6'h00, reg_v);
            if (reg_v[0] !== 1'b0) begin
                $display("FAIL (Check 7a): matcher stayed busy after S_LIM abort CTRL=%08x", reg_v);
                c_err++;
            end

            // 7c: busy config overwrite protection -> completes exact 3 beats despite mid-flight writes
            mat_write(6'h04, 32'd2);
            mat_write(6'h08, 32'd3);
            mat_write(6'h0C, 32'd50);
            mat_write(6'h10, 32'd3);
            mat_write(6'h00, 32'd1); // start (latches nt=2, nq=3, th=50, flags=3)
            mat_write(6'h04, 32'd99);
            mat_write(6'h08, 32'd99);
            mat_write(6'h0C, 32'd0);

            for (int k = 0; k < 257; k++) mat_send_word(64'(k));
            t_meta = {1'b1, 4'd0, 3'd0, 16'd0, 20'(10*256), 20'(10*256)};
            for (int t = 0; t < 2; t++) begin
                mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0);
                mat_send_word(t_meta);
            end
            q_meta0 = {4'd0, 20'(100*256), 20'(10*256), 20'(10*256)};
            q_meta1 = {1'b1, 1'b0, 8'd0, 3'd3, 3'd0, 16'd2, 16'd0, 16'd0};
            for (int q = 0; q < 3; q++) begin
                mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0);
                mat_send_word(q_meta0);
                mat_send_word(q_meta1);
            end
            rx_m = 0; saw_l = 0; cyc = 0;
            while (saw_l == 0 && cyc < 5000) begin
                @(posedge clk);
                if (mat_m_tvalid && mat_m_tready) begin
                    if (mat_m_tlast) saw_l = 1;
                    rx_m++;
                end
                cyc++;
            end
            if (rx_m != 3 || saw_l != 1) begin
                $display("FAIL (Check 7c): busy cfg overwrite broke active run (rx=%0d last=%0d)", rx_m, saw_l);
                c_err++;
            end

            // 7b: SW abort mid-S_WB under backpressure
            mat_write(6'h04, 32'd2);
            mat_write(6'h08, 32'd3);
            mat_write(6'h0C, 32'd50);
            mat_write(6'h10, 32'd3);
            mat_write(6'h00, 32'd1);
            for (int k = 0; k < 257; k++) mat_send_word(64'(k));
            for (int t = 0; t < 2; t++) begin
                mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0);
                mat_send_word(t_meta);
            end
            for (int q = 0; q < 3; q++) begin
                mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0);
                mat_send_word(q_meta0);
                mat_send_word(q_meta1);
            end

            cyc = 0;
            while (!mat_m_tvalid && cyc < 5000) begin @(posedge clk); cyc++; end
            if (!mat_m_tvalid || mat_m_tlast) begin
                $display("FAIL (Check 7b): did not enter mid-S_WB (v=%b l=%b)", mat_m_tvalid, mat_m_tlast);
                c_err++;
            end else begin
                mat_m_tready <= 1'b0;
                @(posedge clk);
                m_hold_d = mat_m_tdata;
                m_hold_l = mat_m_tlast;
                mat_write(6'h00, 32'd2); // SW abort while !m_tready
                for (int k = 0; k < 4; k++) begin
                    @(posedge clk);
                    if (!mat_m_tvalid || mat_m_tdata !== m_hold_d || mat_m_tlast !== m_hold_l) begin
                        $display("FAIL (Check 7b): m_axis unstable during abort backpressure cyc=%0d", k);
                        c_err++;
                    end
                end
                saw_l = 0;
                mat_m_tready <= 1'b1;
                cyc = 0;
                while ((mat_m_tvalid || cyc < 5) && cyc < 100) begin
                    @(posedge clk);
                    if (mat_m_tvalid && mat_m_tready && mat_m_tlast) saw_l++;
                    cyc++;
                end
                if (saw_l != 1) begin
                    $display("FAIL (Check 7b): expected 1 closing TLAST, got %0d", saw_l);
                    c_err++;
                end
                mat_read(6'h00, reg_v);
                if (reg_v[0] !== 1'b0) begin
                    $display("FAIL (Check 7b): matcher still busy after abort CTRL=%08x", reg_v);
                    c_err++;
                end
            end

            // 7c completion check + 7d clamp flag: start clean run n_train=9000 -> CTRL[2]=1, then abort
            mat_write(6'h04, 32'd9000);
            mat_write(6'h08, 32'd1);
            mat_write(6'h0C, 32'd50);
            mat_write(6'h00, 32'd1);
            mat_read(6'h00, reg_v);
            if (reg_v[2] !== 1'b1 || reg_v[0] !== 1'b1) begin
                $display("FAIL (Check 7d): expected cfg_clamp=1 & busy=1, got CTRL=%08x", reg_v);
                c_err++;
            end
            mat_write(6'h00, 32'd2); // abort

            // 7e-1: N_TRAIN upper-bit overflow -> cfg_clamp=1 & busy=1
            mat_write(6'h04, 32'h0001_0001);
            mat_write(6'h08, 32'd1);
            mat_write(6'h0C, 32'd50);
            mat_write(6'h00, 32'd1);
            mat_read(6'h00, reg_v);
            if (reg_v[2] !== 1'b1 || reg_v[0] !== 1'b1) begin
                $display("FAIL (Check 7e-1): expected cfg_clamp=1 & busy=1 for N_TRAIN=0x10001, got CTRL=%08x", reg_v);
                c_err++;
            end
            mat_write(6'h00, 32'd2); // abort

            // 7e-2: N_QUERY upper-bit overflow -> cfg_clamp=1 & busy=1
            mat_write(6'h04, 32'd1);
            mat_write(6'h08, 32'h0002_0001);
            mat_write(6'h0C, 32'd50);
            mat_write(6'h00, 32'd1);
            mat_read(6'h00, reg_v);
            if (reg_v[2] !== 1'b1 || reg_v[0] !== 1'b1) begin
                $display("FAIL (Check 7e-2): expected cfg_clamp=1 & busy=1 for N_QUERY=0x20001, got CTRL=%08x", reg_v);
                c_err++;
            end
            mat_write(6'h00, 32'd2); // abort

            // 7e-3: TH_DIST upper-bit overflow (0x205=517) -> cfg_clamp=1, clamped to 256 (NOT wrapped to 5)
            q_meta1 = {1'b1, 1'b0, 8'd0, 3'd3, 3'd0, 16'd1, 16'd0, 16'd0};
            mat_write(6'h04, 32'd1);
            mat_write(6'h08, 32'd1);
            mat_write(6'h0C, 32'h0000_0205);
            mat_write(6'h10, 32'd1);
            mat_write(6'h00, 32'd1);
            mat_read(6'h00, reg_v);
            if (reg_v[2] !== 1'b1) begin
                $display("FAIL (Check 7e-3): expected cfg_clamp=1 for TH_DIST=0x205, got CTRL=%08x", reg_v);
                c_err++;
            end
            for (int k = 0; k < 257; k++) mat_send_word(64'd200);
            mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(t_meta);
            mat_send_word(64'h03FF); mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(q_meta0); mat_send_word(q_meta1);
            rx_m = 0; saw_l = 0; cyc = 0;
            while (saw_l == 0 && cyc < 2000) begin
                @(posedge clk);
                if (mat_m_tvalid && mat_m_tready) begin
                    if (mat_m_tdata !== {16'd10, 16'd0}) begin
                        $display("FAIL (Check 7e-3): expected {10,0} (clamped to 256), got %08x", mat_m_tdata);
                        c_err++;
                    end
                    if (mat_m_tlast) saw_l = 1;
                    rx_m++;
                end
                cyc++;
            end
            if (rx_m != 1 || saw_l != 1) begin
                $display("FAIL (Check 7e-3): rx_m=%0d saw_l=%0d", rx_m, saw_l);
                c_err++;
            end
            reg_v = 32'd1; cyc = 0;
            while ((reg_v[0] || !reg_v[1]) && cyc < 50) begin
                mat_read(6'h00, reg_v);
                cyc++;
            end
            if (reg_v[0] !== 1'b0 || reg_v[1] !== 1'b1 || reg_v[2] !== 1'b1) begin
                $display("FAIL (Check 7e-3): post-run CTRL=%08x exp busy=0 done=1 clamp=1", reg_v);
                c_err++;
            end

            // 7e-4: TH_DIST=511 (DIST_NONE) -> cfg_clamp=1, clamped to 256 (does NOT falsely match DIST_NONE)
            mat_write(6'h04, 32'd1);
            mat_write(6'h08, 32'd1);
            mat_write(6'h0C, 32'd511);
            mat_write(6'h10, 32'd1);
            mat_write(6'h00, 32'd1);
            mat_read(6'h00, reg_v);
            if (reg_v[2] !== 1'b1) begin
                $display("FAIL (Check 7e-4): expected cfg_clamp=1 for TH_DIST=511, got CTRL=%08x", reg_v);
                c_err++;
            end
            for (int k = 0; k < 257; k++) mat_send_word(64'd200);
            mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word({1'b0, t_meta[62:0]});
            mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(q_meta0); mat_send_word(q_meta1);
            rx_m = 0; saw_l = 0; cyc = 0;
            while (saw_l == 0 && cyc < 2000) begin
                @(posedge clk);
                if (mat_m_tvalid && mat_m_tready) begin
                    if (mat_m_tdata !== {16'd511, 16'hFFFF}) begin
                        $display("FAIL (Check 7e-4): expected {511,FFFF}, got %08x", mat_m_tdata);
                        c_err++;
                    end
                    if (mat_m_tlast) saw_l = 1;
                    rx_m++;
                end
                cyc++;
            end
            if (rx_m != 1 || saw_l != 1) begin
                $display("FAIL (Check 7e-4): rx_m=%0d saw_l=%0d", rx_m, saw_l);
                c_err++;
            end
            mat_read(6'h14, reg_v);
            if (reg_v !== 32'd0) begin
                $display("FAIL (Check 7e-4): expected N_MATCHES=0, got %0d", reg_v);
                c_err++;
            end

            // Clean post-abort recovery run (nt=1, nq=1 -> 1 valid match output beat, cfg_clamp=0)
            mat_write(6'h04, 32'd1);
            mat_write(6'h08, 32'd1);
            mat_write(6'h0C, 32'd50);
            mat_write(6'h10, 32'd1);
            mat_write(6'h00, 32'd1);
            for (int k = 0; k < 257; k++) mat_send_word(64'd200);
            mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(t_meta);
            q_meta1 = {1'b1, 1'b0, 8'd0, 3'd3, 3'd0, 16'd1, 16'd0, 16'd0};
            mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(64'd0); mat_send_word(q_meta0); mat_send_word(q_meta1);
            rx_m = 0; saw_l = 0; cyc = 0;
            while (saw_l == 0 && cyc < 2000) begin
                @(posedge clk);
                if (mat_m_tvalid && mat_m_tready) begin
                    if (mat_m_tdata[15:0] !== 16'd0) begin
                        $display("FAIL (Check 7e recovery): got %08x exp idx=0", mat_m_tdata);
                        c_err++;
                    end
                    if (mat_m_tlast) saw_l = 1;
                    rx_m++;
                end
                cyc++;
            end
            if (rx_m != 1 || saw_l != 1) begin
                $display("FAIL (Check 7e recovery): rx_m=%0d saw_l=%0d", rx_m, saw_l);
                c_err++;
            end
            mat_read(6'h00, reg_v);
            if (reg_v[2] !== 1'b0) begin
                $display("FAIL (Check 7e recovery): expected cfg_clamp=0 on valid run, got CTRL=%08x", reg_v);
                c_err++;
            end

            if (c_err == 0) begin
                $display("PASS (Check 7): orb_match_top SW abort, busy cfg guard, clamp & recovery");
                pass_cnt++;
            end else begin
                $display("FAIL (Check 7): matcher robustness errors=%0d", c_err);
                fail_cnt++;
            end
        end

        // ====================================================================
        // Check 8 (POST_FIX): EXT_REG_TILE_CFG (0x24) dual-thr & 32x32 gate
        // ====================================================================
        begin : g_chk8
            int          n_dark_off, n_dark_on, l0_dark_on;
            int          n_hi_off, l0_hi_off, n_hi_on, l0_hi_on, n_mid, l0_mid, n_recov, l0_recov;
            int          tile_cnt [0:3];
            logic [31:0] err_v;

            c_err = 0;
            // 8a: Reset default == 0, reserved [31:17] mask to 0
            ip_read(6'h24, reg_v);
            if (reg_v !== 32'd0) begin
                $display("FAIL (Check 8a): TILE_CFG reset=%08x exp 0", reg_v);
                c_err++;
            end
            ip_write(6'h24, 32'hFFFF_FFFF);
            ip_read(6'h24, reg_v);
            if (reg_v !== 32'h0001_FFFF) begin
                $display("FAIL (Check 8a): TILE_CFG mask=%08x exp 0001ffff", reg_v);
                c_err++;
            end

            // 8b: Dark-tile rescue (contrast=12: < thr_hi=20, > thr_lo=7; max_hi=4, max_lo=2)
            ip_write(6'h04, 32'd20);
            ip_write(6'h24, 32'd0);
            ip_run_dot_frame(100, 112, 0, 32'd0, n_dark_off, l0_dark_on, tile_cnt[0], tile_cnt[1], tile_cnt[2], tile_cnt[3]);
            if (n_dark_off !== 0) begin
                $display("FAIL (Check 8b): dark frame with en=0 produced %0d recs (exp 0)", n_dark_off);
                c_err++;
            end

            ip_write(6'h24, {15'd0, 1'b1, 4'd4, 4'd2, 8'd7});
            ip_run_dot_frame(100, 112, 0, 32'd0, n_dark_on, l0_dark_on, tile_cnt[0], tile_cnt[1], tile_cnt[2], tile_cnt[3]);
            ip_read(6'h20, err_v);
            if (n_dark_on <= 0 || l0_dark_on != 8 ||
                tile_cnt[0] > 2 || tile_cnt[1] > 2 || tile_cnt[2] > 2 || tile_cnt[3] > 2 ||
                err_v !== 32'd0) begin
                $display("FAIL (Check 8b): dark rescue n=%0d l0=%0d tiles=[%0d,%0d,%0d,%0d] err=%08x",
                         n_dark_on, l0_dark_on, tile_cnt[0], tile_cnt[1], tile_cnt[2], tile_cnt[3], err_v);
                c_err++;
            end

            // 8c: High-contrast tile cap (contrast=220: max_hi=2, max_lo=1)
            ip_write(6'h24, 32'd0);
            ip_run_dot_frame(20, 240, 0, 32'd0, n_hi_off, l0_hi_off, tile_cnt[0], tile_cnt[1], tile_cnt[2], tile_cnt[3]);
            if (l0_hi_off <= 8) begin
                $display("FAIL (Check 8c): baseline high-contrast l0=%0d expected > 8", l0_hi_off);
                c_err++;
            end

            ip_write(6'h24, {15'd0, 1'b1, 4'd2, 4'd1, 8'd7});
            ip_run_dot_frame(20, 240, 0, 32'd0, n_hi_on, l0_hi_on, tile_cnt[0], tile_cnt[1], tile_cnt[2], tile_cnt[3]);
            ip_read(6'h20, err_v);
            if (l0_hi_on >= l0_hi_off || l0_hi_on != 8 ||
                tile_cnt[0] > 2 || tile_cnt[1] > 2 || tile_cnt[2] > 2 || tile_cnt[3] > 2 ||
                err_v !== 32'd0) begin
                $display("FAIL (Check 8c): tile cap n=%0d l0=%0d(base=%0d) tiles=[%0d,%0d,%0d,%0d] err=%08x",
                         n_hi_on, l0_hi_on, l0_hi_off, tile_cnt[0], tile_cnt[1], tile_cnt[2], tile_cnt[3], err_v);
                c_err++;
            end

            // 8d: Mid-frame TILE_CFG write isolation + disable recovery
            ip_write(6'h24, 32'd0);
            ip_run_dot_frame(20, 240, 1, {15'd0, 1'b1, 4'd1, 4'd0, 8'd7}, n_mid, l0_mid, tile_cnt[0], tile_cnt[1], tile_cnt[2], tile_cnt[3]);
            ip_write(6'h24, 32'd0);
            ip_run_dot_frame(20, 240, 0, 32'd0, n_recov, l0_recov, tile_cnt[0], tile_cnt[1], tile_cnt[2], tile_cnt[3]);
            if (l0_mid !== l0_hi_off || l0_recov !== l0_hi_off || n_mid !== n_hi_off || n_recov !== n_hi_off) begin
                $display("FAIL (Check 8d): mid_l0=%0d recov_l0=%0d exp=%0d", l0_mid, l0_recov, l0_hi_off);
                c_err++;
            end

            // 8e: Lenient high cap (max_hi=0 -> HI_LENIENT_CAP=32) admits all high-contrast dots
            ip_write(6'h24, {15'd0, 1'b1, 4'd0, 4'd2, 8'd7});
            ip_run_dot_frame(20, 240, 0, 32'd0, n_hi_on, l0_hi_on, tile_cnt[0], tile_cnt[1], tile_cnt[2], tile_cnt[3]);
            ip_read(6'h20, err_v);
            if (l0_hi_on !== l0_hi_off || err_v !== 32'd0) begin
                $display("FAIL (Check 8e): lenient max_hi=0 l0=%0d exp=%0d err=%08x", l0_hi_on, l0_hi_off, err_v);
                c_err++;
            end

            if (c_err == 0) begin
                $display("PASS (Check 8): EXT_REG_TILE_CFG=0x24 dark rescue (l0=%0d), cap (l0=%0d), lenient max_hi=0 (l0=%0d), mid-wr isolation",
                         l0_dark_on, l0_hi_off, l0_hi_on);
                pass_cnt++;
            end else begin
                $display("FAIL (Check 8): TILE_CFG errors=%0d", c_err);
                fail_cnt++;
            end
            $fflush();
        end

        // ====================================================================
        // Check 9 (POST_FIX): orb_tile_gate P1 lenient HI cap=32 & running-max LO
        // ====================================================================
        begin : g_chk9
            int          hi_adm, hi_drop;
            logic [5:0]  lo_pat;
            int          lo_sc8 [0:5];
            int          k;

            c_err   = 0;
            hi_adm  = 0;
            hi_drop = 0;
            lo_pat  = 6'd0;

            tg_rst     = 1'b1;
            tg_tile_en = 1'b1;
            tg_max_hi  = 4'd0;   // lenient cap = 32
            tg_max_lo  = 4'd2;   // 2 base + up to 2 running-max upgrades (2*max_lo = 4)
            tg_in_v    = 1'b0;
            repeat (3) @(posedge clk);
            @(negedge clk);
            tg_rst = 1'b0;

            // 9a: Stream 36 is_hi=1 candidates in tile (tx=0, ty=0) across rows 0..31
            for (k = 0; k < 36; k++) begin
                tg_in_v     = 1'b1;
                tg_in_is_hi = 1'b1;
                tg_in_kp    = {12'(100 + k), 12'(k % 32), 12'(k % 16)};
                @(posedge clk);
                #1;
                if (tg_out_v) hi_adm++; else hi_drop++;
                @(negedge clk);
            end
            tg_in_v = 1'b0;

            if (hi_adm !== 32 || hi_drop !== 4) begin
                $display("FAIL (Check 9a): lenient hi_cap=32 got adm=%0d drop=%0d (exp 32/4)", hi_adm, hi_drop);
                c_err++;
            end

            // 9b: Advance to ty=1 (y=32..63 -> new_row reset), verify running-max LO bit pattern 6'b110110
            lo_sc8[0] = 10;  // admit #1 (under cap)
            lo_sc8[1] = 12;  // admit #2 (hits max_lo=2, best=12)
            lo_sc8[2] = 11;  // DROP (<= best=12)
            lo_sc8[3] = 25;  // admit #3 (beats 12, best=25)
            lo_sc8[4] = 40;  // admit #4 (beats 25, hits 2*max_lo=4)
            lo_sc8[5] = 50;  // DROP (hits 2*max_lo=4)

            for (k = 0; k < 6; k++) begin
                tg_in_v     = 1'b1;
                tg_in_is_hi = 1'b0;
                tg_in_kp    = {lo_sc8[k][7:0], 4'd0, 12'(32 + k * 4), 12'd4};
                @(posedge clk);
                #1;
                lo_pat[5 - k] = tg_out_v;
                @(negedge clk);
            end
            tg_in_v = 1'b0;

            if (lo_pat !== 6'b110110) begin
                $display("FAIL (Check 9b): running-max LO pat=%b (exp 110110)", lo_pat);
                c_err++;
            end

            if (c_err == 0) begin
                $display("PASS (Check 9): orb_tile_gate P1 lenient hi_cap=32 (%0d/%0d) & running-max LO pat=%b",
                         hi_adm, hi_adm + hi_drop, lo_pat);
                pass_cnt++;
            end else begin
                $display("FAIL (Check 9): orb_tile_gate P1 errors=%0d", c_err);
                fail_cnt++;
            end
            $fflush();
        end
`endif

        $display("SUMMARY tb_frontend_fixes: PASS=%0d FAIL=%0d", pass_cnt, fail_cnt);
        if (fail_cnt == 0) $display("TB_RESULT: PASS");
        else               $display("TB_RESULT: FAIL");
        $finish;
    end

endmodule

`default_nettype wire
