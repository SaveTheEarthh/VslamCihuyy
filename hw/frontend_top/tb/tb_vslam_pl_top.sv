// ============================================================================
// tb_vslam_pl_top.sv
// Self-checking end-to-end testbench for vslam_pl_top (unified PL Frontend):
//   Phase 1 : AXI4-Lite 1-to-2 decoder & R/W register check (0x000 Extractor,
//             0x100 Matcher), AMBA AW-first & W-first staggered writes, zero cross-talk.
//   Phase 2 : Mid-frame AXI reset recovery during Extractor streaming.
//   Phase 3 : Full Frame 0 extraction (32b pixel AXIS with bubbles -> 64b
//             Buffer-A AXIS with backpressure) bit-exact vs vslam_pl_golden.py.
//   Phase 4 : Back-to-back Frame 1 extraction via AXI-Lite start (NO reset).
//   Phase 5 : Direct RTL-to-RTL Matching (Frame 1 RTL records -> train,
//             Frame 0 RTL records -> query, Q11.8 coords + ratio_lim[257])
//             -> 32b match AXIS bit-exact vs pl_match_exp.hex + dumps hex.
// ============================================================================
`timescale 1ns/1ps

module tb_vslam_pl_top;

    localparam int          PIX_W         = vslam_cfg_pkg::AXIS_PIX_W;
    localparam int          IMG_W         = vslam_cfg_pkg::PL_SIM_IMG_W;
    localparam int          IMG_H         = vslam_cfg_pkg::PL_SIM_IMG_H;
    localparam int          FRAME_PIX     = IMG_W * IMG_H;
    localparam int          BYTES_BEAT    = PIX_W / 8;
    localparam int          FRAME_BEATS   = FRAME_PIX / BYTES_BEAT;
    localparam int          MAX_REC       = 1 << vslam_cfg_pkg::REC_AW;
    localparam int          MAX_REC_WORDS = 8 + 5 * MAX_REC;
    localparam int          MAX_MSTREAM   = 257 + 11 * MAX_REC;
    localparam logic [63:0] EXP_HDR0      = {16'd0, vslam_cfg_pkg::FMT_VER, vslam_cfg_pkg::MAGIC_ORBK};

    logic clk = 1'b0;
    always #5 clk = ~clk;

    logic        aresetn = 1'b0;
    logic [11:0] awaddr = 12'd0, araddr = 12'd0;
    logic        awvalid = 1'b0, wvalid = 1'b0, bready = 1'b0;
    logic        arvalid = 1'b0, rready = 1'b0;
    logic [31:0] wdata = 32'd0;
    logic [3:0]  wstrb = 4'hF;
    logic        awready, wready, bvalid, arready, rvalid;
    logic [1:0]  bresp, rresp;
    logic [31:0] rdata;

    logic [PIX_W-1:0] s_pix_tdata = '0;
    logic             s_pix_tvalid = 1'b0, s_pix_tready;
    logic             s_pix_tlast  = 1'b0;
    logic [63:0]      m_rec_tdata;
    logic             m_rec_tvalid, m_rec_tready = 1'b1, m_rec_tlast;

    logic [63:0]      s_mat_tdata = 64'd0;
    logic             s_mat_tvalid = 1'b0, s_mat_tready;
    logic [31:0]      m_mat_tdata;
    logic             m_mat_tvalid, m_mat_tready = 1'b1, m_mat_tlast;

    vslam_pl_top #(
        .S_DATA_W         (PIX_W),
        .FIFO_DEPTH       (vslam_cfg_pkg::IN_FIFO_DEPTH),
        .IMG_W            (IMG_W),
        .IMG_H            (IMG_H),
        .ROUND            (vslam_cfg_pkg::PYR_ROUND),
        .ENABLE_EXTRACTOR (vslam_cfg_pkg::ENABLE_EXTRACTOR),
        .N_SECT           (vslam_cfg_pkg::N_SECT),
        .KP_FIFO_AW       (vslam_cfg_pkg::KP_FIFO_AW),
        .OUT_FIFO_AW      (vslam_cfg_pkg::OUT_FIFO_AW),
        .REC_AW           (vslam_cfg_pkg::REC_AW),
        .MAGIC_ORBK       (vslam_cfg_pkg::MAGIC_ORBK),
        .FMT_VER          (vslam_cfg_pkg::FMT_VER),
        .PATTERN_FILE     (vslam_cfg_pkg::PATTERN_FILE)
    ) dut (
        .aclk                (clk),
        .aresetn             (aresetn),
        .s_axi_awaddr        (awaddr),
        .s_axi_awvalid       (awvalid),
        .s_axi_awready       (awready),
        .s_axi_wdata         (wdata),
        .s_axi_wstrb         (wstrb),
        .s_axi_wvalid        (wvalid),
        .s_axi_wready        (wready),
        .s_axi_bresp         (bresp),
        .s_axi_bvalid        (bvalid),
        .s_axi_bready        (bready),
        .s_axi_araddr        (araddr),
        .s_axi_arvalid       (arvalid),
        .s_axi_arready       (arready),
        .s_axi_rdata         (rdata),
        .s_axi_rresp         (rresp),
        .s_axi_rvalid        (rvalid),
        .s_axi_rready        (rready),
        .s_axis_pix_tdata    (s_pix_tdata),
        .s_axis_pix_tvalid   (s_pix_tvalid),
        .s_axis_pix_tready   (s_pix_tready),
        .s_axis_pix_tlast    (s_pix_tlast),
        .m_axis_rec_tdata    (m_rec_tdata),
        .m_axis_rec_tvalid   (m_rec_tvalid),
        .m_axis_rec_tready   (m_rec_tready),
        .m_axis_rec_tlast    (m_rec_tlast),
        .s_axis_match_tdata  (s_mat_tdata),
        .s_axis_match_tvalid (s_mat_tvalid),
        .s_axis_match_tready (s_mat_tready),
        .m_axis_match_tdata  (m_mat_tdata),
        .m_axis_match_tvalid (m_mat_tvalid),
        .m_axis_match_tready (m_mat_tready),
        .m_axis_match_tlast  (m_mat_tlast)
    );

    int total_err = 0;

    // ---- AXI4-Stream stability monitors -----------------------------------
    logic        rec_chk_en = 1'b0, rec_pv = 1'b0, rec_pr = 1'b0, rec_pl = 1'b0;
    logic [63:0] rec_pd = 64'd0;
    always @(posedge clk) begin
        if (!aresetn || !rec_chk_en) begin
            rec_pv <= 1'b0;
        end else begin
            if (rec_pv && !rec_pr) begin
                if (!m_rec_tvalid || m_rec_tdata !== rec_pd || m_rec_tlast !== rec_pl) begin
                    $display("ERR: m_axis_rec violated AXIS stability while !tready");
                    total_err++;
                end
            end
            rec_pv <= m_rec_tvalid;
            rec_pr <= m_rec_tready;
            rec_pd <= m_rec_tdata;
            rec_pl <= m_rec_tlast;
        end
    end

    logic        mat_chk_en = 1'b0, mat_pv = 1'b0, mat_pr = 1'b0, mat_pl = 1'b0;
    logic [31:0] mat_pd = 32'd0;
    always @(posedge clk) begin
        if (!aresetn || !mat_chk_en) begin
            mat_pv <= 1'b0;
        end else begin
            if (mat_pv && !mat_pr) begin
                if (!m_mat_tvalid || m_mat_tdata !== mat_pd || m_mat_tlast !== mat_pl) begin
                    $display("ERR: m_axis_match violated AXIS stability while !tready");
                    total_err++;
                end
            end
            mat_pv <= m_mat_tvalid;
            mat_pr <= m_mat_tready;
            mat_pd <= m_mat_tdata;
            mat_pl <= m_mat_tlast;
        end
    end

    // ---- Memories & dumps --------------------------------------------------
    logic [7:0]  f0_pix       [0:FRAME_PIX-1];
    logic [7:0]  f1_pix       [0:FRAME_PIX-1];
    logic [63:0] f0_exp_rec   [0:5*MAX_REC-1];
    logic [63:0] f1_exp_rec   [0:5*MAX_REC-1];
    logic [63:0] f0_rtl_recs  [0:5*MAX_REC-1];
    logic [63:0] f1_rtl_recs  [0:5*MAX_REC-1];
    logic [63:0] rx_rec_words [0:MAX_REC_WORDS-1];

    logic [15:0] ratio_lim    [0:256];
    logic [31:0] match_exp    [0:MAX_REC-1];
    logic [31:0] counts_mem   [0:10];
    logic [63:0] mstream_buf  [0:MAX_MSTREAM-1];
    logic [31:0] rx_mat_words [0:MAX_REC-1];

    int seed = 32'h2026_1120;

    function automatic int scale_q8(input int lvl);
        case (lvl)
            0:       scale_q8 = 256;
            1:       scale_q8 = 307;
            2:       scale_q8 = 369;
            default: scale_q8 = 442;
        endcase
    endfunction

    // ---- AXI4-Lite master tasks --------------------------------------------
    task automatic axil_write(input logic [11:0] addr, input logic [31:0] data);
        begin
            awaddr  <= addr;
            wdata   <= data;
            wstrb   <= 4'hF;
            awvalid <= 1'b1;
            wvalid  <= 1'b1;
            bready  <= 1'b1;
            @(posedge clk);
            while (!(awready && wready)) @(posedge clk);
            awvalid <= 1'b0;
            wvalid  <= 1'b0;
            while (!bvalid) @(posedge clk);
            bready  <= 1'b0;
        end
    endtask

    task automatic axil_write_aw_first(input logic [11:0] addr, input logic [31:0] data);
        int c, aw_ok, w_ok, b_ok;
        begin
            aw_ok = 0; w_ok = 0; b_ok = 0;
            awaddr  <= addr;
            awvalid <= 1'b1;
            wvalid  <= 1'b0;
            bready  <= 1'b1;
            for (c = 0; c < 16 && !aw_ok; c++) begin
                #1;
                if (awready === 1'b1) begin
                    aw_ok = 1;
                    @(posedge clk);
                end else begin
                    @(posedge clk);
                end
            end
            if (!aw_ok) begin
                $display("ERR: awready stayed 0 on AW-first write");
                total_err++;
            end
            awvalid <= 1'b0;
            repeat (2) @(posedge clk);

            wdata  <= data;
            wstrb  <= 4'hF;
            wvalid <= 1'b1;
            for (c = 0; c < 16 && !w_ok; c++) begin
                #1;
                if (wready === 1'b1) begin
                    w_ok = 1;
                    @(posedge clk);
                end else begin
                    @(posedge clk);
                end
            end
            if (!w_ok) begin
                $display("ERR: wready stayed 0 after AW on AW-first write");
                total_err++;
            end
            wvalid <= 1'b0;

            for (c = 0; c < 16 && !b_ok; c++) begin
                #1;
                if (bvalid === 1'b1) begin
                    b_ok = 1;
                    @(posedge clk);
                end else begin
                    @(posedge clk);
                end
            end
            if (!b_ok) begin
                $display("ERR: bvalid timeout on AW-first write");
                total_err++;
            end
            bready <= 1'b0;
        end
    endtask

    task automatic axil_write_w_first(input logic [11:0] addr, input logic [31:0] data);
        int c, w_ok, aw_ok, b_ok;
        begin
            w_ok = 0; aw_ok = 0; b_ok = 0;
            wdata   <= data;
            wstrb   <= 4'hF;
            wvalid  <= 1'b1;
            awvalid <= 1'b0;
            bready  <= 1'b1;
            for (c = 0; c < 16 && !w_ok; c++) begin
                #1;
                if (wready === 1'b1) begin
                    w_ok = 1;
                    @(posedge clk);
                end else begin
                    @(posedge clk);
                end
            end
            if (!w_ok) begin
                $display("ERR: wready stayed 0 on W-first write");
                total_err++;
            end
            wvalid <= 1'b0;
            repeat (2) @(posedge clk);

            awaddr  <= addr;
            awvalid <= 1'b1;
            for (c = 0; c < 16 && !aw_ok; c++) begin
                #1;
                if (awready === 1'b1) begin
                    aw_ok = 1;
                    @(posedge clk);
                end else begin
                    @(posedge clk);
                end
            end
            if (!aw_ok) begin
                $display("ERR: awready stayed 0 after W on W-first write");
                total_err++;
            end
            awvalid <= 1'b0;

            for (c = 0; c < 16 && !b_ok; c++) begin
                #1;
                if (bvalid === 1'b1) begin
                    b_ok = 1;
                    @(posedge clk);
                end else begin
                    @(posedge clk);
                end
            end
            if (!b_ok) begin
                $display("ERR: bvalid timeout on W-first write");
                total_err++;
            end
            bready <= 1'b0;
        end
    endtask

    task automatic axil_read(input logic [11:0] addr, output logic [31:0] data);
        begin
            araddr  <= addr;
            arvalid <= 1'b1;
            rready  <= 1'b1;
            @(posedge clk);
            while (!arready) @(posedge clk);
            arvalid <= 1'b0;
            while (!rvalid) @(posedge clk);
            data = rdata;
            rready <= 1'b0;
        end
    endtask

    // ---- Frame extraction task ---------------------------------------------
    task automatic run_extract_frame(
        input int          is_f1,
        input logic [31:0] fid,
        input logic [63:0] ts,
        input int          exp_n,
        input int          exp_l0,
        input int          exp_l1,
        input int          exp_l2,
        input int          exp_l3,
        output int         out_err
    );
        int          beat_idx, rx_cnt, rx_last_at, wait_cyc;
        int          base_off [0:3];
        int          rtl_lcnt [0:3];
        int          i, k, lv, dst_rec, exp_words;
        logic [31:0] reg_r, beat_word;
        logic [63:0] exp_h1, exp_h3, exp_h4, rw0, rw1, rw2, rw3, rw4;
        begin
            out_err    = 0;
            exp_words  = 8 + 5 * exp_n;
            base_off[0] = 0;
            base_off[1] = exp_l0;
            base_off[2] = exp_l0 + exp_l1;
            base_off[3] = exp_l0 + exp_l1 + exp_l2;
            for (lv = 0; lv < 4; lv++) rtl_lcnt[lv] = 0;

            axil_write(12'h004, 32'(vslam_cfg_pkg::FAST_THR));
            axil_write(12'h008, fid);
            axil_write(12'h00C, ts[31:0]);
            axil_write(12'h010, ts[63:32]);
            axil_write(12'h000, 32'd1); // start Extractor

            beat_idx   = 0;
            rx_cnt     = 0;
            rx_last_at = -1;
            wait_cyc   = 0;

            while ((beat_idx < FRAME_BEATS || rx_last_at < 0) && wait_cyc < 500000) begin
                // Prepare next 32-bit pixel beat with 10% bubbles
                if (beat_idx < FRAME_BEATS) begin
                    if (!s_pix_tvalid) begin
                        if ((($random(seed) & 32'h7FFFFFFF) % 10) != 0) begin
                            if (is_f1)
                                beat_word = {f1_pix[4*beat_idx+3], f1_pix[4*beat_idx+2], f1_pix[4*beat_idx+1], f1_pix[4*beat_idx]};
                            else
                                beat_word = {f0_pix[4*beat_idx+3], f0_pix[4*beat_idx+2], f0_pix[4*beat_idx+1], f0_pix[4*beat_idx]};
                            s_pix_tdata  <= beat_word;
                            s_pix_tvalid <= 1'b1;
                            s_pix_tlast  <= (beat_idx == FRAME_BEATS - 1);
                        end else begin
                            s_pix_tvalid <= 1'b0;
                            s_pix_tlast  <= 1'b0;
                        end
                    end
                end else begin
                    s_pix_tvalid <= 1'b0;
                    s_pix_tlast  <= 1'b0;
                end

                // Randomize m_axis_rec backpressure (70% ready)
                m_rec_tready <= ((($random(seed) & 32'h7FFFFFFF) % 10) >= 3);

                @(posedge clk);
                if (s_pix_tvalid && s_pix_tready) begin
                    beat_idx++;
                    if (beat_idx < FRAME_BEATS && ((($random(seed) & 32'h7FFFFFFF) % 10) != 0)) begin
                        if (is_f1)
                            beat_word = {f1_pix[4*beat_idx+3], f1_pix[4*beat_idx+2], f1_pix[4*beat_idx+1], f1_pix[4*beat_idx]};
                        else
                            beat_word = {f0_pix[4*beat_idx+3], f0_pix[4*beat_idx+2], f0_pix[4*beat_idx+1], f0_pix[4*beat_idx]};
                        s_pix_tdata  <= beat_word;
                        s_pix_tvalid <= 1'b1;
                        s_pix_tlast  <= (beat_idx == FRAME_BEATS - 1);
                    end else begin
                        s_pix_tvalid <= 1'b0;
                        s_pix_tlast  <= 1'b0;
                    end
                end
                if (m_rec_tvalid && m_rec_tready) begin
                    if (rx_cnt < MAX_REC_WORDS) rx_rec_words[rx_cnt] = m_rec_tdata;
                    if (m_rec_tlast) rx_last_at = rx_cnt;
                    rx_cnt++;
                end
                wait_cyc++;
            end
            s_pix_tvalid <= 1'b0;
            s_pix_tlast  <= 1'b0;
            m_rec_tready <= 1'b1;

            // Wait for CTRL.done_sticky == 1 and busy == 0
            reg_r = 32'd0;
            while ((!reg_r[1] || reg_r[0]) && wait_cyc < 550000) begin
                axil_read(12'h000, reg_r);
                wait_cyc++;
            end
            if (!reg_r[1] || reg_r[0]) begin
                $display("ERR F%0d: timeout/ctrl=%08x", is_f1, reg_r);
                out_err++;
            end

            axil_read(12'h014, reg_r);
            if (reg_r[31:16] !== 16'd0) begin
                $display("ERR F%0d: STATUS n_dropped=%0d", is_f1, reg_r[31:16]);
                out_err++;
            end
            axil_read(12'h018, reg_r);
            if (reg_r !== 32'(FRAME_PIX)) begin
                $display("ERR F%0d: N_PIXELS=%0d exp %0d", is_f1, reg_r, FRAME_PIX);
                out_err++;
            end

            // Header checks
            if (rx_cnt !== exp_words || rx_last_at !== exp_words - 1) begin
                $display("ERR F%0d: rx_cnt=%0d last=%0d exp=%0d", is_f1, rx_cnt, rx_last_at, exp_words);
                out_err++;
            end
            exp_h1 = {32'(exp_n), fid};
            exp_h3 = {16'd0, 16'd0, 16'(IMG_H), 16'(IMG_W)};
            exp_h4 = {exp_l3[15:0], exp_l2[15:0], exp_l1[15:0], exp_l0[15:0]};
            if (rx_rec_words[0] !== EXP_HDR0) begin $display("ERR F%0d h0=%016x", is_f1, rx_rec_words[0]); out_err++; end
            if (rx_rec_words[1] !== exp_h1)   begin $display("ERR F%0d h1=%016x exp=%016x", is_f1, rx_rec_words[1], exp_h1); out_err++; end
            if (rx_rec_words[2] !== ts)       begin $display("ERR F%0d h2=%016x", is_f1, rx_rec_words[2]); out_err++; end
            if (rx_rec_words[3] !== exp_h3)   begin $display("ERR F%0d h3=%016x", is_f1, rx_rec_words[3]); out_err++; end
            if (rx_rec_words[4] !== exp_h4)   begin $display("ERR F%0d h4=%016x exp=%016x", is_f1, rx_rec_words[4], exp_h4); out_err++; end
            if (rx_rec_words[5] !== 64'd0 || rx_rec_words[6] !== 64'd0 || rx_rec_words[7] !== 64'd0) begin
                $display("ERR F%0d h5..h7 non-zero", is_f1);
                out_err++;
            end

            // Record checks per level (exact bit match) + canonical sort into L0..L3
            for (i = 0; i < exp_n; i++) begin
                rw0 = rx_rec_words[8 + i*5 + 0];
                rw1 = rx_rec_words[8 + i*5 + 1];
                rw2 = rx_rec_words[8 + i*5 + 2];
                rw3 = rx_rec_words[8 + i*5 + 3];
                rw4 = rx_rec_words[8 + i*5 + 4];
                lv  = int'(rw4[25:24]);
                dst_rec = base_off[lv] + rtl_lcnt[lv];
                rtl_lcnt[lv]++;
                if (dst_rec >= exp_n) begin
                    $display("ERR F%0d level %0d overflow at rec %0d", is_f1, lv, i);
                    out_err++;
                end else begin
                    for (k = 0; k < 5; k++) begin
                        if (is_f1)
                            f1_rtl_recs[5*dst_rec + k] = rx_rec_words[8 + i*5 + k];
                        else
                            f0_rtl_recs[5*dst_rec + k] = rx_rec_words[8 + i*5 + k];
                    end
                    if (is_f1) begin
                        if (rw0 !== f1_exp_rec[5*dst_rec+0] || rw1 !== f1_exp_rec[5*dst_rec+1] ||
                            rw2 !== f1_exp_rec[5*dst_rec+2] || rw3 !== f1_exp_rec[5*dst_rec+3] ||
                            rw4 !== f1_exp_rec[5*dst_rec+4]) begin
                            if (out_err < 5) $display("ERR F1 rec mismatch lv=%0d idx=%0d", lv, rtl_lcnt[lv]-1);
                            out_err++;
                        end
                    end else begin
                        if (rw0 !== f0_exp_rec[5*dst_rec+0] || rw1 !== f0_exp_rec[5*dst_rec+1] ||
                            rw2 !== f0_exp_rec[5*dst_rec+2] || rw3 !== f0_exp_rec[5*dst_rec+3] ||
                            rw4 !== f0_exp_rec[5*dst_rec+4]) begin
                            if (out_err < 5) $display("ERR F0 rec mismatch lv=%0d idx=%0d", lv, rtl_lcnt[lv]-1);
                            out_err++;
                        end
                    end
                end
            end

            if (rtl_lcnt[0] !== exp_l0 || rtl_lcnt[1] !== exp_l1 ||
                rtl_lcnt[2] !== exp_l2 || rtl_lcnt[3] !== exp_l3) begin
                $display("ERR F%0d lvl counts got=[%0d,%0d,%0d,%0d] exp=[%0d,%0d,%0d,%0d]",
                         is_f1, rtl_lcnt[0], rtl_lcnt[1], rtl_lcnt[2], rtl_lcnt[3],
                         exp_l0, exp_l1, exp_l2, exp_l3);
                out_err++;
            end
        end
    endtask

    int n0, f0_l0, f0_l1, f0_l2, f0_l3;
    int n1, f1_l0, f1_l1, f1_l2, f1_l3, nm_exp;
    int err_f0, err_f1, err_mat, err_axil, err_rst;
    int wp, i, s_idx, m_rx_cnt, m_last_at, m_cyc, fd_out;
    logic [31:0] rd_v;
    logic [63:0] w4_tmp, tm_w, qm0_w, qm1_w;
    int kp_x, kp_y, kp_lvl, kp_val, sc_f;
    logic [15:0] kp_ang;
    logic signed [19:0] fx_q, fy_q;
    logic [19:0] r_q;

    initial begin
        $readmemh("pl_f0_pixels.hex",  f0_pix);
        $readmemh("pl_f1_pixels.hex",  f1_pix);
        $readmemh("pl_f0_exp_rec.hex", f0_exp_rec);
        $readmemh("pl_f1_exp_rec.hex", f1_exp_rec);
        $readmemh("pl_ratio_lim.hex",  ratio_lim);
        $readmemh("pl_match_exp.hex",  match_exp);
        $readmemh("pl_counts.hex",     counts_mem);

        n0     = int'(counts_mem[0]);
        f0_l0  = int'(counts_mem[1]);
        f0_l1  = int'(counts_mem[2]);
        f0_l2  = int'(counts_mem[3]);
        f0_l3  = int'(counts_mem[4]);
        n1     = int'(counts_mem[5]);
        f1_l0  = int'(counts_mem[6]);
        f1_l1  = int'(counts_mem[7]);
        f1_l2  = int'(counts_mem[8]);
        f1_l3  = int'(counts_mem[9]);
        nm_exp = int'(counts_mem[10]);

        $display("tb_vslam_pl_top: %0dx%0d | F0=%0d F1=%0d | exp_matches=%0d",
                 IMG_W, IMG_H, n0, n1, nm_exp);
        $fflush();

        // ---- Reset ---------------------------------------------------------
        aresetn    = 1'b0;
        rec_chk_en = 1'b0;
        mat_chk_en = 1'b0;
        repeat (6) @(posedge clk);
        aresetn <= 1'b1;
        repeat (2) @(posedge clk);

        // ====================================================================
        // Phase 1: AXI4-Lite 1-to-2 decoder & R/W check
        // ====================================================================
        err_axil = 0;
        axil_read(12'h01C, rd_v);
        if (rd_v !== {16'(IMG_H), 16'(IMG_W)}) begin $display("P1 ERR IMG_DIM=%08x", rd_v); err_axil++; end
        axil_read(12'h004, rd_v);
        if (rd_v !== 32'(vslam_cfg_pkg::FAST_THR)) begin $display("P1 ERR THR def=%0d", rd_v); err_axil++; end
        axil_write(12'h004, 32'd25);
        axil_write_aw_first(12'h008, 32'h1234_5678);
        axil_write(12'h00C, 32'hDEAD_BEEF);
        axil_write(12'h010, 32'hCAFE_0001);
        axil_write(12'h104, 32'd111);
        axil_write(12'h108, 32'd222);
        axil_write_w_first(12'h10C, 32'd50);
        axil_write(12'h110, 32'd3);

        axil_read(12'h008, rd_v);
        if (rd_v !== 32'h1234_5678) begin $display("P1 ERR EXT FRAME_ID=%08x", rd_v); err_axil++; end
        axil_read(12'h104, rd_v);
        if (rd_v !== 32'd111) begin $display("P1 ERR MAT N_TRAIN=%0d", rd_v); err_axil++; end
        axil_read(12'h108, rd_v);
        if (rd_v !== 32'd222) begin $display("P1 ERR MAT N_QUERY=%0d", rd_v); err_axil++; end
        axil_read(12'h10C, rd_v);
        if (rd_v !== 32'd50) begin $display("P1 ERR MAT TH_DIST=%0d", rd_v); err_axil++; end
        axil_write(12'h004, 32'(vslam_cfg_pkg::FAST_THR));
        total_err += err_axil;
        $display("Phase 1 (AXI-Lite 1-to-2 decode + AW-first/W-first): err=%0d", err_axil);
        $fflush();

        // ====================================================================
        // Phase 2: Mid-frame reset recovery
        // ====================================================================
        err_rst = 0;
        axil_write(12'h008, 32'd999);
        axil_write(12'h000, 32'd1);
        repeat (5) @(posedge clk);
        for (i = 0; i < 500; i++) begin
            s_pix_tdata  <= {f0_pix[4*i+3], f0_pix[4*i+2], f0_pix[4*i+1], f0_pix[4*i]};
            s_pix_tvalid <= 1'b1;
            @(posedge clk);
        end
        s_pix_tvalid <= 1'b0;
        aresetn      <= 1'b0;
        repeat (5) @(posedge clk);
        aresetn      <= 1'b1;
        repeat (2) @(posedge clk);
        axil_read(12'h000, rd_v);
        if (rd_v !== 32'd0) begin $display("P2 ERR ext CTRL=%08x", rd_v); err_rst++; end
        axil_read(12'h100, rd_v);
        if (rd_v !== 32'd0) begin $display("P2 ERR mat CTRL=%08x", rd_v); err_rst++; end
        if (m_rec_tvalid !== 1'b0 || m_mat_tvalid !== 1'b0) begin
            $display("P2 ERR tvalid high after reset");
            err_rst++;
        end
        total_err += err_rst;
        $display("Phase 2 (mid-frame reset recovery): err=%0d", err_rst);
        $fflush();

        // Enable AXIS protocol stability monitors for clean streaming runs
        rec_chk_en <= 1'b1;
        mat_chk_en <= 1'b1;
        @(posedge clk);

        // ====================================================================
        // Phase 3: Frame 0 Extraction (NO further resets after this)
        // ====================================================================
        run_extract_frame(0, 32'd100, 64'h0000_0001_0000_1000,
                          n0, f0_l0, f0_l1, f0_l2, f0_l3, err_f0);
        total_err += err_f0;
        $display("Phase 3 (Frame 0 RTL extract -> Buffer-A AXIS): n=%0d err=%0d", n0, err_f0);
        $fflush();

        // ====================================================================
        // Phase 4: Back-to-back Frame 1 Extraction (start via AXI-Lite ONLY)
        // ====================================================================
        run_extract_frame(1, 32'd101, 64'h0000_0001_0000_2000,
                          n1, f1_l0, f1_l1, f1_l2, f1_l3, err_f1);
        total_err += err_f1;
        $display("Phase 4 (Frame 1 back-to-back RTL extract): n=%0d err=%0d", n1, err_f1);
        $fflush();

        // Dump RTL records for vslam_pl_golden.py plot
        fd_out = $fopen("hw_pl_f0_rec.hex", "w");
        for (i = 0; i < 5 * n0; i++) $fdisplay(fd_out, "%016x", f0_rtl_recs[i]);
        $fclose(fd_out);
        fd_out = $fopen("hw_pl_f1_rec.hex", "w");
        for (i = 0; i < 5 * n1; i++) $fdisplay(fd_out, "%016x", f1_rtl_recs[i]);
        $fclose(fd_out);

        // ====================================================================
        // Phase 5: Direct RTL-to-RTL Matching (F1 Train, F0 Query -> Matcher)
        // ====================================================================
        wp = 0;
        for (i = 0; i < 257; i++) begin
            mstream_buf[wp] = 64'(ratio_lim[i]);
            wp++;
        end
        r_q = 20'(vslam_cfg_pkg::MATCH_WIN_R * 256);

        // Pack Train records from actual Frame 1 RTL output
        for (i = 0; i < n1; i++) begin
            mstream_buf[wp + 0] = f1_rtl_recs[5*i + 0];
            mstream_buf[wp + 1] = f1_rtl_recs[5*i + 1];
            mstream_buf[wp + 2] = f1_rtl_recs[5*i + 2];
            mstream_buf[wp + 3] = f1_rtl_recs[5*i + 3];
            w4_tmp = f1_rtl_recs[5*i + 4];
            kp_x   = int'(w4_tmp[11:0]);
            kp_y   = int'(w4_tmp[23:12]);
            kp_lvl = int'(w4_tmp[25:24]);
            kp_val = int'(w4_tmp[27]);
            kp_ang = w4_tmp[59:44];
            sc_f   = scale_q8(kp_lvl);
            fx_q   = 20'(kp_x * sc_f);
            fy_q   = 20'(kp_y * sc_f);
            tm_w   = {kp_val[0], 4'd0, 1'b0, kp_lvl[1:0], kp_ang, fy_q, fx_q};
            mstream_buf[wp + 4] = tm_w;
            wp = wp + 5;
        end

        // Pack Query records from actual Frame 0 RTL output
        for (i = 0; i < n0; i++) begin
            mstream_buf[wp + 0] = f0_rtl_recs[5*i + 0];
            mstream_buf[wp + 1] = f0_rtl_recs[5*i + 1];
            mstream_buf[wp + 2] = f0_rtl_recs[5*i + 2];
            mstream_buf[wp + 3] = f0_rtl_recs[5*i + 3];
            w4_tmp = f0_rtl_recs[5*i + 4];
            kp_x   = int'(w4_tmp[11:0]);
            kp_y   = int'(w4_tmp[23:12]);
            kp_lvl = int'(w4_tmp[25:24]);
            kp_val = int'(w4_tmp[27]);
            kp_ang = w4_tmp[59:44];
            sc_f   = scale_q8(kp_lvl);
            fx_q   = 20'(kp_x * sc_f);
            fy_q   = 20'(kp_y * sc_f);
            qm0_w  = {4'd0, r_q, fy_q, fx_q};
            qm1_w  = {kp_val[0], 1'b1, 8'd0, 1'b0, kp_lvl[1:0], 1'b0, kp_lvl[1:0], 16'(n1), 16'd0, kp_ang};
            mstream_buf[wp + 4] = qm0_w;
            mstream_buf[wp + 5] = qm1_w;
            wp = wp + 6;
        end

        axil_write(12'h104, 32'(n1));
        axil_write(12'h108, 32'(n0));
        axil_write(12'h10C, 32'(vslam_cfg_pkg::MATCH_TH_DIST));
        axil_write(12'h110, 32'(((vslam_cfg_pkg::MATCH_CHECK_ORIENT & 1) << 1) |
                                (vslam_cfg_pkg::MATCH_ONE_TO_ONE & 1)));
        axil_write(12'h100, 32'd1); // start Matcher

        s_idx     = 0;
        m_rx_cnt  = 0;
        m_last_at = -1;
        m_cyc     = 0;
        while ((s_idx < wp || m_rx_cnt < n0) && m_cyc < 500000) begin
            if (s_idx < wp) begin
                if (!s_mat_tvalid) begin
                    if ((($random(seed) & 32'h7FFFFFFF) % 10) >= 2) begin
                        s_mat_tdata  <= mstream_buf[s_idx];
                        s_mat_tvalid <= 1'b1;
                    end else begin
                        s_mat_tvalid <= 1'b0;
                    end
                end
            end else begin
                s_mat_tvalid <= 1'b0;
            end

            m_mat_tready <= ((($random(seed) & 32'h7FFFFFFF) % 10) >= 3);

            @(posedge clk);
            if (s_mat_tvalid && s_mat_tready) begin
                s_idx++;
                if (s_idx < wp && ((($random(seed) & 32'h7FFFFFFF) % 10) >= 2)) begin
                    s_mat_tdata  <= mstream_buf[s_idx];
                    s_mat_tvalid <= 1'b1;
                end else begin
                    s_mat_tvalid <= 1'b0;
                end
            end
            if (m_mat_tvalid && m_mat_tready) begin
                if (m_rx_cnt < MAX_REC) rx_mat_words[m_rx_cnt] = m_mat_tdata;
                if (m_mat_tlast) m_last_at = m_rx_cnt;
                m_rx_cnt++;
            end
            m_cyc++;
        end
        s_mat_tvalid <= 1'b0;
        m_mat_tready <= 1'b1;

        rd_v = 32'd0;
        while ((!rd_v[1] || rd_v[0]) && m_cyc < 550000) begin
            axil_read(12'h100, rd_v);
            m_cyc++;
        end
        axil_read(12'h114, rd_v);

        err_mat = 0;
        if (int'(rd_v[15:0]) !== nm_exp || m_rx_cnt !== n0 || m_last_at !== n0 - 1) begin
            $display("P5 ERR counts: nm=%0d(exp %0d) rx=%0d(exp %0d) last=%0d",
                     rd_v[15:0], nm_exp, m_rx_cnt, n0, m_last_at);
            err_mat++;
        end
        for (i = 0; i < n0; i++) begin
            if (rx_mat_words[i] !== match_exp[i]) begin
                if (err_mat < 10)
                    $display("P5 ERR q%0d: got=%08x exp=%08x", i, rx_mat_words[i], match_exp[i]);
                err_mat++;
            end
        end

        fd_out = $fopen("hw_pl_matches.hex", "w");
        for (i = 0; i < m_rx_cnt; i++) $fdisplay(fd_out, "%08x", rx_mat_words[i]);
        $fclose(fd_out);

        total_err += err_mat;
        $display("Phase 5 (RTL-to-RTL Frame0 vs Frame1 match): matches=%0d/%0d bit-exact err=%0d",
                 rd_v[15:0], nm_exp, err_mat);
        $fflush();

        if (total_err == 0) begin
            $display("TB_RESULT: PASS");
        end else begin
            $display("TB_RESULT: FAIL (%0d errors)", total_err);
        end
        $finish;
    end

endmodule
