// ============================================================================
// tb_vslam_video.sv
// Closed-loop RTL runner for real video frames through vslam_pl_top (104x184):
//   +mode=extract : streams N 32-bit pixel frames (+ TLAST) into Extractor
//                   (0x000) -> writes PL Buffer-A .bin files + checks AXIS/ERR
//   +mode=match   : streams P PS-packed Buffer-B DMA1 jobs into Matcher
//                   (0x100) -> writes 32-bit RTL match hex outputs
// Both modes share a single compiled vslam_pl_top snapshot.
// ============================================================================
`timescale 1ns/1ps
`default_nettype none

module tb_vslam_video;

    localparam int PIX_W       = vslam_cfg_pkg::AXIS_PIX_W;
`ifdef VID_IMG_W
    localparam int IMG_W       = `VID_IMG_W;
`else
    localparam int IMG_W       = 104;
`endif
`ifdef VID_IMG_H
    localparam int IMG_H       = `VID_IMG_H;
`else
    localparam int IMG_H       = 184;
`endif
    localparam int FRAME_PIX   = IMG_W * IMG_H;           // 19136
    localparam int BYTES_BEAT  = PIX_W / 8;               // 4
    localparam int FRAME_BEATS = FRAME_PIX / BYTES_BEAT;  // 4784
    localparam int MAX_REC     = 1 << vslam_cfg_pkg::REC_AW;
    localparam int MAX_MSTREAM = 257 + 11 * 1024;         // ratio_lim[257] + <=1024 train/query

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

    // AXI4-Stream stability checks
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

    logic [31:0] pix_beats   [0:FRAME_BEATS-1];
    logic [63:0] mat_stream  [0:MAX_MSTREAM-1];
    logic [31:0] mat_out_buf [0:1023];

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

    task automatic write_u64_le(input int fd, input logic [63:0] w);
        begin
            $fwrite(fd, "%c%c%c%c%c%c%c%c",
                    w[7:0], w[15:8], w[23:16], w[31:24],
                    w[39:32], w[47:40], w[55:48], w[63:56]);
        end
    endtask

    string       mode, workdir, path_s;
    int          meta_fd, bin_fd, out_fd, rc;
    int          n_frames, fast_thr, n_pairs;
    int          beat_idx, rx_cnt, rx_last_at, wait_cyc, f_err;
    int          nt, nq, th_dist, flags, n_words, s_idx, rx_m, n_found;
    int          seed;
    logic [31:0] reg_r;
    logic [63:0] ts_ns;

    initial begin
        seed = 32'h2026_1126;
        if (!$value$plusargs("mode=%s", mode))       mode = "extract";
        if (!$value$plusargs("workdir=%s", workdir)) workdir = ".";

        aresetn      = 1'b0;
        s_pix_tvalid = 1'b0;
        s_pix_tlast  = 1'b0;
        m_rec_tready = 1'b1;
        s_mat_tvalid = 1'b0;
        m_mat_tready = 1'b1;
        repeat (6) @(posedge clk);
        aresetn <= 1'b1;
        repeat (4) @(posedge clk);

        if (mode == "extract") begin
            $sformat(path_s, "%s/video_meta.hex", workdir);
            meta_fd = $fopen(path_s, "r");
            if (meta_fd == 0) begin
                $display("ERR: cannot open %s", path_s);
                total_err++;
                $display("TB_RESULT: FAIL");
                $finish;
            end
            rc = $fscanf(meta_fd, "%d %d\n", n_frames, fast_thr);
            $fclose(meta_fd);
            if (rc != 2 || n_frames <= 0) begin
                $display("ERR: invalid video_meta.hex");
                total_err++;
                $display("TB_RESULT: FAIL");
                $finish;
            end

            rec_chk_en <= 1'b1;
            for (int f = 0; f < n_frames; f++) begin
                f_err = 0;
                $sformat(path_s, "%s/frame_%04d_pix.hex", workdir, f);
                $readmemh(path_s, pix_beats);
                $sformat(path_s, "%s/frame_%04d_rtl.bin", workdir, f);
                bin_fd = $fopen(path_s, "wb");
                if (bin_fd == 0) begin
                    $display("ERR: cannot open output %s", path_s);
                    total_err++;
                end

                ts_ns = 64'(f) * 64'd33_333_333;
                axil_write(12'h004, 32'(fast_thr));
                axil_write(12'h008, 32'(f));
                axil_write(12'h00C, ts_ns[31:0]);
                axil_write(12'h010, ts_ns[63:32]);
                axil_write(12'h000, 32'd1); // start Extractor

                beat_idx   = 0;
                rx_cnt     = 0;
                rx_last_at = -1;
                wait_cyc   = 0;

                while ((beat_idx < FRAME_BEATS || rx_last_at < 0) && wait_cyc < 500000) begin
                    if (beat_idx < FRAME_BEATS) begin
                        s_pix_tdata  <= pix_beats[beat_idx];
                        s_pix_tvalid <= 1'b1;
                        s_pix_tlast  <= (beat_idx == FRAME_BEATS - 1);
                    end else begin
                        s_pix_tvalid <= 1'b0;
                        s_pix_tlast  <= 1'b0;
                    end
                    // Exercise realistic DMA backpressure (85% ready)
                    m_rec_tready <= ((($random(seed) & 32'h7FFFFFFF) % 20) >= 3);

                    @(posedge clk);
                    if (s_pix_tvalid && s_pix_tready) begin
                        beat_idx++;
                        if (beat_idx < FRAME_BEATS) begin
                            s_pix_tdata  <= pix_beats[beat_idx];
                            s_pix_tvalid <= 1'b1;
                            s_pix_tlast  <= (beat_idx == FRAME_BEATS - 1);
                        end else begin
                            s_pix_tvalid <= 1'b0;
                            s_pix_tlast  <= 1'b0;
                        end
                    end
                    if (m_rec_tvalid && m_rec_tready) begin
                        if (bin_fd != 0) write_u64_le(bin_fd, m_rec_tdata);
                        if (m_rec_tlast) rx_last_at = rx_cnt;
                        rx_cnt++;
                    end
                    wait_cyc++;
                end
                if (bin_fd != 0) $fclose(bin_fd);
                s_pix_tvalid <= 1'b0;
                s_pix_tlast  <= 1'b0;
                m_rec_tready <= 1'b1;

                reg_r = 32'd0;
                while ((!reg_r[1] || reg_r[0]) && wait_cyc < 550000) begin
                    axil_read(12'h000, reg_r);
                    wait_cyc++;
                end
                if (!reg_r[1] || reg_r[0] || rx_last_at < 0) f_err++;

                axil_read(12'h014, reg_r);
                if (reg_r[31:16] !== 16'd0) f_err++;
                axil_read(12'h020, reg_r);
                if (reg_r !== 32'd0) f_err++;

                total_err = total_err + f_err;
                $display("[RTL_EXT f=%02d] words=%0d err=%0d stat_err=%08x", f, rx_cnt, f_err, reg_r);
                $fflush();
            end
        end else if (mode == "match") begin
            $sformat(path_s, "%s/match_meta.hex", workdir);
            meta_fd = $fopen(path_s, "r");
            if (meta_fd == 0) begin
                $display("ERR: cannot open %s", path_s);
                total_err++;
                $display("TB_RESULT: FAIL");
                $finish;
            end
            rc = $fscanf(meta_fd, "%d\n", n_pairs);
            $fclose(meta_fd);
            if (rc != 1 || n_pairs <= 0) begin
                $display("ERR: invalid match_meta.hex");
                total_err++;
                $display("TB_RESULT: FAIL");
                $finish;
            end

            for (int p = 0; p < n_pairs; p++) begin
                f_err = 0;
                $sformat(path_s, "%s/pair_%04d_cfg.hex", workdir, p);
                meta_fd = $fopen(path_s, "r");
                if (meta_fd == 0) begin
                    $display("ERR: cannot open %s", path_s);
                    total_err++;
                end else begin
                    rc = $fscanf(meta_fd, "%d %d %d %d %d\n", nt, nq, th_dist, flags, n_words);
                    $fclose(meta_fd);
                    if (rc != 5 || n_words > MAX_MSTREAM || nq > 1024) begin
                        $display("ERR: invalid pair_%04d_cfg.hex (rc=%0d nq=%0d nw=%0d)", p, rc, nq, n_words);
                        total_err++;
                    end else begin
                        $sformat(path_s, "%s/pair_%04d_stream.hex", workdir, p);
                        $readmemh(path_s, mat_stream);

                        axil_write(12'h104, 32'(nt));
                        axil_write(12'h108, 32'(nq));
                        axil_write(12'h10C, 32'(th_dist));
                        axil_write(12'h110, 32'(flags));
                        axil_write(12'h100, 32'd1); // start Matcher

                        s_idx    = 0;
                        rx_m     = 0;
                        n_found  = 0;
                        wait_cyc = 0;

                        while ((s_idx < n_words || rx_m < nq) && wait_cyc < 500000) begin
                            if (s_idx < n_words) begin
                                s_mat_tdata  <= mat_stream[s_idx];
                                s_mat_tvalid <= 1'b1;
                            end else begin
                                s_mat_tvalid <= 1'b0;
                            end
                            m_mat_tready <= 1'b1;
                            @(posedge clk);
                            if (s_mat_tvalid && s_mat_tready) begin
                                s_idx++;
                                if (s_idx < n_words) s_mat_tdata <= mat_stream[s_idx];
                                else                 s_mat_tvalid <= 1'b0;
                            end
                            if (m_mat_tvalid && m_mat_tready) begin
                                if (rx_m < nq) mat_out_buf[rx_m] = m_mat_tdata;
                                if (m_mat_tdata[15:0] != 16'hFFFF) n_found++;
                                if (m_mat_tlast !== (rx_m == (nq - 1))) f_err++;
                                rx_m++;
                            end
                            wait_cyc++;
                        end
                        s_mat_tvalid <= 1'b0;

                        reg_r = 32'd1;
                        while (reg_r[0] && wait_cyc < 550000) begin
                            axil_read(12'h100, reg_r);
                            wait_cyc++;
                        end
                        if (reg_r[0] || rx_m != nq) f_err++;

                        $sformat(path_s, "%s/pair_%04d_rtl_match.hex", workdir, p);
                        out_fd = $fopen(path_s, "w");
                        if (out_fd == 0) begin
                            f_err++;
                        end else begin
                            for (int k = 0; k < nq; k++) $fwrite(out_fd, "%08x\n", mat_out_buf[k]);
                            $fclose(out_fd);
                        end

                        total_err = total_err + f_err;
                        $display("[RTL_MAT p=%02d] nt=%0d nq=%0d matches=%0d err=%0d", p, nt, nq, n_found, f_err);
                        $fflush();
                    end
                end
            end
        end else begin
            $display("ERR: unknown +mode=%s", mode);
            total_err++;
        end

        if (total_err == 0) $display("TB_RESULT: PASS");
        else                $display("TB_RESULT: FAIL (%0d errors)", total_err);
        $finish;
    end

endmodule

`default_nettype wire
