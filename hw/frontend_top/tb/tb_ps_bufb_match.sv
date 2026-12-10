// ============================================================================
// tb_ps_bufb_match.sv
// PS->PL Buffer-B bridge proof. Streams the DMA1 job built by the PS backend
// (sw/host/src/orb_records.py pack_matcher_job_stream, written by test_backend.py
// Test F as ps_bufb_{cfg,stream,exp}.hex in hw/matcher/sim) into the REAL
// orb_match_top and checks every 32-bit output word bit-exact against the
// Python mirror of orb_match_core. 20% input bubbles, 20% output back-pressure.
// Run from hw/matcher/sim.
// ============================================================================
`timescale 1ns/1ps
`default_nettype none

module tb_ps_bufb_match;

    localparam int MAX_TRAIN  = orb_match_pkg::MAX_TRAIN;
    localparam int MAX_QUERY  = orb_match_pkg::MAX_QUERY;
    localparam int LIM_LEN    = orb_match_pkg::LIM_LEN;
    localparam int MAX_STREAM = LIM_LEN + 5 * MAX_TRAIN + 6 * MAX_QUERY;
    localparam int BUBBLE_PCT = 20;
    localparam int BP_PCT     = 20;

    logic clk = 1'b0;
    always #5 clk = ~clk;

    logic        aresetn = 1'b0;
    logic [5:0]  awaddr = 6'd0, araddr = 6'd0;
    logic        awvalid = 1'b0, wvalid = 1'b0, bready = 1'b0;
    logic        arvalid = 1'b0, rready = 1'b0;
    logic [31:0] wdata = 32'd0;
    logic        awready, wready, bvalid, arready, rvalid;
    logic [1:0]  bresp, rresp;
    logic [31:0] rdata;

    logic [63:0] s_tdata = 64'd0;
    logic        s_tvalid = 1'b0;
    logic        s_tready;
    logic [31:0] m_tdata;
    logic        m_tvalid, m_tlast;
    logic        m_tready = 1'b1;

    orb_match_top dut (
        .aclk          (clk),
        .aresetn       (aresetn),
        .s_axi_awaddr  (awaddr),
        .s_axi_awvalid (awvalid),
        .s_axi_awready (awready),
        .s_axi_wdata   (wdata),
        .s_axi_wstrb   (4'hF),
        .s_axi_wvalid  (wvalid),
        .s_axi_wready  (wready),
        .s_axi_bresp   (bresp),
        .s_axi_bvalid  (bvalid),
        .s_axi_bready  (bready),
        .s_axi_araddr  (araddr),
        .s_axi_arvalid (arvalid),
        .s_axi_arready (arready),
        .s_axi_rdata   (rdata),
        .s_axi_rresp   (rresp),
        .s_axi_rvalid  (rvalid),
        .s_axi_rready  (rready),
        .s_axis_tdata  (s_tdata),
        .s_axis_tvalid (s_tvalid),
        .s_axis_tready (s_tready),
        .m_axis_tdata  (m_tdata),
        .m_axis_tvalid (m_tvalid),
        .m_axis_tready (m_tready),
        .m_axis_tlast  (m_tlast)
    );

    int total_err = 0;
    int seed      = 32'h0B0F_B001;

    logic [63:0] stream_buf [0:MAX_STREAM-1];
    logic [31:0] exp_buf    [0:MAX_QUERY-1];
    logic [31:0] rx_buf     [0:MAX_QUERY-1];
    logic [31:0] cfg_buf    [0:4];
    int          rx_cnt;
    int          rx_last_idx;

    // AXI4-Stream output protocol checker (valid/data/last stable while !ready)
    logic        chk_en = 1'b0;
    logic        prev_v = 1'b0, prev_r = 1'b0, prev_last = 1'b0;
    logic [31:0] prev_d = 32'd0;
    always @(posedge clk) begin
        if (!aresetn || !chk_en) begin
            prev_v <= 1'b0;
        end else begin
            if (prev_v && !prev_r) begin
                if (!m_tvalid) begin
                    $display("ERR: m_axis_tvalid dropped under back-pressure");
                    total_err++;
                end
                if (m_tdata !== prev_d || m_tlast !== prev_last) begin
                    $display("ERR: m_axis_tdata/tlast changed while !m_axis_tready");
                    total_err++;
                end
            end
            prev_v    <= m_tvalid;
            prev_r    <= m_tready;
            prev_d    <= m_tdata;
            prev_last <= m_tlast;
        end
    end

    task automatic axil_write(input logic [5:0] addr, input logic [31:0] data);
        begin
            awaddr  <= addr;
            wdata   <= data;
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

    task automatic axil_read(input logic [5:0] addr, output logic [31:0] data);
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

    int          n_train, n_query, th_dist, flags, nm_exp;
    int          st_len, idx, wait_cyc, nm_got, n_bad, n_chk;
    logic [31:0] ctrl_r, nm_r;

    initial begin
        n_bad = 0;
        $readmemh("ps_bufb_cfg.hex", cfg_buf);
        n_train = int'(cfg_buf[0]);
        n_query = int'(cfg_buf[1]);
        th_dist = int'(cfg_buf[2]);
        flags   = int'(cfg_buf[3]);
        nm_exp  = int'(cfg_buf[4]);
        st_len  = LIM_LEN + 5 * n_train + 6 * n_query;
        if (n_train < 1 || n_query < 1 || n_train > MAX_TRAIN || n_query > MAX_QUERY) begin
            $display("ERR: bad ps_bufb_cfg.hex (n_train=%0d n_query=%0d) - run sw/host/test/test_backend.py first", n_train, n_query);
            total_err++;
        end else begin
            $readmemh("ps_bufb_stream.hex", stream_buf, 0, st_len - 1);
            $readmemh("ps_bufb_exp.hex", exp_buf, 0, n_query - 1);

            aresetn = 1'b0;
            chk_en  = 1'b0;
            repeat (6) @(posedge clk);
            aresetn <= 1'b1;
            repeat (2) @(posedge clk);
            chk_en <= 1'b1;

            axil_write(6'h04, 32'(n_train));
            axil_write(6'h08, 32'(n_query));
            axil_write(6'h0C, 32'(th_dist));
            axil_write(6'h10, 32'(flags));
            rx_cnt      = 0;
            rx_last_idx = -1;
            axil_write(6'h00, 32'd1);

            idx      = 0;
            wait_cyc = 0;
            while ((idx < st_len || rx_cnt < n_query) && wait_cyc < 2000000) begin
                if (idx < st_len) begin
                    if (!s_tvalid) begin
                        if ((($random(seed) & 32'h7FFFFFFF) % 100) >= BUBBLE_PCT) begin
                            s_tdata  <= stream_buf[idx];
                            s_tvalid <= 1'b1;
                        end
                    end
                end else begin
                    s_tvalid <= 1'b0;
                end
                m_tready <= ((($random(seed) & 32'h7FFFFFFF) % 100) >= BP_PCT);
                @(posedge clk);
                if (s_tvalid && s_tready) begin
                    idx++;
                    if (idx < st_len && ((($random(seed) & 32'h7FFFFFFF) % 100) >= BUBBLE_PCT)) begin
                        s_tdata  <= stream_buf[idx];
                        s_tvalid <= 1'b1;
                    end else begin
                        s_tvalid <= 1'b0;
                    end
                end
                if (m_tvalid && m_tready) begin
                    if (rx_cnt < MAX_QUERY) rx_buf[rx_cnt] = m_tdata;
                    if (m_tlast) rx_last_idx = rx_cnt;
                    rx_cnt++;
                end
                wait_cyc++;
            end
            s_tvalid <= 1'b0;
            m_tready <= 1'b1;

            ctrl_r = 32'd0;
            while (!ctrl_r[1] && wait_cyc < 2100000) begin
                axil_read(6'h00, ctrl_r);
                wait_cyc++;
            end
            if (!ctrl_r[1]) begin
                $display("ERR: timed out waiting for CTRL.done");
                total_err++;
            end
            axil_read(6'h14, nm_r);
            nm_got = int'(nm_r[15:0]);

            if (rx_cnt !== n_query) begin
                $display("ERR: rx_cnt=%0d expected %0d", rx_cnt, n_query);
                total_err++;
            end
            if (rx_last_idx !== n_query - 1) begin
                $display("ERR: tlast at beat %0d expected %0d", rx_last_idx, n_query - 1);
                total_err++;
            end
            if (nm_got !== nm_exp) begin
                $display("ERR: N_MATCHES=%0d expected %0d", nm_got, nm_exp);
                total_err++;
            end
            n_chk = (rx_cnt < n_query) ? rx_cnt : n_query;
            for (int i = 0; i < n_chk; i++) begin
                if (rx_buf[i] !== exp_buf[i]) begin
                    n_bad++;
                    if (n_bad <= 8)
                        $display("ERR: query %0d got %08x expected %08x", i, rx_buf[i], exp_buf[i]);
                end
            end
            total_err += n_bad;
            $display("tb_ps_bufb_match: n_train=%0d n_query=%0d stream=%0d words, matches=%0d (exp %0d), word mismatches=%0d, cycles=%0d",
                     n_train, n_query, st_len, nm_got, nm_exp, n_bad, wait_cyc);
        end

        if (total_err == 0) $display("TB_RESULT: PASS");
        else                $display("TB_RESULT: FAIL");
        $finish;
    end

endmodule

`default_nettype wire
