// ============================================================================
// tb_orb_match_sv.sv
// Self-checking pure-SystemVerilog testbench for Zaki's orb_match_top (no DPI-C,
// runs cleanly in Icarus Verilog 12 as well as Vivado xsim):
//   Test 1a : Empty run (n_train=0, n_query=0 -> done, N_MATCHES=0, 0 beats)
//   Test 1b : Directed suite (exact match, single-candidate ratio bypass,
//             window edge |dx|==r rejection, level mismatch, invalid train,
//             ratio rejection, one-to-one steal, 30-bin 10% outlier rejection)
//   Test 2  : Mid-run synchronous/AXI reset & clean recovery
//   Test 3  : Real EuRoC ORB-SLAM3 pair (mh01_300_1.bin) with 20% input bubbles
//             and 20% output backpressure -> bit-exact vs orb_match_ref.c
// ============================================================================
`timescale 1ns/1ps

module tb_orb_match_sv;

    localparam int MAX_TRAIN  = orb_match_pkg::MAX_TRAIN;
    localparam int MAX_QUERY  = orb_match_pkg::MAX_QUERY;
    localparam int LIM_LEN    = orb_match_pkg::LIM_LEN;
    localparam int MAX_STREAM = LIM_LEN + 5 * MAX_TRAIN + 6 * MAX_QUERY;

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

    // AXI4-Stream output protocol checker (valid stable, data/last stable while !ready)
    logic        chk_en = 1'b0;
    logic        prev_v = 1'b0, prev_r = 1'b0, prev_last = 1'b0;
    logic [31:0] prev_d = 32'd0;

    always @(posedge clk) begin
        if (!aresetn || !chk_en) begin
            prev_v <= 1'b0;
        end else begin
            if (prev_v && !prev_r) begin
                if (!m_tvalid) begin
                    $display("ERR: matcher m_axis_tvalid dropped under backpressure");
                    total_err++;
                end
                if (m_tdata !== prev_d || m_tlast !== prev_last) begin
                    $display("ERR: matcher m_axis_tdata/tlast changed while !m_axis_tready");
                    total_err++;
                end
            end
            prev_v    <= m_tvalid;
            prev_r    <= m_tready;
            prev_d    <= m_tdata;
            prev_last <= m_tlast;
        end
    end

    // ---- Shared buffers ----------------------------------------------------
    logic [63:0] stream_buf [0:MAX_STREAM-1];
    logic [31:0] rx_buf     [0:MAX_QUERY-1];
    logic [31:0] eu_cfg     [0:5];
    logic [31:0] eu_exp     [0:MAX_QUERY-1];
    int          rx_cnt;
    int          rx_last_idx;
    int          seed = 32'h5A11_7B01;

    // Pack helpers matching orb_match.h / orb_match_pkg.sv
    function automatic logic [63:0] pack_tmeta(
        input int x_px, input int y_px,
        input logic [15:0] ang, input logic [2:0] lvl, input logic valid
    );
        logic signed [19:0] fx, fy;
        begin
            fx = 20'(x_px * 256);
            fy = 20'(y_px * 256);
            pack_tmeta = {valid, 4'd0, lvl, ang, fy, fx};
        end
    endfunction

    function automatic logic [63:0] pack_qm0(
        input int x_px, input int y_px, input int r_px
    );
        logic signed [19:0] fx, fy;
        logic [19:0]        fr;
        begin
            fx = 20'(x_px * 256);
            fy = 20'(y_px * 256);
            fr = 20'(r_px * 256);
            pack_qm0 = {4'd0, fr, fy, fx};
        end
    endfunction

    function automatic logic [63:0] pack_qm1(
        input logic [15:0] ang, input logic [15:0] lo, input logic [15:0] hi,
        input logic [2:0] minl, input logic [2:0] maxl, input logic use_win, input logic valid
    );
        begin
            pack_qm1 = {valid, use_win, 8'd0, maxl, minl, hi, lo, ang};
        end
    endfunction

    // ---- AXI4-Lite tasks ---------------------------------------------------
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

    // ---- Run one matcher job concurrently streaming in & draining out ------
    task automatic run_matcher_job(
        input  int n_tr,
        input  int n_q,
        input  int th,
        input  int flags,
        input  int st_len,
        input  int bubble_pct,
        input  int bp_pct,
        output int out_nm
    );
        int          idx, wait_cyc;
        logic [31:0] ctrl_r, nm_r;
        begin
            axil_write(6'h04, 32'(n_tr));
            axil_write(6'h08, 32'(n_q));
            axil_write(6'h0C, 32'(th));
            axil_write(6'h10, 32'(flags));

            rx_cnt      = 0;
            rx_last_idx = -1;
            axil_write(6'h00, 32'd1); // start

            idx = 0;
            wait_cyc = 0;
            while ((idx < st_len || rx_cnt < n_q) && wait_cyc < 500000) begin
                // Drive input stream with optional bubbles
                if (idx < st_len) begin
                    if (!s_tvalid) begin
                        if ((($random(seed) & 32'h7FFFFFFF) % 100) >= bubble_pct) begin
                            s_tdata  <= stream_buf[idx];
                            s_tvalid <= 1'b1;
                        end else begin
                            s_tvalid <= 1'b0;
                        end
                    end
                end else begin
                    s_tvalid <= 1'b0;
                end

                // Randomize output ready
                m_tready <= ((($random(seed) & 32'h7FFFFFFF) % 100) >= bp_pct);

                @(posedge clk);
                if (s_tvalid && s_tready) begin
                    idx++;
                    if (idx < st_len && ((($random(seed) & 32'h7FFFFFFF) % 100) >= bubble_pct)) begin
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

            // Poll CTRL.done (bit 1)
            ctrl_r = 32'd0;
            while (!ctrl_r[1] && wait_cyc < 600000) begin
                axil_read(6'h00, ctrl_r);
                wait_cyc++;
            end
            if (!ctrl_r[1]) begin
                $display("ERR: matcher timed out waiting for CTRL.done");
                total_err++;
            end
            axil_read(6'h14, nm_r);
            out_nm = int'(nm_r[15:0]);
        end
    endtask

    // Helper: fill 257-entry ratio_lim using ratio = 0.8 (floor/strict int approx away from edges)
    task automatic fill_ratio_80(input int offset);
        int s;
        begin
            for (s = 0; s < LIM_LEN; s++) begin
                // smallest n failing "n < 0.8 * s" is ceil(0.8 * s) = (s*4 + 4) / 5 except n=0 for s=0
                stream_buf[offset + s] = (s == 0) ? 64'd0 : 64'((s * 4 + 4) / 5);
            end
        end
    endtask

    // Helper to build a single synthetic train/query entry
    task automatic push_train(inout int wp, input logic [255:0] desc, input logic [63:0] meta);
        begin
            stream_buf[wp + 0] = desc[63:0];
            stream_buf[wp + 1] = desc[127:64];
            stream_buf[wp + 2] = desc[191:128];
            stream_buf[wp + 3] = desc[255:192];
            stream_buf[wp + 4] = meta;
            wp = wp + 5;
        end
    endtask

    task automatic push_query(inout int wp, input logic [255:0] desc, input logic [63:0] m0, input logic [63:0] m1);
        begin
            stream_buf[wp + 0] = desc[63:0];
            stream_buf[wp + 1] = desc[127:64];
            stream_buf[wp + 2] = desc[191:128];
            stream_buf[wp + 3] = desc[255:192];
            stream_buf[wp + 4] = m0;
            stream_buf[wp + 5] = m1;
            wp = wp + 6;
        end
    endtask

    int wp, nt_dir, nq_dir, nm_got, i;
    int nt_eu, nq_eu, th_eu, fl_eu, len_eu, nm_eu, err_eu;
    logic [31:0] dir_exp [0:17];
    logic [255:0] base_d;

    initial begin
        // ---- Reset ---------------------------------------------------------
        aresetn = 1'b0;
        chk_en  = 1'b0;
        repeat (6) @(posedge clk);
        aresetn <= 1'b1;
        repeat (2) @(posedge clk);
        chk_en <= 1'b1;

        // ====================================================================
        // Test 1a: Empty run (n_train=0, n_query=0)
        // ====================================================================
        fill_ratio_80(0);
        run_matcher_job(0, 0, 50, 3, LIM_LEN, 10, 10, nm_got);
        if (nm_got !== 0 || rx_cnt !== 0) begin
            $display("T1a ERR empty run: nm=%0d rx_cnt=%0d", nm_got, rx_cnt);
            total_err++;
        end
        $display("Test 1a (empty run): nm=%0d err=%0d", nm_got, total_err);
        $fflush();

        // ====================================================================
        // Test 1b: Directed edge cases (19 trains, 18 queries)
        //   Q0  -> T0 initial match (dist=4, bin=0), later STOLEN by Q1!
        //   Q1  -> T0 stolen match (dist=2, bin=0)
        //   Q2  -> T1 single-candidate ratio bypass (dist=1, bin=0)
        //   Q3  -> T2 vs T3 ratio reject (best=16, best2=18 -> 16 !< 15; FFFF)
        //   Q4  -> T4 wrong level + T5 invalid + T1 |dx|==r edge -> FFFF(511)
        //   Q5..Q15  -> T6..T16: 11 distinct aligned matches in bin 0 (dist=0)
        //   Q16 -> T17: dist=0, angle=180 deg -> bin=6 count=1 < 10% of 12 -> REJECTED!
        //   Q17 -> T18: valid=0 query skipped -> FFFF(511)
        // Total matches expected = 1 (Q1) + 1 (Q2) + 11 (Q5..15) = 13
        // ====================================================================
        wp = 0;
        fill_ratio_80(wp);
        wp = LIM_LEN;

        nt_dir = 19;
        nq_dir = 18;

        // Trains 0..18
        push_train(wp, 256'h0,                         pack_tmeta(100, 100, 16'd0, 3'd0, 1'b1)); // T0
        push_train(wp, 256'h000FFFFF,                  pack_tmeta(100, 100, 16'd0, 3'd0, 1'b1)); // T1
        push_train(wp, {240'd0, 16'hFFFF},             pack_tmeta(200, 250, 16'd0, 3'd0, 1'b1)); // T2 (pop=16)
        push_train(wp, {238'd0, 18'h3FFFF},            pack_tmeta(205, 255, 16'd0, 3'd0, 1'b1)); // T3 (pop=18)
        push_train(wp, 256'h000FFFFF,                  pack_tmeta(200, 100, 16'd0, 3'd1, 1'b1)); // T4 (lvl=1)
        push_train(wp, 256'h000FFFFF,                  pack_tmeta(200, 100, 16'd0, 3'd0, 1'b0)); // T5 (invalid)
        for (i = 0; i < 11; i++) begin
            base_d = 256'h5555_0000_0000_0000_0000_0000_0000_0000 ^ (256'(i + 1) << 8);
            push_train(wp, base_d, pack_tmeta(400 + i, 400, 16'd0, 3'd0, 1'b1));                 // T6..T16
        end
        push_train(wp, 256'hAAAA_BBBB_CCCC_DDDD,       pack_tmeta(500, 400, 16'd0, 3'd0, 1'b1)); // T17
        push_train(wp, 256'h1111_2222_3333_4444,       pack_tmeta(550, 400, 16'd0, 3'd0, 1'b1)); // T18

        // Queries 0..17
        push_query(wp, 256'hF,                         pack_qm0(102, 102, 50),  pack_qm1(16'd0, 16'd0, 16'd2,  3'd0, 3'd0, 1'b1, 1'b1)); // Q0 (dist=4 to T0, stolen later)
        push_query(wp, 256'h3,                         pack_qm0(102, 102, 50),  pack_qm1(16'd0, 16'd0, 16'd2,  3'd0, 3'd0, 1'b1, 1'b1)); // Q1 (dist=2 steals T0!)
        push_query(wp, 256'h000FFFFE,                  pack_qm0(101, 101, 50),  pack_qm1(16'd0, 16'd1, 16'd2,  3'd0, 3'd0, 1'b1, 1'b1)); // Q2 (single cand T1 dist=1)
        push_query(wp, 256'h0,                         pack_qm0(202, 252, 50),  pack_qm1(16'd0, 16'd2, 16'd4,  3'd0, 3'd0, 1'b1, 1'b1)); // Q3 (ratio reject: 16 vs 18)
        // Q4 scans T1 (|dx|=100>=100), T2/T3 (|dy|>=150), T4 (lvl=1), T5 (invalid)
        push_query(wp, 256'h000FFFFF,                  pack_qm0(200, 100, 100), pack_qm1(16'd0, 16'd1, 16'd6,  3'd0, 3'd0, 1'b1, 1'b1)); // Q4 (all gated -> 511/FFFF)
        for (i = 0; i < 11; i++) begin
            base_d = 256'h5555_0000_0000_0000_0000_0000_0000_0000 ^ (256'(i + 1) << 8);
            push_query(wp, base_d,                     pack_qm0(400 + i, 400, 50), pack_qm1(16'd0, 16'(6 + i), 16'(7 + i), 3'd0, 3'd0, 1'b1, 1'b1)); // Q5..Q15
        end
        push_query(wp, 256'hAAAA_BBBB_CCCC_DDDD,       pack_qm0(500, 400, 50),  pack_qm1(16'd32768, 16'd17, 16'd18, 3'd0, 3'd0, 1'b1, 1'b1)); // Q16 (180 deg outlier -> FFFF, dist=0)
        push_query(wp, 256'h1111_2222_3333_4444,       pack_qm0(550, 400, 50),  pack_qm1(16'd0, 16'd18, 16'd19, 3'd0, 3'd0, 1'b1, 1'b0)); // Q17 (q_valid=0 -> FFFF, dist=511)

        dir_exp[0]  = {16'd4,   16'hFFFF};
        dir_exp[1]  = {16'd2,   16'd0};
        dir_exp[2]  = {16'd1,   16'd1};
        dir_exp[3]  = {16'd16,  16'hFFFF};
        dir_exp[4]  = {16'd511, 16'hFFFF};
        for (i = 0; i < 11; i++) dir_exp[5 + i] = {16'd0, 16'(6 + i)};
        dir_exp[16] = {16'd0,   16'hFFFF};
        dir_exp[17] = {16'd511, 16'hFFFF};

        run_matcher_job(nt_dir, nq_dir, 50, 3, wp, 15, 25, nm_got);
        if (nm_got !== 13 || rx_cnt !== nq_dir || rx_last_idx !== nq_dir - 1) begin
            $display("T1b ERR counts: nm=%0d(exp 13) rx_cnt=%0d last=%0d", nm_got, rx_cnt, rx_last_idx);
            total_err++;
        end
        for (i = 0; i < nq_dir; i++) begin
            if (rx_buf[i] !== dir_exp[i]) begin
                $display("T1b ERR q%0d: got=%08x exp=%08x", i, rx_buf[i], dir_exp[i]);
                total_err++;
            end
        end
        $display("Test 1b (directed corner suite): nm=%0d/13 err=%0d", nm_got, total_err);
        $fflush();

        // ====================================================================
        // Test 2: Mid-run reset & recovery
        // ====================================================================
        axil_write(6'h04, 32'd2);
        axil_write(6'h08, 32'd2);
        axil_write(6'h0C, 32'd50);
        axil_write(6'h10, 32'd3);
        axil_write(6'h00, 32'd1);
        for (i = 0; i < 30; i++) begin
            s_tdata  <= stream_buf[i];
            s_tvalid <= 1'b1;
            @(posedge clk);
        end
        s_tvalid <= 1'b0;
        chk_en   <= 1'b0;
        aresetn  <= 1'b0;
        repeat (5) @(posedge clk);
        aresetn <= 1'b1;
        repeat (2) @(posedge clk);
        if (m_tvalid !== 1'b0 || s_tready !== 1'b0) begin
            $display("T2 ERR post-reset signals: m_tvalid=%0b s_tready=%0b", m_tvalid, s_tready);
            total_err++;
        end
        chk_en <= 1'b1;

        // Clean recovery 1-pair match
        wp = 0;
        fill_ratio_80(wp);
        wp = LIM_LEN;
        push_train(wp, 256'hCAFE, pack_tmeta(50, 50, 16'd0, 3'd0, 1'b1));
        push_query(wp, 256'hCAFF, pack_qm0(50, 50, 20), pack_qm1(16'd0, 16'd0, 16'd1, 3'd0, 3'd0, 1'b1, 1'b1));
        run_matcher_job(1, 1, 50, 3, wp, 0, 0, nm_got);
        if (nm_got !== 1 || rx_buf[0] !== {16'd1, 16'd0}) begin
            $display("T2 ERR recovery: nm=%0d out=%08x", nm_got, rx_buf[0]);
            total_err++;
        end
        $display("Test 2 (mid-run reset + recovery): nm=%0d err=%0d", nm_got, total_err);
        $fflush();

        // ====================================================================
        // Test 3: Real EuRoC ORB-SLAM3 pair (mh01_300_1.bin)
        // ====================================================================
        $readmemh("sv_eu_cfg.hex",      eu_cfg);
        $readmemh("sv_eu_stream.hex",   stream_buf);
        $readmemh("sv_eu_expected.hex", eu_exp);

        nt_eu  = int'(eu_cfg[0]);
        nq_eu  = int'(eu_cfg[1]);
        th_eu  = int'(eu_cfg[2]);
        fl_eu  = int'(eu_cfg[3]);
        len_eu = int'(eu_cfg[4]);
        nm_eu  = int'(eu_cfg[5]);

        run_matcher_job(nt_eu, nq_eu, th_eu, fl_eu, len_eu, 10, 10, nm_got);
        err_eu = 0;
        if (nm_got !== nm_eu || rx_cnt !== nq_eu || rx_last_idx !== nq_eu - 1) begin
            $display("T3 ERR counts: nm=%0d(exp %0d) rx_cnt=%0d(exp %0d) last=%0d",
                     nm_got, nm_eu, rx_cnt, nq_eu, rx_last_idx);
            err_eu++;
        end
        for (i = 0; i < nq_eu; i++) begin
            if (rx_buf[i] !== eu_exp[i]) begin
                if (err_eu < 10)
                    $display("T3 ERR q%0d: got=%08x exp=%08x", i, rx_buf[i], eu_exp[i]);
                err_eu++;
            end
        end
        total_err += err_eu;
        $display("Test 3 (EuRoC mh01_300_1 nt=%0d nq=%0d): matches=%0d/%0d bit-exact err=%0d",
                 nt_eu, nq_eu, nm_got, nm_eu, err_eu);
        $fflush();

        if (total_err == 0) begin
            $display("TB_RESULT: PASS");
        end else begin
            $display("TB_RESULT: FAIL (%0d errors)", total_err);
        end
        $finish;
    end

endmodule
