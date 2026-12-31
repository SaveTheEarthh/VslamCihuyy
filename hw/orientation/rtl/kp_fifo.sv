// -----------------------------------------------------------------------------
// kp_fifo.sv  --  small synchronous first-word-fall-through FIFO (keypoint FIFO)
// Depth = 2**AW.  rd_data always shows the head entry while !empty.
// -----------------------------------------------------------------------------
module kp_fifo #(
    parameter int DW = 16,
    parameter int AW = vslam_cfg_pkg::KP_FIFO_AW
)(
    input  logic           clk,
    input  logic           rst_n,
    input  logic           flush,          // synchronous clear (e.g. at end of frame)
    input  logic           wr_en,
    input  logic [DW-1:0]  wr_data,
    output logic           full,
    input  logic           rd_en,
    output logic [DW-1:0]  rd_data,
    output logic           empty
);
    generate
        if (AW >= 8) begin : g_bram_fwft
            // 2-stage FF-head + SDP BRAM prefetch FWFT: breaks RAMB->kp_match->RAMB timing loop
            localparam int DEPTH = 1 << AW;

            (* ram_style = "block" *) logic [DW-1:0] mem [0:DEPTH-1];
            logic [DW-1:0] mem_q, head_data, pref_byp_data;
            logic          pref_byp, empty_r, full_r;
            logic [AW:0]   cnt;
            logic [AW-1:0] bram_wptr, bram_rptr;

            assign empty   = empty_r;
            assign full    = full_r;
            assign rd_data = head_data;

            wire           do_wr         = wr_en && !full_r;
            wire           do_rd         = rd_en && !empty_r;
            wire [DW-1:0]  pref_data     = pref_byp ? pref_byp_data : mem_q;
            wire           bram_we       = do_wr && ((cnt >= (AW+1)'(3)) || ((cnt == (AW+1)'(2)) && !do_rd));
            wire           bram_re       = do_rd && (cnt >= (AW+1)'(3));
            wire           load_pref_byp = do_wr && (((cnt == (AW+1)'(1)) && !do_rd) || ((cnt == (AW+1)'(2)) && do_rd));
            wire [AW:0]    cnt_next      = cnt + {{AW{1'b0}}, do_wr} - {{AW{1'b0}}, do_rd};

            always_ff @(posedge clk) begin
                if (bram_we) mem[bram_wptr] <= wr_data;
                if (bram_re) mem_q <= mem[bram_rptr];
            end

            always_ff @(posedge clk) begin
                if (!rst_n || flush) begin
                    cnt           <= '0;
                    empty_r       <= 1'b1;
                    full_r        <= 1'b0;
                    bram_wptr     <= '0;
                    bram_rptr     <= '0;
                    pref_byp      <= 1'b0;
                    pref_byp_data <= '0;
                    head_data     <= '0;
                end else begin
                    cnt     <= cnt_next;
                    empty_r <= (cnt_next == '0);
                    full_r  <= (cnt_next == (AW+1)'(DEPTH));
                    if (bram_we) bram_wptr <= bram_wptr + 1'b1;
                    if (bram_re) bram_rptr <= bram_rptr + 1'b1;
                    if (do_wr && ((cnt == '0) || ((cnt == (AW+1)'(1)) && do_rd))) begin
                        head_data <= wr_data;
                    end else if (do_rd && (cnt >= (AW+1)'(2))) begin
                        head_data <= pref_data;
                    end
                    if (load_pref_byp) begin
                        pref_byp      <= 1'b1;
                        pref_byp_data <= wr_data;
                    end else if (do_rd) begin
                        pref_byp <= 1'b0;
                    end
                end
            end
        end else begin : g_dist_fwft
            logic [AW:0]   wptr, rptr;
            logic [DW-1:0] mem [0:(1<<AW)-1];
            assign empty   = (wptr == rptr);
            assign full    = (wptr[AW-1:0] == rptr[AW-1:0]) && (wptr[AW] != rptr[AW]);
            assign rd_data = mem[rptr[AW-1:0]];

            always_ff @(posedge clk) begin
                if (!rst_n || flush) begin
                    wptr <= '0;
                    rptr <= '0;
                end else begin
                    if (wr_en && !full) begin
                        mem[wptr[AW-1:0]] <= wr_data;
                        wptr <= wptr + 1'b1;
                    end
                    if (rd_en && !empty) begin
                        rptr <= rptr + 1'b1;
                    end
                end
            end
        end
    endgenerate
endmodule
