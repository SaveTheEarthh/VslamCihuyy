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
    logic [AW:0] wptr, rptr;

    assign empty = (wptr == rptr);
    assign full  = (wptr[AW-1:0] == rptr[AW-1:0]) && (wptr[AW] != rptr[AW]);

    generate
        if (AW >= 8) begin : g_bram_fwft
            // Synchronous-read BRAM + 1-word write-to-head bypass -> cycle-exact FWFT without LUTRAM
            (* ram_style = "block" *) logic [DW-1:0] mem [0:(1<<AW)-1];
            logic [DW-1:0] mem_q, byp_data;
            logic          byp_v;
            logic [AW:0]   rptr_p1;

            wire           do_wr     = wr_en && !full;
            wire           do_rd     = rd_en && !empty;
            wire [AW:0]    next_rptr = do_rd ? rptr_p1 : rptr;
            wire           eq_one    = (wptr == rptr_p1);

            always_ff @(posedge clk) begin
                if (do_wr) mem[wptr[AW-1:0]] <= wr_data;
                mem_q <= mem[next_rptr[AW-1:0]];
            end

            always_ff @(posedge clk) begin
                if (!rst_n || flush) begin
                    wptr     <= '0;
                    rptr     <= '0;
                    rptr_p1  <= {{AW{1'b0}}, 1'b1};
                    byp_v    <= 1'b0;
                    byp_data <= '0;
                end else begin
                    if (do_wr) wptr <= wptr + 1'b1;
                    rptr <= next_rptr;
                    if (do_rd) rptr_p1 <= rptr_p1 + 1'b1;
                    if (do_wr && (do_rd ? eq_one : empty)) begin
                        byp_v    <= 1'b1;
                        byp_data <= wr_data;
                    end else begin
                        byp_v <= 1'b0;
                    end
                end
            end

            assign rd_data = byp_v ? byp_data : mem_q;
        end else begin : g_dist_fwft
            logic [DW-1:0] mem [0:(1<<AW)-1];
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
