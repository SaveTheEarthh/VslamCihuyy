// -----------------------------------------------------------------------------
// orient_moments.sv  --  dual-band 2-Band Octagon delay lines + recursive moments
//
// Band A (31x19 inner body, P_A = 3, D_A = 31, H_A = 15):
//   m00_a' = m00_a + S_A(c-3)  - S_A(c-34)
//   m01_a' = m01_a + m01_A(c-3) - m01_A(c-34)
//   m10_a' = m10_a + m00_a - 15*S_A(c-3) - 16*S_A(c-34)
//
// Band B (19x12 outer caps, P_B = 9, D_B = 19, H_B = 9):
//   m00_b' = m00_b + S_B(c-9)  - S_B(c-28)
//   m01_b' = m01_b + m01_B(c-9) - m01_B(c-28)
//   m10_b' = m10_b + m00_b - 9*S_B(c-9)  - 10*S_B(c-28)
//
// Both bands share exact center cx = c - 18. Unreset shift chains allow SRL
// inference in Vivado, while saturating `col_fill_cnt` (reset by !rst_n) masks
// taps during the first 34 valid cycles after reset for exact reset parity.
//
// Stages:
//   U0: tap pre-delay & span chains, form corr10_*, d00_*, d01_*
//   U1: recursive update of Band A and Band B accumulators
//   U2: combine Band A + Band B moments (latency = 3 clocks)
// -----------------------------------------------------------------------------
module orient_moments #(
    parameter int PIX_W = vslam_cfg_pkg::PIX_W,
    parameter int TAG_W = 1,
    parameter int SWA   = PIX_W + 5,
    parameter int MCWA  = PIX_W + 9,
    parameter int SWB   = PIX_W + 4,
    parameter int MCWB  = PIX_W + 8,
    parameter int M0W   = PIX_W + 11,     // m00 width (unsigned, 817*255 < 2^18)
    parameter int MW    = PIX_W + 14      // m10 / m01 width (signed)
)(
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    valid_in,
    input  logic [SWA-1:0]          s_a_in,
    input  logic signed [MCWA-1:0]  m01c_a_in,
    input  logic [SWB-1:0]          s_b_in,
    input  logic signed [MCWB-1:0]  m01c_b_in,
    input  logic [TAG_W-1:0]        tag_in,
    output logic                    valid_out,
    output logic [M0W-1:0]          m00_out,
    output logic signed [MW-1:0]    m10_out,
    output logic signed [MW-1:0]    m01_out,
    output logic [TAG_W-1:0]        tag_out
);
    localparam int PA = 3;
    localparam int DA = 31;
    localparam int PB = 9;
    localparam int DB = 19;

    // Unreset shift chains so synthesis maps them cleanly into SRL primitives
    logic [SWA-1:0]         pre_sa  [0:PA-1];
    logic signed [MCWA-1:0] pre_ma  [0:PA-1];
    logic [SWA-1:0]         span_sa [0:DA-1];
    logic signed [MCWA-1:0] span_ma [0:DA-1];

    logic [SWB-1:0]         pre_sb  [0:PB-1];
    logic signed [MCWB-1:0] pre_mb  [0:PB-1];
    logic [SWB-1:0]         span_sb [0:DB-1];
    logic signed [MCWB-1:0] span_mb [0:DB-1];

    initial begin
        for (int k = 0; k < PA; k++) begin pre_sa[k]  = '0; pre_ma[k]  = '0; end
        for (int k = 0; k < DA; k++) begin span_sa[k] = '0; span_ma[k] = '0; end
        for (int k = 0; k < PB; k++) begin pre_sb[k]  = '0; pre_mb[k]  = '0; end
        for (int k = 0; k < DB; k++) begin span_sb[k] = '0; span_mb[k] = '0; end
    end

    always_ff @(posedge clk) begin
        if (valid_in) begin
            pre_sa[0] <= s_a_in;
            pre_ma[0] <= m01c_a_in;
            for (int k = 1; k < PA; k++) begin
                pre_sa[k] <= pre_sa[k-1];
                pre_ma[k] <= pre_ma[k-1];
            end
            span_sa[0] <= pre_sa[PA-1];
            span_ma[0] <= pre_ma[PA-1];
            for (int k = 1; k < DA; k++) begin
                span_sa[k] <= span_sa[k-1];
                span_ma[k] <= span_ma[k-1];
            end

            pre_sb[0] <= s_b_in;
            pre_mb[0] <= m01c_b_in;
            for (int k = 1; k < PB; k++) begin
                pre_sb[k] <= pre_sb[k-1];
                pre_mb[k] <= pre_mb[k-1];
            end
            span_sb[0] <= pre_sb[PB-1];
            span_mb[0] <= pre_mb[PB-1];
            for (int k = 1; k < DB; k++) begin
                span_sb[k] <= span_sb[k-1];
                span_mb[k] <= span_mb[k-1];
            end
        end
    end

    logic [5:0] col_fill_cnt;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            col_fill_cnt <= 6'd0;
        end else if (valid_in) begin
            if (col_fill_cnt < 6'd34) col_fill_cnt <= col_fill_cnt + 6'd1;
        end
    end

    logic [SWA-1:0]         sa_in_eff, sa_old_eff;
    logic signed [MCWA-1:0] ma_in_eff, ma_old_eff;
    logic [SWB-1:0]         sb_in_eff, sb_old_eff;
    logic signed [MCWB-1:0] mb_in_eff, mb_old_eff;

    assign sa_in_eff  = (col_fill_cnt >= 6'd3)  ? pre_sa[PA-1]  : '0;
    assign sa_old_eff = (col_fill_cnt >= 6'd34) ? span_sa[DA-1] : '0;
    assign ma_in_eff  = (col_fill_cnt >= 6'd3)  ? pre_ma[PA-1]  : '0;
    assign ma_old_eff = (col_fill_cnt >= 6'd34) ? span_ma[DA-1] : '0;

    assign sb_in_eff  = (col_fill_cnt >= 6'd9)  ? pre_sb[PB-1]  : '0;
    assign sb_old_eff = (col_fill_cnt >= 6'd28) ? span_sb[DB-1] : '0;
    assign mb_in_eff  = (col_fill_cnt >= 6'd9)  ? pre_mb[PB-1]  : '0;
    assign mb_old_eff = (col_fill_cnt >= 6'd28) ? span_mb[DB-1] : '0;

    logic signed [MW-1:0] sa_in_x, sa_old_x, ma_in_x, ma_old_x, t_a;
    logic signed [MW-1:0] sb_in_x, sb_old_x, mb_in_x, mb_old_x, t_b;

    assign sa_in_x  = $signed({{(MW-SWA){1'b0}}, sa_in_eff});
    assign sa_old_x = $signed({{(MW-SWA){1'b0}}, sa_old_eff});
    assign ma_in_x  = $signed({{(MW-MCWA){ma_in_eff[MCWA-1]}}, ma_in_eff});
    assign ma_old_x = $signed({{(MW-MCWA){ma_old_eff[MCWA-1]}}, ma_old_eff});
    assign t_a      = sa_in_x + sa_old_x;

    assign sb_in_x  = $signed({{(MW-SWB){1'b0}}, sb_in_eff});
    assign sb_old_x = $signed({{(MW-SWB){1'b0}}, sb_old_eff});
    assign mb_in_x  = $signed({{(MW-MCWB){mb_in_eff[MCWB-1]}}, mb_in_eff});
    assign mb_old_x = $signed({{(MW-MCWB){mb_old_eff[MCWB-1]}}, mb_old_eff});
    assign t_b      = sb_in_x + sb_old_x;

    // ---- U0: differences & 10-moment correction terms ----------------------
    logic signed [MW-1:0] corr10_a, d00_a, d01_a;
    logic signed [MW-1:0] corr10_b, d00_b, d01_b;
    logic                 v_u0;
    logic [TAG_W-1:0]     tag_u0;

    always_ff @(posedge clk) begin
        v_u0     <= rst_n & valid_in;
        tag_u0   <= tag_in;
        corr10_a <= (t_a <<< 4) - t_a + sa_old_x;   // 15*Sin_a + 16*Sout_a
        d00_a    <= sa_in_x - sa_old_x;
        d01_a    <= ma_in_x - ma_old_x;
        corr10_b <= (t_b <<< 3) + t_b + sb_old_x;   //  9*Sin_b + 10*Sout_b
        d00_b    <= sb_in_x - sb_old_x;
        d01_b    <= mb_in_x - mb_old_x;
    end

    // ---- U1: per-band recursive moment accumulators ------------------------
    logic signed [MW-1:0] r00_a, r10_a, r01_a;
    logic signed [MW-1:0] r00_b, r10_b, r01_b;
    logic                 v_u1;
    logic [TAG_W-1:0]     tag_u1;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            r00_a <= '0; r10_a <= '0; r01_a <= '0;
            r00_b <= '0; r10_b <= '0; r01_b <= '0;
            v_u1  <= 1'b0;
        end else begin
            v_u1 <= v_u0;
            if (v_u0) begin
                r00_a <= r00_a + d00_a;
                r10_a <= r10_a + r00_a - corr10_a;
                r01_a <= r01_a + d01_a;

                r00_b <= r00_b + d00_b;
                r10_b <= r10_b + r00_b - corr10_b;
                r01_b <= r01_b + d01_b;
            end
        end
        tag_u1 <= tag_u0;
    end

    // ---- U2: registered band combine ---------------------------------------
    logic signed [MW-1:0] r00_sum, r10_sum, r01_sum;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            r00_sum   <= '0;
            r10_sum   <= '0;
            r01_sum   <= '0;
            valid_out <= 1'b0;
        end else begin
            valid_out <= v_u1;
            if (v_u1) begin
                r00_sum <= r00_a + r00_b;
                r10_sum <= r10_a + r10_b;
                r01_sum <= r01_a + r01_b;
            end
        end
        tag_out <= tag_u1;
    end

    assign m00_out = r00_sum[M0W-1:0];
    assign m10_out = r10_sum;
    assign m01_out = r01_sum;
endmodule
