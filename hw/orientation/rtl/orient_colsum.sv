// -----------------------------------------------------------------------------
// orient_colsum.sv  --  dual-band octagon column adder trees
//   Splits each 37-row column (y = -18..+18) into two disjoint horizontal-band
//   slices centered on y = 0 (31 rows total, clipping outer corners |y|>15):
//     Band A (inner 19 rows, y = -9..+9):   S_A(C) = sum(I), m01_A(C) = sum(y*I)
//     Band B (outer 12 rows, |y| = 10..15): S_B(C) = sum(I), m01_B(C) = sum(y*I)
//
//   m01_A(C) = sum_{y=1..9}   y * (I(+y) - I(-y))  -> 2 + ceil(log2(9))  = 6 clks
//   m01_B(C) = sum_{y=10..15} y * (I(+y) - I(-y))  -> 2 + ceil(log2(6))  = 5 clks -> aligned to 6
//   S_A(C)   : 19-input unsigned tree              -> ceil(log2(19))     = 5 clks -> aligned to 6
//   S_B(C)   : 12-input unsigned tree              -> ceil(log2(12))     = 4 clks -> aligned to 6
//   Unified latency = 6 clocks.
// -----------------------------------------------------------------------------
module orient_colsum #(
    parameter int PIX_W = vslam_cfg_pkg::PIX_W,
    parameter int TAG_W = 1,
    parameter int SWA   = PIX_W + 5,    // Band A sum width (19 px * 255 = 4845 <= 8191)
    parameter int MCWA  = PIX_W + 9,    // Band A m01(C) signed width
    parameter int SWB   = PIX_W + 4,    // Band B sum width (12 px * 255 = 3060 <= 4095)
    parameter int MCWB  = PIX_W + 8     // Band B m01(C) signed width
)(
    input  logic                      clk,
    input  logic                      rst_n,
    input  logic                      valid_in,
    input  logic [37*PIX_W-1:0]       col_data,
    input  logic [TAG_W-1:0]          tag_in,
    output logic                      valid_out,
    output logic [SWA-1:0]            s_a_out,
    output logic signed [MCWA-1:0]    m01c_a_out,
    output logic [SWB-1:0]            s_b_out,
    output logic signed [MCWB-1:0]    m01c_b_out,
    output logic [TAG_W-1:0]          tag_out
);
    localparam int TW       = PIX_W + 5;           // y*d width (max |15*255| = 3825 < 4096)
    localparam int LM       = 6;                   // unified module latency (clocks)
    localparam int LSA      = $clog2(19);          // 5
    localparam int LSB      = $clog2(12);          // 4
    localparam int LMA      = 2 + $clog2(9);       // 6
    localparam int LMB      = 2 + $clog2(6);       // 5
    localparam int ALIGN_SA = LM - LSA;            // 1
    localparam int ALIGN_SB = LM - LSB;            // 2
    localparam int ALIGN_MB = LM - LMB;            // 1

    // ---- Slice Band A (y=-9..+9 -> idx 9..27) and Band B (|y|=10..15 -> idx 3..8, 28..33) ----
    logic [19*PIX_W-1:0] col_a;
    logic [12*PIX_W-1:0] col_b;
    assign col_a = col_data[9*PIX_W +: 19*PIX_W];
    assign col_b = {col_data[28*PIX_W +: 6*PIX_W], col_data[3*PIX_W +: 6*PIX_W]};

    // ---- Band A & Band B column pixel sums ----------------------------------
    logic [SWA-1:0] sa_tree;
    pipelined_adder_tree #(.N(19), .W(PIX_W), .SIGNED(1'b0))
        u_sa (.clk(clk), .din(col_a), .dout(sa_tree));

    logic [SWB-1:0] sb_tree;
    pipelined_adder_tree #(.N(12), .W(PIX_W), .SIGNED(1'b0))
        u_sb (.clk(clk), .din(col_b), .dout(sb_tree));

    // ---- Band A m01(C): y = 1..9 -------------------------------------------
    logic signed [PIX_W:0] da [0:8];
    logic signed [TW-1:0]  ta [0:8];
    logic [9*TW-1:0]       ta_bus;

    genvar y;
    generate
        for (y = 1; y <= 9; y++) begin : g_ma
            always_ff @(posedge clk) begin
                da[y-1] <= $signed({1'b0, col_data[(18+y)*PIX_W +: PIX_W]})
                         - $signed({1'b0, col_data[(18-y)*PIX_W +: PIX_W]});
                ta[y-1] <= da[y-1] * $signed(TW'(y));
            end
            assign ta_bus[(y-1)*TW +: TW] = ta[y-1];
        end
    endgenerate

    logic signed [MCWA-1:0] ma_tree;
    pipelined_adder_tree #(.N(9), .W(TW), .SIGNED(1'b1))
        u_ma (.clk(clk), .din(ta_bus), .dout(ma_tree));

    // ---- Band B m01(C): y = 10..15 -----------------------------------------
    logic signed [PIX_W:0] db [0:5];
    logic signed [TW-1:0]  tb [0:5];
    logic [6*TW-1:0]       tb_bus;

    generate
        for (y = 10; y <= 15; y++) begin : g_mb
            always_ff @(posedge clk) begin
                db[y-10] <= $signed({1'b0, col_data[(18+y)*PIX_W +: PIX_W]})
                          - $signed({1'b0, col_data[(18-y)*PIX_W +: PIX_W]});
                tb[y-10] <= db[y-10] * $signed(TW'(y));
            end
            assign tb_bus[(y-10)*TW +: TW] = tb[y-10];
        end
    endgenerate

    logic signed [MCWB-1:0] mb_tree;
    pipelined_adder_tree #(.N(6), .W(TW), .SIGNED(1'b1))
        u_mb (.clk(clk), .din(tb_bus), .dout(mb_tree));

    // ---- Latency alignment to LM = 6 clocks & valid/tag pipeline -----------
    logic [SWA-1:0]        sa_dly [0:ALIGN_SA-1];
    logic [SWB-1:0]        sb_dly [0:ALIGN_SB-1];
    logic signed [MCWB-1:0] mb_dly [0:ALIGN_MB-1];
    logic [LM-1:0]         vp;
    logic [TAG_W-1:0]      tp [0:LM-1];

    always_ff @(posedge clk) begin
        sa_dly[0] <= sa_tree;
        for (int j = 1; j < ALIGN_SA; j++) sa_dly[j] <= sa_dly[j-1];

        sb_dly[0] <= sb_tree;
        for (int j = 1; j < ALIGN_SB; j++) sb_dly[j] <= sb_dly[j-1];

        mb_dly[0] <= mb_tree;
        for (int j = 1; j < ALIGN_MB; j++) mb_dly[j] <= mb_dly[j-1];

        vp    <= rst_n ? {vp[LM-2:0], valid_in} : '0;
        tp[0] <= tag_in;
        for (int j = 1; j < LM; j++) tp[j] <= tp[j-1];
    end

    assign s_a_out    = sa_dly[ALIGN_SA-1];
    assign m01c_a_out = ma_tree;
    assign s_b_out    = sb_dly[ALIGN_SB-1];
    assign m01c_b_out = mb_dly[ALIGN_MB-1];
    assign valid_out  = vp[LM-1];
    assign tag_out    = tp[LM-1];
endmodule
