// orb_match_top.sv - ORB matcher IP: AXI-Lite registers + AXI-Stream data.
//
// Block design on the KV260: the PS writes the registers over AXI-Lite and an
// AXI DMA streams the input words in (MM2S) and the results out (S2MM).
//
// Registers (32-bit, byte addresses):
//   0x00 CTRL       W: bit0 = start, bit1 = abort (SW soft-reset)
//                   R: bit0 = busy, bit1 = done (sticky), bit2 = cfg_clamp (sticky)
//   0x04 N_TRAIN    number of train keypoints (0..8192)
//   0x08 N_QUERY    number of query keypoints (0..8192)
//   0x0C TH_DIST    distance threshold (ORB-SLAM3 init: 50)
//   0x10 FLAGS      bit0 = one_to_one (STEP 5 rule), bit1 = check_orient (STEP 6)
//   0x14 N_MATCHES  R: number of matches of the last run
module orb_match_top
    import orb_match_pkg::*;
(
    input  logic        aclk,
    input  logic        aresetn,

    // ---- AXI4-Lite slave (control)
    input  logic [5:0]  s_axi_awaddr,
    input  logic        s_axi_awvalid,
    output logic        s_axi_awready,
    input  logic [31:0] s_axi_wdata,
    input  logic [3:0]  s_axi_wstrb,
    input  logic        s_axi_wvalid,
    output logic        s_axi_wready,
    output logic [1:0]  s_axi_bresp,
    output logic        s_axi_bvalid,
    input  logic        s_axi_bready,
    input  logic [5:0]  s_axi_araddr,
    input  logic        s_axi_arvalid,
    output logic        s_axi_arready,
    output logic [31:0] s_axi_rdata,
    output logic [1:0]  s_axi_rresp,
    output logic        s_axi_rvalid,
    input  logic        s_axi_rready,

    // ---- AXI4-Stream in (64-bit) and out (32-bit)
    input  logic [63:0] s_axis_tdata,
    input  logic        s_axis_tvalid,
    output logic        s_axis_tready,
    output logic [31:0] m_axis_tdata,
    output logic        m_axis_tvalid,
    input  logic        m_axis_tready,
    output logic        m_axis_tlast
);

    // ------------------------------------------------------------ registers
    localparam logic [31:0] MAX_TRAIN_U32 = 32'(MAX_TRAIN);
    localparam logic [31:0] MAX_QUERY_U32 = 32'(MAX_QUERY);
    localparam logic [31:0] MAX_TH_U32    = 32'(vslam_cfg_pkg::BRIEF_BITS); // 256 (max 256b Hamming; < DIST_NONE=511)

    logic [31:0]       n_train, n_query, th_dist;
    logic [CNT_W-1:0]  act_n_train, act_n_query;
    logic [DIST_W-1:0] act_th_dist;
    logic              one_to_one, check_orient, act_one_to_one, act_check_orient;
    logic              start, abort, busy, done, done_sticky, cfg_clamp;
    logic [15:0]       n_matches;

    // ---- write channel: accept address and data independently, honor wstrb
    logic        aw_got, w_got;
    logic [5:0]  awaddr_q;
    logic [31:0] wdata_q;
    logic [3:0]  wstrb_q;

    assign s_axi_awready = !aw_got && !s_axi_bvalid;
    assign s_axi_wready  = !w_got  && !s_axi_bvalid;
    assign s_axi_bresp   = 2'b00;

    logic        aw_fire, w_fire, wr_fire;
    logic [5:0]  eff_awaddr;
    logic [31:0] eff_wdata, wmask;
    logic [3:0]  eff_wstrb;

    assign aw_fire    = s_axi_awvalid && s_axi_awready;
    assign w_fire     = s_axi_wvalid  && s_axi_wready;
    assign wr_fire    = (aw_got || aw_fire) && (w_got || w_fire);
    assign eff_awaddr = aw_got ? awaddr_q : s_axi_awaddr;
    assign eff_wdata  = w_got  ? wdata_q  : s_axi_wdata;
    assign eff_wstrb  = w_got  ? wstrb_q  : s_axi_wstrb;
    assign wmask      = {{8{eff_wstrb[3]}}, {8{eff_wstrb[2]}}, {8{eff_wstrb[1]}}, {8{eff_wstrb[0]}}};

    always_ff @(posedge aclk) begin
        if (!aresetn) begin
            s_axi_bvalid     <= 1'b0;
            aw_got           <= 1'b0;
            w_got            <= 1'b0;
            awaddr_q         <= '0;
            wdata_q          <= '0;
            wstrb_q          <= '0;
            start            <= 1'b0;
            abort            <= 1'b0;
            n_train          <= 32'd0;
            n_query          <= 32'd0;
            th_dist          <= 32'(vslam_cfg_pkg::MATCH_TH_DIST);
            one_to_one       <= (vslam_cfg_pkg::MATCH_ONE_TO_ONE != 0);
            check_orient     <= (vslam_cfg_pkg::MATCH_CHECK_ORIENT != 0);
            act_n_train      <= '0;
            act_n_query      <= '0;
            act_th_dist      <= vslam_cfg_pkg::MATCH_TH_DIST[DIST_W-1:0];
            act_one_to_one   <= (vslam_cfg_pkg::MATCH_ONE_TO_ONE != 0);
            act_check_orient <= (vslam_cfg_pkg::MATCH_CHECK_ORIENT != 0);
            done_sticky      <= 1'b0;
            cfg_clamp        <= 1'b0;
        end else begin
            start <= 1'b0;
            abort <= 1'b0;
            if (done)
                done_sticky <= 1'b1;
            if (wr_fire) begin
                aw_got       <= 1'b0;
                w_got        <= 1'b0;
                s_axi_bvalid <= 1'b1;
                case (eff_awaddr[5:2])
                    4'h0: if (eff_wstrb[0]) begin
                              if (eff_wdata[1]) begin
                                  abort       <= 1'b1;
                                  done_sticky <= 1'b0;
                                  cfg_clamp   <= 1'b0;
                              end else if (eff_wdata[0] && !busy) begin
                                  start            <= 1'b1;
                                  done_sticky      <= 1'b0;
                                  act_n_train      <= (n_train > MAX_TRAIN_U32) ? CNT_W'(MAX_TRAIN)                  : n_train[CNT_W-1:0];
                                  act_n_query      <= (n_query > MAX_QUERY_U32) ? CNT_W'(MAX_QUERY)                  : n_query[CNT_W-1:0];
                                  act_th_dist      <= (th_dist > MAX_TH_U32)    ? DIST_W'(vslam_cfg_pkg::BRIEF_BITS) : th_dist[DIST_W-1:0];
                                  act_one_to_one   <= one_to_one;
                                  act_check_orient <= check_orient;
                                  cfg_clamp        <= (n_train > MAX_TRAIN_U32) || (n_query > MAX_QUERY_U32) || (th_dist > MAX_TH_U32);
                              end
                          end
                    4'h1: n_train <= (n_train & ~wmask) | (eff_wdata & wmask);
                    4'h2: n_query <= (n_query & ~wmask) | (eff_wdata & wmask);
                    4'h3: th_dist <= (th_dist & ~wmask) | (eff_wdata & wmask);
                    4'h4: if (eff_wstrb[0]) {check_orient, one_to_one} <= eff_wdata[1:0];
                    default: ;
                endcase
            end else begin
                if (aw_fire) begin
                    aw_got   <= 1'b1;
                    awaddr_q <= s_axi_awaddr;
                end
                if (w_fire) begin
                    w_got   <= 1'b1;
                    wdata_q <= s_axi_wdata;
                    wstrb_q <= s_axi_wstrb;
                end
                if (s_axi_bvalid && s_axi_bready)
                    s_axi_bvalid <= 1'b0;
            end
        end
    end

    // ---- read channel
    assign s_axi_arready = !s_axi_rvalid;
    assign s_axi_rresp   = 2'b00;

    always_ff @(posedge aclk) begin
        if (!aresetn) begin
            s_axi_rvalid <= 1'b0;
            s_axi_rdata  <= '0;
        end else if (s_axi_arvalid && s_axi_arready) begin
            s_axi_rvalid <= 1'b1;
            case (s_axi_araddr[5:2])
                4'h0:    s_axi_rdata <= {29'b0, cfg_clamp, done_sticky, busy};
                4'h1:    s_axi_rdata <= n_train;
                4'h2:    s_axi_rdata <= n_query;
                4'h3:    s_axi_rdata <= th_dist;
                4'h4:    s_axi_rdata <= {30'b0, check_orient, one_to_one};
                4'h5:    s_axi_rdata <= {16'b0, n_matches};
                default: s_axi_rdata <= '0;
            endcase
        end else if (s_axi_rvalid && s_axi_rready) begin
            s_axi_rvalid <= 1'b0;
        end
    end

    // ------------------------------------------------------------ the matcher
    orb_match_core u_core (
        .clk         (aclk),
        .rst_n       (aresetn),
        .start       (start),
        .abort       (abort),
        .n_train     (act_n_train),
        .n_query     (act_n_query),
        .th_dist     (act_th_dist),
        .one_to_one  (act_one_to_one),
        .check_orient(act_check_orient),
        .busy        (busy),
        .done        (done),
        .n_matches   (n_matches),
        .s_tdata     (s_axis_tdata),
        .s_tvalid    (s_axis_tvalid),
        .s_tready    (s_axis_tready),
        .m_tdata     (m_axis_tdata),
        .m_tvalid    (m_axis_tvalid),
        .m_tready    (m_axis_tready),
        .m_tlast     (m_axis_tlast)
    );

endmodule
