// ============================================================================
// orb_extractor_ip.sv
// KV260-ready AXI4-Lite + AXI4-Stream wrapper integrating:
//   * orb_input_fifo    : S_DATA_W-bit AXI-Stream pixel DMA slave -> 8-bit stream
//   * orb_frontend_top  : 4-level pyramid + oFAST + 64-sector orient + rBRIEF
//   * orb_record_writer : BRAM frame buffer -> 64B header + 40B records over
//                         64-bit little-endian AXI4-Stream
//
// AXI4-Lite Register Map (32-bit, byte addresses):
//   0x00 CTRL      W: bit0=start (clears done_sticky), bit1=abort (SW soft-reset)
//                  R: {27'd0, tlast_err, arb_ovf_any, kp_ovf_any, done_sticky, busy}
//   0x04 THR       R/W: {24'd0, thr[7:0]} (default vslam_cfg_pkg::FAST_THR, latched on start)
//   0x08 FRAME_ID  R/W: frame_id[31:0]
//   0x0C TS_LO     R/W: timestamp_ns[31:0]
//   0x10 TS_HI     R/W: timestamp_ns[63:32]
//   0x14 STATUS    R: {n_dropped[15:0], input_fifo_level[15:0]}
//   0x18 N_PIXELS  R: pixels consumed into orb_frontend_top for current/last frame
//   0x1C IMG_DIM   R: {IMG_H[15:0], IMG_W[15:0]}
//   0x20 ERR_STAT  R: {23'd0, tlast_err, arb_ovf_mask[3:0], kp_ovf_mask[3:0]}
//   0x24 TILE_CFG  R/W: {15'd0, en[0], max_hi[3:0], max_lo[3:0], thr_lo[7:0]} (default 0, latched on start)
//
// Active-low AXI reset (`aresetn`), internally inverted for sync active-high RTL.
// Between frames, `ST_RESET` pulses `fe_rst` cleanly without asserting `aresetn`.
// ============================================================================
`timescale 1ns/1ps
`default_nettype none

module orb_extractor_ip #(
    parameter int          S_DATA_W         = vslam_cfg_pkg::AXIS_PIX_W,
    parameter int          FIFO_DEPTH       = vslam_cfg_pkg::IN_FIFO_DEPTH,
    parameter int          IMG_W            = vslam_cfg_pkg::IMG_W,
    parameter int          IMG_H            = vslam_cfg_pkg::IMG_H,
    parameter int          ROUND            = vslam_cfg_pkg::PYR_ROUND,
    parameter int          ENABLE_EXTRACTOR = vslam_cfg_pkg::ENABLE_EXTRACTOR,
    parameter int          N_SECT           = vslam_cfg_pkg::N_SECT,
    parameter int          KP_FIFO_AW       = vslam_cfg_pkg::KP_FIFO_AW,
    parameter int          OUT_FIFO_AW      = vslam_cfg_pkg::OUT_FIFO_AW,
    parameter int          REC_AW           = vslam_cfg_pkg::REC_AW,
    parameter logic [31:0] MAGIC_ORBK       = vslam_cfg_pkg::MAGIC_ORBK,
    parameter logic [15:0] FMT_VER          = vslam_cfg_pkg::FMT_VER,
    parameter              PATTERN_FILE     = vslam_cfg_pkg::PATTERN_FILE
)(
    input  wire                  aclk,
    input  wire                  aresetn,

    // ---- AXI4-Lite slave (control & metadata)
    input  wire [5:0]            s_axi_awaddr,
    input  wire                  s_axi_awvalid,
    output logic                 s_axi_awready,
    input  wire [31:0]           s_axi_wdata,
    input  wire [3:0]            s_axi_wstrb,
    input  wire                  s_axi_wvalid,
    output logic                 s_axi_wready,
    output logic [1:0]           s_axi_bresp,
    output logic                 s_axi_bvalid,
    input  wire                  s_axi_bready,
    input  wire [5:0]            s_axi_araddr,
    input  wire                  s_axi_arvalid,
    output logic                 s_axi_arready,
    output logic [31:0]          s_axi_rdata,
    output logic [1:0]           s_axi_rresp,
    output logic                 s_axi_rvalid,
    input  wire                  s_axi_rready,

    // ---- AXI4-Stream slave (pixel DMA MM2S -> orb_input_fifo)
    input  wire [S_DATA_W-1:0]   s_axis_tdata,
    input  wire                  s_axis_tvalid,
    output logic                 s_axis_tready,
    input  wire                  s_axis_tlast,

    // ---- AXI4-Stream master (64-bit Buffer-A records -> AXI DMA S2MM)
    output logic [63:0]          m_axis_tdata,
    output logic                 m_axis_tvalid,
    input  wire                  m_axis_tready,
    output logic                 m_axis_tlast
);

    localparam int BYTES_PER_BEAT = S_DATA_W / 8;
    localparam int FRAME_PIXELS   = IMG_W * IMG_H;
    localparam int FRAME_BEATS    = (FRAME_PIXELS + BYTES_PER_BEAT - 1) / BYTES_PER_BEAT;

    typedef enum logic [2:0] {
        ST_IDLE   = 3'd0,
        ST_RESET  = 3'd1,
        ST_STREAM = 3'd2,
        ST_DRAIN  = 3'd3,
        ST_EMIT   = 3'd4,
        ST_ABORT  = 3'd5
    } state_t;

    state_t state;

    // Internal registers & counters
    logic [7:0]  thr_reg, active_thr;
    logic [31:0] tile_cfg_reg, active_tile_cfg;
    logic [31:0] frame_id_reg, active_frame_id;
    logic [31:0] ts_lo_reg, ts_hi_reg, active_ts_lo, active_ts_hi;
    logic        done_sticky;
    logic [1:0]  rst_cnt;
    logic [3:0]  drain_cnt;
    logic [31:0] beat_cnt;
    logic [31:0] pix_cnt;
    logic [15:0] last_n_dropped;
    logic [3:0]  kp_ovf_mask, arb_ovf_mask;
    logic        tlast_err;
    logic        short_frame, flush_extra;

    // Independent AXI4-Lite AW/W channel latches
    logic        aw_got, w_got;
    logic [5:0]  awaddr_q;
    logic [31:0] wdata_q;
    logic [3:0]  wstrb_q;

    logic        rw_frame_start;
    logic        rw_frame_done;

    // Datapath interconnect wires
    wire         rw_busy;
    wire [15:0]  rw_n_dropped;

    wire         rst           = ~aresetn;
    wire         fe_rst        = rst || (state == ST_RESET) || (state == ST_ABORT);
    wire         rw_abort_emit = (state == ST_ABORT) && rw_busy;
    wire         rw_rst        = rst || ((state == ST_ABORT) && !rw_busy);
    wire         busy          = (state != ST_IDLE);

    wire         fifo_s_tvalid;
    wire         fifo_s_tready;
    wire         fifo_pix_valid;
    wire [7:0]   fifo_pix_data;
    wire [15:0]  fifo_level;

    wire         fe_fvalid;
    wire [1:0]   fe_flevel;
    wire [11:0]  fe_fx, fe_fy, fe_fscore;
    wire [1:0]   fe_fquad;
    wire [3:0]   fe_fsector;
    wire [255:0] fe_fdesc;
    wire         fe_busy;
    wire [3:0]   fe_kp_ovf;
    wire [3:0]   fe_arb_ovf;

    // Beat/pixel gating for current frame
    wire accept_beats = (state == ST_STREAM) && !short_frame && (beat_cnt < 32'(FRAME_BEATS));
    assign fifo_s_tvalid = s_axis_tvalid && accept_beats;
    assign s_axis_tready = (fifo_s_tready && accept_beats) || flush_extra;

    wire fe_in_valid = (state == ST_STREAM) && fifo_pix_valid && (pix_cnt < 32'(FRAME_PIXELS));

    wire [15:0] status_ndrop = ((state == ST_EMIT) || (state == ST_IDLE)) ? last_n_dropped : rw_n_dropped;

    // ---- AXI4-Lite handshake & register file -------------------------------
    // AMBA AXI4-Lite: AWREADY/WREADY must not depend combinationally on *VALID
    assign s_axi_awready = !aw_got && !s_axi_bvalid;
    assign s_axi_wready  = !w_got  && !s_axi_bvalid;
    assign s_axi_bresp   = 2'b00;

    wire        aw_fire    = s_axi_awvalid && s_axi_awready;
    wire        w_fire     = s_axi_wvalid  && s_axi_wready;
    wire        wr_fire    = (aw_got || aw_fire) && (w_got || w_fire);
    wire [5:0]  eff_awaddr = aw_got ? awaddr_q : s_axi_awaddr;
    wire [31:0] eff_wdata  = w_got  ? wdata_q  : s_axi_wdata;
    wire [3:0]  eff_wstrb  = w_got  ? wstrb_q  : s_axi_wstrb;

    wire start_pulse = wr_fire && (eff_awaddr[5:2] == 4'h0) && eff_wstrb[0] &&  eff_wdata[0] && !eff_wdata[1];
    wire abort_pulse = wr_fire && (eff_awaddr[5:2] == 4'h0) && eff_wstrb[0] &&  eff_wdata[1];

    assign s_axi_arready = !s_axi_rvalid;
    assign s_axi_rresp   = 2'b00;

    always_ff @(posedge aclk) begin
        if (rst) begin
            s_axi_bvalid   <= 1'b0;
            s_axi_rvalid   <= 1'b0;
            s_axi_rdata    <= 32'd0;
            aw_got         <= 1'b0;
            w_got          <= 1'b0;
            awaddr_q       <= 6'd0;
            wdata_q        <= 32'd0;
            wstrb_q        <= 4'd0;
            state          <= ST_IDLE;
            thr_reg         <= 8'(vslam_cfg_pkg::FAST_THR);
            active_thr      <= 8'(vslam_cfg_pkg::FAST_THR);
            tile_cfg_reg    <= 32'd0;
            active_tile_cfg <= 32'd0;
            frame_id_reg    <= 32'd0;
            active_frame_id <= 32'd0;
            ts_lo_reg       <= 32'd0;
            ts_hi_reg       <= 32'd0;
            active_ts_lo    <= 32'd0;
            active_ts_hi    <= 32'd0;
            done_sticky     <= 1'b0;
            rst_cnt         <= 2'd0;
            drain_cnt       <= 4'd0;
            beat_cnt        <= 32'd0;
            pix_cnt         <= 32'd0;
            last_n_dropped  <= 16'd0;
            kp_ovf_mask     <= 4'd0;
            arb_ovf_mask    <= 4'd0;
            tlast_err       <= 1'b0;
            short_frame     <= 1'b0;
            flush_extra     <= 1'b0;
            rw_frame_start  <= 1'b0;
            rw_frame_done   <= 1'b0;
        end else begin
            rw_frame_start <= 1'b0;
            rw_frame_done  <= 1'b0;

            // Independent AW / W capture and committed write
            if (wr_fire) begin
                aw_got       <= 1'b0;
                w_got        <= 1'b0;
                s_axi_bvalid <= 1'b1;
                case (eff_awaddr[5:2])
                    4'h1: if (eff_wstrb[0]) thr_reg <= eff_wdata[7:0];
                    4'h2: for (int b = 0; b < 4; b++) begin
                        if (eff_wstrb[b]) frame_id_reg[b*8 +: 8] <= eff_wdata[b*8 +: 8];
                    end
                    4'h3: for (int b = 0; b < 4; b++) begin
                        if (eff_wstrb[b]) ts_lo_reg[b*8 +: 8] <= eff_wdata[b*8 +: 8];
                    end
                    4'h4: for (int b = 0; b < 4; b++) begin
                        if (eff_wstrb[b]) ts_hi_reg[b*8 +: 8] <= eff_wdata[b*8 +: 8];
                    end
                    4'h9: begin
                        if (eff_wstrb[0]) tile_cfg_reg[7:0]  <= eff_wdata[7:0];
                        if (eff_wstrb[1]) tile_cfg_reg[15:8] <= eff_wdata[15:8];
                        if (eff_wstrb[2]) tile_cfg_reg[16]   <= eff_wdata[16];
                        tile_cfg_reg[31:17] <= 15'd0;
                    end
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
                if (s_axi_bvalid && s_axi_bready) begin
                    s_axi_bvalid <= 1'b0;
                end
            end

            // AXI4-Lite read response
            if (s_axi_arvalid && s_axi_arready) begin
                s_axi_rvalid <= 1'b1;
                case (s_axi_araddr[5:2])
                    4'h0:    s_axi_rdata <= {27'd0, tlast_err, (|arb_ovf_mask), (|kp_ovf_mask), done_sticky, busy};
                    4'h1:    s_axi_rdata <= {24'd0, thr_reg};
                    4'h2:    s_axi_rdata <= frame_id_reg;
                    4'h3:    s_axi_rdata <= ts_lo_reg;
                    4'h4:    s_axi_rdata <= ts_hi_reg;
                    4'h5:    s_axi_rdata <= {status_ndrop, fifo_level};
                    4'h6:    s_axi_rdata <= pix_cnt;
                    4'h7:    s_axi_rdata <= {16'(IMG_H), 16'(IMG_W)};
                    4'h8:    s_axi_rdata <= {23'd0, tlast_err, arb_ovf_mask, kp_ovf_mask};
                    4'h9:    s_axi_rdata <= {15'd0, tile_cfg_reg[16:0]};
                    default: s_axi_rdata <= 32'd0;
                endcase
            end else if (s_axi_rvalid && s_axi_rready) begin
                s_axi_rvalid <= 1'b0;
            end

            // Latch sticky internal overflow flags during active frame processing
            if ((state == ST_STREAM) || (state == ST_DRAIN)) begin
                kp_ovf_mask  <= kp_ovf_mask  | fe_kp_ovf;
                arb_ovf_mask <= arb_ovf_mask | fe_arb_ovf;
            end

            // Drain excess MM2S beats after oversized frame until closing TLAST
            if (flush_extra && s_axis_tvalid && s_axis_tlast) begin
                flush_extra <= 1'b0;
            end

            // Frame capture & extraction FSM (SW abort takes priority in any state)
            if (abort_pulse) begin
                done_sticky    <= 1'b0;
                rst_cnt        <= 2'd0;
                drain_cnt      <= 4'd0;
                beat_cnt       <= 32'd0;
                pix_cnt        <= 32'd0;
                last_n_dropped <= 16'd0;
                kp_ovf_mask    <= 4'd0;
                arb_ovf_mask   <= 4'd0;
                tlast_err      <= 1'b0;
                short_frame    <= 1'b0;
                flush_extra    <= 1'b0;
                state          <= ST_ABORT;
            end else begin
                case (state)
                    ST_IDLE: begin
                        if (start_pulse) begin
                            done_sticky     <= 1'b0;
                            rst_cnt         <= 2'd0;
                            drain_cnt       <= 4'd0;
                            beat_cnt        <= 32'd0;
                            pix_cnt         <= 32'd0;
                            last_n_dropped  <= 16'd0;
                            kp_ovf_mask     <= 4'd0;
                            arb_ovf_mask    <= 4'd0;
                            tlast_err       <= 1'b0;
                            short_frame     <= 1'b0;
                            flush_extra     <= 1'b0;
                            active_thr      <= thr_reg;
                            active_tile_cfg <= tile_cfg_reg;
                            active_frame_id <= frame_id_reg;
                            active_ts_lo    <= ts_lo_reg;
                            active_ts_hi    <= ts_hi_reg;
                            state           <= ST_RESET;
                        end
                    end

                    ST_RESET: begin
                        if (rst_cnt == 2'd2) begin
                            rw_frame_start <= 1'b1;
                            state          <= ST_STREAM;
                        end else begin
                            rst_cnt <= rst_cnt + 2'd1;
                        end
                    end

                    ST_STREAM: begin
                        if (fifo_s_tvalid && fifo_s_tready) begin
                            beat_cnt <= beat_cnt + 32'd1;
                            if ((beat_cnt < 32'(FRAME_BEATS - 1)) && s_axis_tlast) begin
                                tlast_err   <= 1'b1;
                                short_frame <= 1'b1;
                            end else if ((beat_cnt == 32'(FRAME_BEATS - 1)) && !s_axis_tlast) begin
                                tlast_err   <= 1'b1;
                                flush_extra <= 1'b1;
                            end
                        end
                        if (fe_in_valid) begin
                            pix_cnt <= pix_cnt + 32'd1;
                            if (pix_cnt == 32'(FRAME_PIXELS - 1)) begin
                                drain_cnt <= 4'd0;
                                state     <= ST_DRAIN;
                            end
                        end else if (short_frame && !fifo_pix_valid && (fifo_level == 16'd0)) begin
                            drain_cnt <= 4'd0;
                            state     <= ST_DRAIN;
                        end
                    end

                    ST_DRAIN: begin
                        if (drain_cnt < 4'd14) begin
                            drain_cnt <= drain_cnt + 4'd1;
                        end else if (!fe_busy && !flush_extra) begin
                            last_n_dropped <= rw_n_dropped;
                            rw_frame_done  <= 1'b1;
                            state          <= ST_EMIT;
                        end
                    end

                    ST_EMIT: begin
                        if (m_axis_tvalid && m_axis_tready && m_axis_tlast) begin
                            done_sticky <= 1'b1;
                            state       <= ST_IDLE;
                        end
                    end

                    ST_ABORT: begin
                        if (rst_cnt != 2'd2) begin
                            rst_cnt <= rst_cnt + 2'd1;
                        end else if (!rw_busy) begin
                            state <= ST_IDLE;
                        end
                    end

                    default: state <= ST_IDLE;
                endcase
            end
        end
    end

    // ---- Datapath sub-modules ----------------------------------------------
    orb_input_fifo #(
        .S_DATA_W (S_DATA_W),
        .DEPTH    (FIFO_DEPTH)
    ) u_in_fifo (
        .clk       (aclk),
        .rst       (fe_rst),
        .s_tdata   (s_axis_tdata),
        .s_tvalid  (fifo_s_tvalid),
        .s_tready  (fifo_s_tready),
        .pix_valid (fifo_pix_valid),
        .pix_data  (fifo_pix_data),
        .level     (fifo_level)
    );

    orb_frontend_top #(
        .IMG_W            (IMG_W),
        .IMG_H            (IMG_H),
        .ROUND            (ROUND),
        .ENABLE_EXTRACTOR (ENABLE_EXTRACTOR),
        .N_SECT           (N_SECT),
        .KP_FIFO_AW       (KP_FIFO_AW),
        .OUT_FIFO_AW      (OUT_FIFO_AW),
        .PATTERN_FILE     (PATTERN_FILE)
    ) u_fe (
        .clk           (aclk),
        .rst           (fe_rst),
        .in_valid      (fe_in_valid),
        .in_pixel      (fifo_pix_data),
        .thr           (active_thr),
        .tile_cfg      (active_tile_cfg),
        .l0_g_valid    (), .l0_g_pixel (), .l0_fs_valid (), .l0_fs_score (), .l0_kp_valid (), .l0_kp_data (),
        .l1_g_valid    (), .l1_g_pixel (), .l1_fs_valid (), .l1_fs_score (), .l1_kp_valid (), .l1_kp_data (),
        .l2_g_valid    (), .l2_g_pixel (), .l2_fs_valid (), .l2_fs_score (), .l2_kp_valid (), .l2_kp_data (),
        .l3_g_valid    (), .l3_g_pixel (), .l3_fs_valid (), .l3_fs_score (), .l3_kp_valid (), .l3_kp_data (),
        .l0_feat_valid (), .l0_feat_x  (), .l0_feat_y   (), .l0_feat_score(), .l0_feat_quad(), .l0_feat_sector(), .l0_feat_desc(),
        .l1_feat_valid (), .l1_feat_x  (), .l1_feat_y   (), .l1_feat_score(), .l1_feat_quad(), .l1_feat_sector(), .l1_feat_desc(),
        .l2_feat_valid (), .l2_feat_x  (), .l2_feat_y   (), .l2_feat_score(), .l2_feat_quad(), .l2_feat_sector(), .l2_feat_desc(),
        .l3_feat_valid (), .l3_feat_x  (), .l3_feat_y   (), .l3_feat_score(), .l3_feat_quad(), .l3_feat_sector(), .l3_feat_desc(),
        .feat_valid    (fe_fvalid),
        .feat_level    (fe_flevel),
        .feat_x        (fe_fx),
        .feat_y        (fe_fy),
        .feat_score    (fe_fscore),
        .feat_quad     (fe_fquad),
        .feat_sector   (fe_fsector),
        .feat_desc     (fe_fdesc),
        .busy          (fe_busy),
        .kp_ovf        (fe_kp_ovf),
        .arb_ovf       (fe_arb_ovf)
    );

    orb_record_writer #(
        .IMG_W      (IMG_W),
        .IMG_H      (IMG_H),
        .REC_AW     (REC_AW),
        .MAGIC_ORBK (MAGIC_ORBK),
        .FMT_VER    (FMT_VER)
    ) u_rw (
        .clk                (aclk),
        .rst                (rw_rst),
        .frame_start        (rw_frame_start),
        .frame_done         (rw_frame_done),
        .abort_emit         (rw_abort_emit),
        .frame_id           (active_frame_id),
        .frame_timestamp_ns ({active_ts_hi, active_ts_lo}),
        .feat_valid         (fe_fvalid),
        .feat_level         (fe_flevel),
        .feat_x             (fe_fx),
        .feat_y             (fe_fy),
        .feat_score         (fe_fscore),
        .feat_quad          (fe_fquad),
        .feat_sector        (fe_fsector),
        .feat_desc          (fe_fdesc),
        .m_axis_tvalid      (m_axis_tvalid),
        .m_axis_tready      (m_axis_tready),
        .m_axis_tdata       (m_axis_tdata),
        .m_axis_tlast       (m_axis_tlast),
        .busy               (rw_busy),
        .n_dropped          (rw_n_dropped)
    );

endmodule

`default_nettype wire
