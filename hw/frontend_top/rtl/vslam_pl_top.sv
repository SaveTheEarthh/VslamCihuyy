// ============================================================================
// vslam_pl_top.sv
// Unified KV260 Programmable-Logic Frontend Top Level combining:
//   * u_extractor (orb_extractor_ip) : 32b PIX AXIS -> 64b Buffer-A Record AXIS
//   * u_matcher   (orb_match_top)    : 64b Buffer-B AXIS -> 32b Match AXIS
//   * Unified AXI4-Lite 1-to-2 slave decoder:
//       - 0x000..0x03F (addr[8] == 0) -> u_extractor
//       - 0x100..0x13F (addr[8] == 1) -> u_matcher
//
// Single clock domain (`aclk`), synchronous/active-low AXI reset (`aresetn`).
// ============================================================================
`timescale 1ns/1ps
`default_nettype none

module vslam_pl_top #(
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

    // ---- Unified AXI4-Lite slave (0x000 = Extractor, 0x100 = Matcher)
    input  wire [11:0]           s_axi_awaddr,
    input  wire                  s_axi_awvalid,
    output logic                 s_axi_awready,
    input  wire [31:0]           s_axi_wdata,
    input  wire [3:0]            s_axi_wstrb,
    input  wire                  s_axi_wvalid,
    output logic                 s_axi_wready,
    output logic [1:0]           s_axi_bresp,
    output logic                 s_axi_bvalid,
    input  wire                  s_axi_bready,
    input  wire [11:0]           s_axi_araddr,
    input  wire                  s_axi_arvalid,
    output logic                 s_axi_arready,
    output logic [31:0]          s_axi_rdata,
    output logic [1:0]           s_axi_rresp,
    output logic                 s_axi_rvalid,
    input  wire                  s_axi_rready,

    // ---- DMA0: Extractor pixel input & record output
    input  wire [S_DATA_W-1:0]   s_axis_pix_tdata,
    input  wire                  s_axis_pix_tvalid,
    output logic                 s_axis_pix_tready,
    input  wire                  s_axis_pix_tlast,
    output logic [63:0]          m_axis_rec_tdata,
    output logic                 m_axis_rec_tvalid,
    input  wire                  m_axis_rec_tready,
    output logic                 m_axis_rec_tlast,

    // ---- DMA1: Matcher input & output
    input  wire [63:0]           s_axis_match_tdata,
    input  wire                  s_axis_match_tvalid,
    output logic                 s_axis_match_tready,
    output logic [31:0]          m_axis_match_tdata,
    output logic                 m_axis_match_tvalid,
    input  wire                  m_axis_match_tready,
    output logic                 m_axis_match_tlast
);

    // ---- AXI4-Lite sub-bus wires -------------------------------------------
    logic        ext_awvalid, ext_awready, ext_wvalid, ext_wready;
    logic [1:0]  ext_bresp;
    logic        ext_bvalid, ext_bready;
    logic        ext_arvalid, ext_arready;
    logic [31:0] ext_rdata;
    logic [1:0]  ext_rresp;
    logic        ext_rvalid, ext_rready;

    logic        mat_awvalid, mat_awready, mat_wvalid, mat_wready;
    logic [1:0]  mat_bresp;
    logic        mat_bvalid, mat_bready;
    logic        mat_arvalid, mat_arready;
    logic [31:0] mat_rdata;
    logic [1:0]  mat_rresp;
    logic        mat_rvalid, mat_rready;

    typedef enum logic [1:0] {
        WR_ACCEPT = 2'd0,
        WR_FWD    = 2'd1,
        WR_RESP   = 2'd2
    } wr_state_t;

    typedef enum logic [1:0] {
        RD_ACCEPT = 2'd0,
        RD_FWD    = 2'd1,
        RD_RESP   = 2'd2
    } rd_state_t;

    wr_state_t   wr_state;
    rd_state_t   rd_state;
    logic        aw_got, w_got, wr_sel, sub_aw_v, sub_w_v;
    logic        rd_sel;
    logic [5:0]  awaddr_q, araddr_q;
    logic [31:0] wdata_q;
    logic [3:0]  wstrb_q;

    // Registered AMBA AXI4-Lite 1-to-2 decode (addr[8] == 0 -> extractor, 1 -> matcher)
    assign s_axi_awready = (wr_state == WR_ACCEPT) && !aw_got;
    assign s_axi_wready  = (wr_state == WR_ACCEPT) && !w_got;
    assign ext_awvalid   = (wr_state == WR_FWD) && !wr_sel && sub_aw_v;
    assign ext_wvalid    = (wr_state == WR_FWD) && !wr_sel && sub_w_v;
    assign mat_awvalid   = (wr_state == WR_FWD) &&  wr_sel && sub_aw_v;
    assign mat_wvalid    = (wr_state == WR_FWD) &&  wr_sel && sub_w_v;
    assign s_axi_bvalid  = (wr_state == WR_RESP) && (wr_sel ? mat_bvalid : ext_bvalid);
    assign s_axi_bresp   = wr_sel ? mat_bresp : ext_bresp;
    assign ext_bready    = (wr_state == WR_RESP) && !wr_sel && s_axi_bready;
    assign mat_bready    = (wr_state == WR_RESP) &&  wr_sel && s_axi_bready;

    wire aw_fire = s_axi_awvalid && s_axi_awready;
    wire w_fire  = s_axi_wvalid  && s_axi_wready;

    wire sel_aw_ack = !sub_aw_v || (wr_sel ? mat_awready : ext_awready);
    wire sel_w_ack  = !sub_w_v  || (wr_sel ? mat_wready  : ext_wready);

    // Read channel 1-to-2 decode
    assign s_axi_arready = (rd_state == RD_ACCEPT);
    assign ext_arvalid   = (rd_state == RD_FWD) && !rd_sel;
    assign mat_arvalid   = (rd_state == RD_FWD) &&  rd_sel;
    assign s_axi_rvalid  = (rd_state == RD_RESP) && (rd_sel ? mat_rvalid : ext_rvalid);
    assign s_axi_rdata   = rd_sel ? mat_rdata : ext_rdata;
    assign s_axi_rresp   = rd_sel ? mat_rresp : ext_rresp;
    assign ext_rready    = (rd_state == RD_RESP) && !rd_sel && s_axi_rready;
    assign mat_rready    = (rd_state == RD_RESP) &&  rd_sel && s_axi_rready;

    always_ff @(posedge aclk) begin
        if (!aresetn) begin
            wr_state <= WR_ACCEPT;
            rd_state <= RD_ACCEPT;
            aw_got   <= 1'b0;
            w_got    <= 1'b0;
            wr_sel   <= 1'b0;
            rd_sel   <= 1'b0;
            sub_aw_v <= 1'b0;
            sub_w_v  <= 1'b0;
            awaddr_q <= 6'd0;
            araddr_q <= 6'd0;
            wdata_q  <= 32'd0;
            wstrb_q  <= 4'd0;
        end else begin
            case (wr_state)
                WR_ACCEPT: begin
                    if (aw_fire) begin
                        awaddr_q <= s_axi_awaddr[5:0];
                        wr_sel   <= s_axi_awaddr[8];
                    end
                    if (w_fire) begin
                        wdata_q <= s_axi_wdata;
                        wstrb_q <= s_axi_wstrb;
                    end
                    if ((aw_got || aw_fire) && (w_got || w_fire)) begin
                        aw_got   <= 1'b0;
                        w_got    <= 1'b0;
                        sub_aw_v <= 1'b1;
                        sub_w_v  <= 1'b1;
                        wr_state <= WR_FWD;
                    end else begin
                        if (aw_fire) aw_got <= 1'b1;
                        if (w_fire)  w_got  <= 1'b1;
                    end
                end

                WR_FWD: begin
                    if (sub_aw_v && (wr_sel ? mat_awready : ext_awready))
                        sub_aw_v <= 1'b0;
                    if (sub_w_v  && (wr_sel ? mat_wready  : ext_wready))
                        sub_w_v  <= 1'b0;
                    if (sel_aw_ack && sel_w_ack)
                        wr_state <= WR_RESP;
                end

                WR_RESP: begin
                    if (s_axi_bvalid && s_axi_bready)
                        wr_state <= WR_ACCEPT;
                end

                default: wr_state <= WR_ACCEPT;
            endcase

            case (rd_state)
                RD_ACCEPT: begin
                    if (s_axi_arvalid && s_axi_arready) begin
                        araddr_q <= s_axi_araddr[5:0];
                        rd_sel   <= s_axi_araddr[8];
                        rd_state <= RD_FWD;
                    end
                end

                RD_FWD: begin
                    if (rd_sel ? mat_arready : ext_arready)
                        rd_state <= RD_RESP;
                end

                RD_RESP: begin
                    if (s_axi_rvalid && s_axi_rready)
                        rd_state <= RD_ACCEPT;
                end

                default: rd_state <= RD_ACCEPT;
            endcase
        end
    end

    // ---- PL Accelerator Cores ----------------------------------------------
    orb_extractor_ip #(
        .S_DATA_W         (S_DATA_W),
        .FIFO_DEPTH       (FIFO_DEPTH),
        .IMG_W            (IMG_W),
        .IMG_H            (IMG_H),
        .ROUND            (ROUND),
        .ENABLE_EXTRACTOR (ENABLE_EXTRACTOR),
        .N_SECT           (N_SECT),
        .KP_FIFO_AW       (KP_FIFO_AW),
        .OUT_FIFO_AW      (OUT_FIFO_AW),
        .REC_AW           (REC_AW),
        .MAGIC_ORBK       (MAGIC_ORBK),
        .FMT_VER          (FMT_VER),
        .PATTERN_FILE     (PATTERN_FILE)
    ) u_extractor (
        .aclk          (aclk),
        .aresetn       (aresetn),
        .s_axi_awaddr  (awaddr_q),
        .s_axi_awvalid (ext_awvalid),
        .s_axi_awready (ext_awready),
        .s_axi_wdata   (wdata_q),
        .s_axi_wstrb   (wstrb_q),
        .s_axi_wvalid  (ext_wvalid),
        .s_axi_wready  (ext_wready),
        .s_axi_bresp   (ext_bresp),
        .s_axi_bvalid  (ext_bvalid),
        .s_axi_bready  (ext_bready),
        .s_axi_araddr  (araddr_q),
        .s_axi_arvalid (ext_arvalid),
        .s_axi_arready (ext_arready),
        .s_axi_rdata   (ext_rdata),
        .s_axi_rresp   (ext_rresp),
        .s_axi_rvalid  (ext_rvalid),
        .s_axi_rready  (ext_rready),
        .s_axis_tdata  (s_axis_pix_tdata),
        .s_axis_tvalid (s_axis_pix_tvalid),
        .s_axis_tready (s_axis_pix_tready),
        .s_axis_tlast  (s_axis_pix_tlast),
        .m_axis_tdata  (m_axis_rec_tdata),
        .m_axis_tvalid (m_axis_rec_tvalid),
        .m_axis_tready (m_axis_rec_tready),
        .m_axis_tlast  (m_axis_rec_tlast)
    );

    orb_match_top u_matcher (
        .aclk          (aclk),
        .aresetn       (aresetn),
        .s_axi_awaddr  (awaddr_q),
        .s_axi_awvalid (mat_awvalid),
        .s_axi_awready (mat_awready),
        .s_axi_wdata   (wdata_q),
        .s_axi_wstrb   (wstrb_q),
        .s_axi_wvalid  (mat_wvalid),
        .s_axi_wready  (mat_wready),
        .s_axi_bresp   (mat_bresp),
        .s_axi_bvalid  (mat_bvalid),
        .s_axi_bready  (mat_bready),
        .s_axi_araddr  (araddr_q),
        .s_axi_arvalid (mat_arvalid),
        .s_axi_arready (mat_arready),
        .s_axi_rdata   (mat_rdata),
        .s_axi_rresp   (mat_rresp),
        .s_axi_rvalid  (mat_rvalid),
        .s_axi_rready  (mat_rready),
        .s_axis_tdata  (s_axis_match_tdata),
        .s_axis_tvalid (s_axis_match_tvalid),
        .s_axis_tready (s_axis_match_tready),
        .m_axis_tdata  (m_axis_match_tdata),
        .m_axis_tvalid (m_axis_match_tvalid),
        .m_axis_tready (m_axis_match_tready),
        .m_axis_tlast  (m_axis_match_tlast)
    );

endmodule

`default_nettype wire
