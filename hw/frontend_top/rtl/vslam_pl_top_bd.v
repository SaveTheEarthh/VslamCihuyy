// ============================================================================
// vslam_pl_top_bd.v
// Plain Verilog-2001 wrapper around vslam_pl_top.sv for Vivado IP Integrator
// Block Design ("Add Module..."). Exposes clean AXI4-Lite + 4x AXI4-Stream
// bus interfaces with explicit X_INTERFACE attributes.
// ============================================================================
`timescale 1ns/1ps
`default_nettype none

module vslam_pl_top_bd #(
    parameter integer S_DATA_W = 32
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axi:s_axis_pix:m_axis_rec:s_axis_match:m_axis_match, ASSOCIATED_RESET aresetn" *)
    input  wire                  aclk,

    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire                  aresetn,

    // ---- Unified AXI4-Lite Slave (0x000 = Extractor, 0x100 = Matcher) ------
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi AWADDR" *)
    (* X_INTERFACE_PARAMETER = "PROTOCOL AXI4LITE, DATA_WIDTH 32, ADDR_WIDTH 12" *)
    input  wire [11:0]           s_axi_awaddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi AWVALID" *)
    input  wire                  s_axi_awvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi AWREADY" *)
    output wire                  s_axi_awready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi WDATA" *)
    input  wire [31:0]           s_axi_wdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi WSTRB" *)
    input  wire [3:0]            s_axi_wstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi WVALID" *)
    input  wire                  s_axi_wvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi WREADY" *)
    output wire                  s_axi_wready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi BRESP" *)
    output wire [1:0]            s_axi_bresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi BVALID" *)
    output wire                  s_axi_bvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi BREADY" *)
    input  wire                  s_axi_bready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi ARADDR" *)
    input  wire [11:0]           s_axi_araddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi ARVALID" *)
    input  wire                  s_axi_arvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi ARREADY" *)
    output wire                  s_axi_arready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi RDATA" *)
    output wire [31:0]           s_axi_rdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi RRESP" *)
    output wire [1:0]            s_axi_rresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi RVALID" *)
    output wire                  s_axi_rvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi RREADY" *)
    input  wire                  s_axi_rready,

    // ---- DMA0: Extractor Pixel Input (32-bit) & Record Output (64-bit) -----
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axis_pix TDATA" *)
    input  wire [S_DATA_W-1:0]   s_axis_pix_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axis_pix TVALID" *)
    input  wire                  s_axis_pix_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axis_pix TREADY" *)
    output wire                  s_axis_pix_tready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axis_pix TLAST" *)
    input  wire                  s_axis_pix_tlast,

    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axis_rec TDATA" *)
    output wire [63:0]           m_axis_rec_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axis_rec TKEEP" *)
    output wire [7:0]            m_axis_rec_tkeep,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axis_rec TVALID" *)
    output wire                  m_axis_rec_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axis_rec TREADY" *)
    input  wire                  m_axis_rec_tready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axis_rec TLAST" *)
    output wire                  m_axis_rec_tlast,

    // ---- DMA1: Matcher Input (64-bit) & Match Output (32-bit) --------------
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axis_match TDATA" *)
    input  wire [63:0]           s_axis_match_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axis_match TVALID" *)
    input  wire                  s_axis_match_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axis_match TREADY" *)
    output wire                  s_axis_match_tready,

    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axis_match TDATA" *)
    output wire [31:0]           m_axis_match_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axis_match TKEEP" *)
    output wire [3:0]            m_axis_match_tkeep,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axis_match TVALID" *)
    output wire                  m_axis_match_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axis_match TREADY" *)
    input  wire                  m_axis_match_tready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axis_match TLAST" *)
    output wire                  m_axis_match_tlast
);

    assign m_axis_rec_tkeep   = 8'hFF;
    assign m_axis_match_tkeep = 4'hF;

    vslam_pl_top #(
        .S_DATA_W (S_DATA_W)
    ) u_vslam_pl_top (
        .aclk                (aclk),
        .aresetn             (aresetn),
        .s_axi_awaddr        (s_axi_awaddr),
        .s_axi_awvalid       (s_axi_awvalid),
        .s_axi_awready       (s_axi_awready),
        .s_axi_wdata         (s_axi_wdata),
        .s_axi_wstrb         (s_axi_wstrb),
        .s_axi_wvalid        (s_axi_wvalid),
        .s_axi_wready        (s_axi_wready),
        .s_axi_bresp         (s_axi_bresp),
        .s_axi_bvalid        (s_axi_bvalid),
        .s_axi_bready        (s_axi_bready),
        .s_axi_araddr        (s_axi_araddr),
        .s_axi_arvalid       (s_axi_arvalid),
        .s_axi_arready       (s_axi_arready),
        .s_axi_rdata         (s_axi_rdata),
        .s_axi_rresp         (s_axi_rresp),
        .s_axi_rvalid        (s_axi_rvalid),
        .s_axi_rready        (s_axi_rready),
        .s_axis_pix_tdata    (s_axis_pix_tdata),
        .s_axis_pix_tvalid   (s_axis_pix_tvalid),
        .s_axis_pix_tready   (s_axis_pix_tready),
        .s_axis_pix_tlast    (s_axis_pix_tlast),
        .m_axis_rec_tdata    (m_axis_rec_tdata),
        .m_axis_rec_tvalid   (m_axis_rec_tvalid),
        .m_axis_rec_tready   (m_axis_rec_tready),
        .m_axis_rec_tlast    (m_axis_rec_tlast),
        .s_axis_match_tdata  (s_axis_match_tdata),
        .s_axis_match_tvalid (s_axis_match_tvalid),
        .s_axis_match_tready (s_axis_match_tready),
        .m_axis_match_tdata  (m_axis_match_tdata),
        .m_axis_match_tvalid (m_axis_match_tvalid),
        .m_axis_match_tready (m_axis_match_tready),
        .m_axis_match_tlast  (m_axis_match_tlast)
    );

endmodule

`default_nettype wire
