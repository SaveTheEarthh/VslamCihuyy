-- Copyright 1986-2022 Xilinx, Inc. All Rights Reserved.
-- Copyright 2022-2026 Advanced Micro Devices, Inc. All Rights Reserved.
-- --------------------------------------------------------------------------------
-- Tool Version: Vivado v.2026.1 (win64) Build 6511674 Tue Jun 16 11:02:23 MDT 2026
-- Date        : Mon Dec  7 22:11:51 2026
-- Host        : DESKTOP-7KGFJVU running 64-bit major release  (build 9200)
-- Command     : write_vhdl -force -mode synth_stub {d:/ACADS/Semester5/FPGA Drone
--               VSLAM/VslamCihuyy/impl/VSLAM/VSLAM.gen/sources_1/bd/vslam_bd/ip/vslam_bd_vslam_pl_top_bd_0_0/vslam_bd_vslam_pl_top_bd_0_0_stub.vhdl}
-- Design      : vslam_bd_vslam_pl_top_bd_0_0
-- Purpose     : Stub declaration of top-level module interface
-- Device      : xck26-sfvc784-2LV-c
-- --------------------------------------------------------------------------------
library IEEE;
use IEEE.STD_LOGIC_1164.ALL;

entity vslam_bd_vslam_pl_top_bd_0_0 is
  Port ( 
    aclk : in STD_LOGIC;
    aresetn : in STD_LOGIC;
    s_axi_awaddr : in STD_LOGIC_VECTOR ( 11 downto 0 );
    s_axi_awvalid : in STD_LOGIC;
    s_axi_awready : out STD_LOGIC;
    s_axi_wdata : in STD_LOGIC_VECTOR ( 31 downto 0 );
    s_axi_wstrb : in STD_LOGIC_VECTOR ( 3 downto 0 );
    s_axi_wvalid : in STD_LOGIC;
    s_axi_wready : out STD_LOGIC;
    s_axi_bresp : out STD_LOGIC_VECTOR ( 1 downto 0 );
    s_axi_bvalid : out STD_LOGIC;
    s_axi_bready : in STD_LOGIC;
    s_axi_araddr : in STD_LOGIC_VECTOR ( 11 downto 0 );
    s_axi_arvalid : in STD_LOGIC;
    s_axi_arready : out STD_LOGIC;
    s_axi_rdata : out STD_LOGIC_VECTOR ( 31 downto 0 );
    s_axi_rresp : out STD_LOGIC_VECTOR ( 1 downto 0 );
    s_axi_rvalid : out STD_LOGIC;
    s_axi_rready : in STD_LOGIC;
    s_axis_pix_tdata : in STD_LOGIC_VECTOR ( 31 downto 0 );
    s_axis_pix_tvalid : in STD_LOGIC;
    s_axis_pix_tready : out STD_LOGIC;
    s_axis_pix_tlast : in STD_LOGIC;
    m_axis_rec_tdata : out STD_LOGIC_VECTOR ( 63 downto 0 );
    m_axis_rec_tkeep : out STD_LOGIC_VECTOR ( 7 downto 0 );
    m_axis_rec_tvalid : out STD_LOGIC;
    m_axis_rec_tready : in STD_LOGIC;
    m_axis_rec_tlast : out STD_LOGIC;
    s_axis_match_tdata : in STD_LOGIC_VECTOR ( 63 downto 0 );
    s_axis_match_tvalid : in STD_LOGIC;
    s_axis_match_tready : out STD_LOGIC;
    m_axis_match_tdata : out STD_LOGIC_VECTOR ( 31 downto 0 );
    m_axis_match_tkeep : out STD_LOGIC_VECTOR ( 3 downto 0 );
    m_axis_match_tvalid : out STD_LOGIC;
    m_axis_match_tready : in STD_LOGIC;
    m_axis_match_tlast : out STD_LOGIC
  );

  attribute CHECK_LICENSE_TYPE : string;
  attribute CHECK_LICENSE_TYPE of vslam_bd_vslam_pl_top_bd_0_0 : entity is "vslam_bd_vslam_pl_top_bd_0_0,vslam_pl_top_bd,{}";
  attribute CORE_GENERATION_INFO : string;
  attribute CORE_GENERATION_INFO of vslam_bd_vslam_pl_top_bd_0_0 : entity is "vslam_bd_vslam_pl_top_bd_0_0,vslam_pl_top_bd,{x_ipProduct=Vivado 2026.1,x_ipVendor=xilinx.com,x_ipLibrary=module_ref,x_ipName=vslam_pl_top_bd,x_ipVersion=1.0,x_ipCoreRevision=1,x_ipLanguage=VERILOG,x_ipSimLanguage=MIXED,S_DATA_W=32}";
  attribute DowngradeIPIdentifiedWarnings : string;
  attribute DowngradeIPIdentifiedWarnings of vslam_bd_vslam_pl_top_bd_0_0 : entity is "yes";
  attribute IP_DEFINITION_SOURCE : string;
  attribute IP_DEFINITION_SOURCE of vslam_bd_vslam_pl_top_bd_0_0 : entity is "module_ref";
end vslam_bd_vslam_pl_top_bd_0_0;

architecture stub of vslam_bd_vslam_pl_top_bd_0_0 is
  attribute syn_black_box : boolean;
  attribute black_box_pad_pin : string;
  attribute syn_black_box of stub : architecture is true;
  attribute black_box_pad_pin of stub : architecture is "aclk,aresetn,s_axi_awaddr[11:0],s_axi_awvalid,s_axi_awready,s_axi_wdata[31:0],s_axi_wstrb[3:0],s_axi_wvalid,s_axi_wready,s_axi_bresp[1:0],s_axi_bvalid,s_axi_bready,s_axi_araddr[11:0],s_axi_arvalid,s_axi_arready,s_axi_rdata[31:0],s_axi_rresp[1:0],s_axi_rvalid,s_axi_rready,s_axis_pix_tdata[31:0],s_axis_pix_tvalid,s_axis_pix_tready,s_axis_pix_tlast,m_axis_rec_tdata[63:0],m_axis_rec_tkeep[7:0],m_axis_rec_tvalid,m_axis_rec_tready,m_axis_rec_tlast,s_axis_match_tdata[63:0],s_axis_match_tvalid,s_axis_match_tready,m_axis_match_tdata[31:0],m_axis_match_tkeep[3:0],m_axis_match_tvalid,m_axis_match_tready,m_axis_match_tlast";
  attribute X_INTERFACE_INFO : string;
  attribute X_INTERFACE_INFO of aclk : signal is "xilinx.com:signal:clock:1.0 aclk CLK";
  attribute X_INTERFACE_MODE : string;
  attribute X_INTERFACE_MODE of aclk : signal is "slave";
  attribute X_INTERFACE_PARAMETER : string;
  attribute X_INTERFACE_PARAMETER of aclk : signal is "XIL_INTERFACENAME aclk, ASSOCIATED_BUSIF s_axi:s_axis_pix:m_axis_rec:s_axis_match:m_axis_match, ASSOCIATED_RESET aresetn, FREQ_HZ 199998001, FREQ_TOLERANCE_HZ 0, PHASE 0.0, CLK_DOMAIN vslam_bd_zynq_ultra_ps_e_0_0_pl_clk0, INSERT_VIP 0";
  attribute X_INTERFACE_INFO of aresetn : signal is "xilinx.com:signal:reset:1.0 aresetn RST";
  attribute X_INTERFACE_MODE of aresetn : signal is "slave";
  attribute X_INTERFACE_PARAMETER of aresetn : signal is "XIL_INTERFACENAME aresetn, POLARITY ACTIVE_LOW, INSERT_VIP 0";
  attribute X_INTERFACE_INFO of s_axi_awaddr : signal is "xilinx.com:interface:aximm:1.0 s_axi AWADDR";
  attribute X_INTERFACE_MODE of s_axi_awaddr : signal is "slave";
  attribute X_INTERFACE_PARAMETER of s_axi_awaddr : signal is "XIL_INTERFACENAME s_axi, PROTOCOL AXI4LITE, DATA_WIDTH 32, ADDR_WIDTH 12, FREQ_HZ 199998001, ID_WIDTH 0, AWUSER_WIDTH 0, ARUSER_WIDTH 0, WUSER_WIDTH 0, RUSER_WIDTH 0, BUSER_WIDTH 0, READ_WRITE_MODE READ_WRITE, HAS_BURST 0, HAS_LOCK 0, HAS_PROT 0, HAS_CACHE 0, HAS_QOS 0, HAS_REGION 0, HAS_WSTRB 1, HAS_BRESP 1, HAS_RRESP 1, SUPPORTS_NARROW_BURST 0, NUM_READ_OUTSTANDING 1, NUM_WRITE_OUTSTANDING 1, MAX_BURST_LENGTH 1, PHASE 0.0, CLK_DOMAIN vslam_bd_zynq_ultra_ps_e_0_0_pl_clk0, NUM_READ_THREADS 1, NUM_WRITE_THREADS 1, RUSER_BITS_PER_BYTE 0, WUSER_BITS_PER_BYTE 0, INSERT_VIP 0";
  attribute X_INTERFACE_INFO of s_axi_awvalid : signal is "xilinx.com:interface:aximm:1.0 s_axi AWVALID";
  attribute X_INTERFACE_INFO of s_axi_awready : signal is "xilinx.com:interface:aximm:1.0 s_axi AWREADY";
  attribute X_INTERFACE_INFO of s_axi_wdata : signal is "xilinx.com:interface:aximm:1.0 s_axi WDATA";
  attribute X_INTERFACE_INFO of s_axi_wstrb : signal is "xilinx.com:interface:aximm:1.0 s_axi WSTRB";
  attribute X_INTERFACE_INFO of s_axi_wvalid : signal is "xilinx.com:interface:aximm:1.0 s_axi WVALID";
  attribute X_INTERFACE_INFO of s_axi_wready : signal is "xilinx.com:interface:aximm:1.0 s_axi WREADY";
  attribute X_INTERFACE_INFO of s_axi_bresp : signal is "xilinx.com:interface:aximm:1.0 s_axi BRESP";
  attribute X_INTERFACE_INFO of s_axi_bvalid : signal is "xilinx.com:interface:aximm:1.0 s_axi BVALID";
  attribute X_INTERFACE_INFO of s_axi_bready : signal is "xilinx.com:interface:aximm:1.0 s_axi BREADY";
  attribute X_INTERFACE_INFO of s_axi_araddr : signal is "xilinx.com:interface:aximm:1.0 s_axi ARADDR";
  attribute X_INTERFACE_INFO of s_axi_arvalid : signal is "xilinx.com:interface:aximm:1.0 s_axi ARVALID";
  attribute X_INTERFACE_INFO of s_axi_arready : signal is "xilinx.com:interface:aximm:1.0 s_axi ARREADY";
  attribute X_INTERFACE_INFO of s_axi_rdata : signal is "xilinx.com:interface:aximm:1.0 s_axi RDATA";
  attribute X_INTERFACE_INFO of s_axi_rresp : signal is "xilinx.com:interface:aximm:1.0 s_axi RRESP";
  attribute X_INTERFACE_INFO of s_axi_rvalid : signal is "xilinx.com:interface:aximm:1.0 s_axi RVALID";
  attribute X_INTERFACE_INFO of s_axi_rready : signal is "xilinx.com:interface:aximm:1.0 s_axi RREADY";
  attribute X_INTERFACE_INFO of s_axis_pix_tdata : signal is "xilinx.com:interface:axis:1.0 s_axis_pix TDATA";
  attribute X_INTERFACE_MODE of s_axis_pix_tdata : signal is "slave";
  attribute X_INTERFACE_PARAMETER of s_axis_pix_tdata : signal is "XIL_INTERFACENAME s_axis_pix, TDATA_NUM_BYTES 4, TDEST_WIDTH 0, TID_WIDTH 0, TUSER_WIDTH 0, HAS_TREADY 1, HAS_TSTRB 0, HAS_TKEEP 0, HAS_TLAST 1, FREQ_HZ 199998001, PHASE 0.0, CLK_DOMAIN vslam_bd_zynq_ultra_ps_e_0_0_pl_clk0, LAYERED_METADATA undef, INSERT_VIP 0";
  attribute X_INTERFACE_INFO of s_axis_pix_tvalid : signal is "xilinx.com:interface:axis:1.0 s_axis_pix TVALID";
  attribute X_INTERFACE_INFO of s_axis_pix_tready : signal is "xilinx.com:interface:axis:1.0 s_axis_pix TREADY";
  attribute X_INTERFACE_INFO of s_axis_pix_tlast : signal is "xilinx.com:interface:axis:1.0 s_axis_pix TLAST";
  attribute X_INTERFACE_INFO of m_axis_rec_tdata : signal is "xilinx.com:interface:axis:1.0 m_axis_rec TDATA";
  attribute X_INTERFACE_MODE of m_axis_rec_tdata : signal is "master";
  attribute X_INTERFACE_PARAMETER of m_axis_rec_tdata : signal is "XIL_INTERFACENAME m_axis_rec, TDATA_NUM_BYTES 8, TDEST_WIDTH 0, TID_WIDTH 0, TUSER_WIDTH 0, HAS_TREADY 1, HAS_TSTRB 0, HAS_TKEEP 1, HAS_TLAST 1, FREQ_HZ 199998001, PHASE 0.0, CLK_DOMAIN vslam_bd_zynq_ultra_ps_e_0_0_pl_clk0, LAYERED_METADATA undef, INSERT_VIP 0";
  attribute X_INTERFACE_INFO of m_axis_rec_tkeep : signal is "xilinx.com:interface:axis:1.0 m_axis_rec TKEEP";
  attribute X_INTERFACE_INFO of m_axis_rec_tvalid : signal is "xilinx.com:interface:axis:1.0 m_axis_rec TVALID";
  attribute X_INTERFACE_INFO of m_axis_rec_tready : signal is "xilinx.com:interface:axis:1.0 m_axis_rec TREADY";
  attribute X_INTERFACE_INFO of m_axis_rec_tlast : signal is "xilinx.com:interface:axis:1.0 m_axis_rec TLAST";
  attribute X_INTERFACE_INFO of s_axis_match_tdata : signal is "xilinx.com:interface:axis:1.0 s_axis_match TDATA";
  attribute X_INTERFACE_MODE of s_axis_match_tdata : signal is "slave";
  attribute X_INTERFACE_PARAMETER of s_axis_match_tdata : signal is "XIL_INTERFACENAME s_axis_match, TDATA_NUM_BYTES 8, TDEST_WIDTH 0, TID_WIDTH 0, TUSER_WIDTH 0, HAS_TREADY 1, HAS_TSTRB 0, HAS_TKEEP 0, HAS_TLAST 0, FREQ_HZ 199998001, PHASE 0.0, CLK_DOMAIN vslam_bd_zynq_ultra_ps_e_0_0_pl_clk0, LAYERED_METADATA undef, INSERT_VIP 0";
  attribute X_INTERFACE_INFO of s_axis_match_tvalid : signal is "xilinx.com:interface:axis:1.0 s_axis_match TVALID";
  attribute X_INTERFACE_INFO of s_axis_match_tready : signal is "xilinx.com:interface:axis:1.0 s_axis_match TREADY";
  attribute X_INTERFACE_INFO of m_axis_match_tdata : signal is "xilinx.com:interface:axis:1.0 m_axis_match TDATA";
  attribute X_INTERFACE_MODE of m_axis_match_tdata : signal is "master";
  attribute X_INTERFACE_PARAMETER of m_axis_match_tdata : signal is "XIL_INTERFACENAME m_axis_match, TDATA_NUM_BYTES 4, TDEST_WIDTH 0, TID_WIDTH 0, TUSER_WIDTH 0, HAS_TREADY 1, HAS_TSTRB 0, HAS_TKEEP 1, HAS_TLAST 1, FREQ_HZ 199998001, PHASE 0.0, CLK_DOMAIN vslam_bd_zynq_ultra_ps_e_0_0_pl_clk0, LAYERED_METADATA undef, INSERT_VIP 0";
  attribute X_INTERFACE_INFO of m_axis_match_tkeep : signal is "xilinx.com:interface:axis:1.0 m_axis_match TKEEP";
  attribute X_INTERFACE_INFO of m_axis_match_tvalid : signal is "xilinx.com:interface:axis:1.0 m_axis_match TVALID";
  attribute X_INTERFACE_INFO of m_axis_match_tready : signal is "xilinx.com:interface:axis:1.0 m_axis_match TREADY";
  attribute X_INTERFACE_INFO of m_axis_match_tlast : signal is "xilinx.com:interface:axis:1.0 m_axis_match TLAST";
  attribute X_CORE_INFO : string;
  attribute X_CORE_INFO of stub : architecture is "vslam_pl_top_bd,Vivado 2026.1";
begin
end;
