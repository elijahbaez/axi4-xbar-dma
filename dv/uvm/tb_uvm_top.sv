//==============================================================================
// File: tb_uvm_top.sv
// Description: Top-level UVM 1.2 testbench connecting:
//              - axi4_lite_xbar_2x2 (DUT)
//              - async_axis_fifo    (DUT: 66.67 MHz -> 100.00 MHz CDC)
//              - bram_axi_slave     (DUT: 64 KB target at M0)
//              - axi_sg_dma         (DUT: SG DMA at M1/S1)
//              - SystemVerilog bind of axi4_lite_sva to ALL 4 crossbar ports,
//                plus async_fifo_sva and xbar_arbiter_sva.
//==============================================================================
`timescale 1ns/1ps

module tb_uvm_top;

    import uvm_pkg::*;
    import axi_pkg::*;
    `include "uvm_macros.svh"

    //--------------------------------------------------------------------------
    // Dual Asynchronous Clocks & Reset
    //   axi_aclk  : 100.00 MHz (10.0 ns period)
    //   axis_aclk :  66.67 MHz (15.0 ns period)
    //--------------------------------------------------------------------------
    logic axi_aclk  = 1'b0;
    logic axis_aclk = 1'b0;
    logic aresetn   = 1'b0;

    always #5.0 axi_aclk  = ~axi_aclk;
    always #7.5 axis_aclk = ~axis_aclk;

    initial begin
        aresetn = 1'b0;
        repeat (10) @(posedge axi_aclk);
        aresetn = 1'b1;
    end

    //--------------------------------------------------------------------------
    // Interfaces
    //--------------------------------------------------------------------------
    // Actual crossbar ports (observed by monitors & bound with axi4_lite_sva)
    axi4_lite_if #(32, 32) xbar_s0_if (axi_aclk, aresetn);
    axi4_lite_if #(32, 32) xbar_s1_if (axi_aclk, aresetn);
    axi4_lite_if #(32, 32) xbar_m0_if (axi_aclk, aresetn);
    axi4_lite_if #(32, 32) xbar_m1_if (axi_aclk, aresetn);

    // Dedicated driver/responder interfaces (prevent multi-driver conflicts in DMA mode)
    axi4_lite_if #(32, 32) m1_drv_if  (axi_aclk, aresetn);
    axi4_lite_if #(32, 32) s0_rsp_if  (axi_aclk, aresetn);
    axi4_lite_if #(32, 32) s1_rsp_if  (axi_aclk, aresetn);

    // AXI4-Stream interfaces (async domains)
    axi4_stream_if #(32) s_axis_if (axis_aclk, aresetn);
    axi4_stream_if #(32) m_axis_if (axi_aclk,  aresetn);

    // Telemetry wires
    logic [1:0]  wr_m0_grant, wr_m1_grant, rd_m0_grant, rd_m1_grant;
    logic        stat_s0_wr_done, stat_s1_wr_done, stat_s0_rd_done, stat_s1_rd_done;
    logic        stat_decerr_wr, stat_decerr_rd;
    logic        s_fifo_full, m_fifo_empty;
    logic        dma_irq, dma_busy, dma_err;
    logic [31:0] dma_words_written, dma_desc_done_cnt;

    // Sideband control interface
    tb_sideband_if sb_if (
        .aclk     (axi_aclk),
        .dma_irq  (dma_irq),
        .dma_busy (dma_busy),
        .dma_err  (dma_err)
    );

    initial begin
        sb_if.tb_mode_dma = 1'b0;
        sb_if.tb_use_bram = 1'b0;
        sb_if.arb_mode    = 1'b0;
        sb_if.aresetn_req = 1'b0;
    end

    //--------------------------------------------------------------------------
    // DMA & BRAM internal AXI4-Lite wires
    //--------------------------------------------------------------------------
    logic [31:0] dma_m_awaddr, dma_m_wdata, dma_m_araddr, dma_m_rdata;
    logic [2:0]  dma_m_awprot, dma_m_arprot;
    logic [3:0]  dma_m_wstrb;
    logic [1:0]  dma_m_bresp, dma_m_rresp;
    logic        dma_m_awvalid, dma_m_awready, dma_m_wvalid, dma_m_wready;
    logic        dma_m_bvalid, dma_m_bready, dma_m_arvalid, dma_m_arready;
    logic        dma_m_rvalid, dma_m_rready;

    logic [31:0] dma_s_awaddr, dma_s_wdata, dma_s_araddr, dma_s_rdata;
    logic [2:0]  dma_s_awprot, dma_s_arprot;
    logic [3:0]  dma_s_wstrb;
    logic [1:0]  dma_s_bresp, dma_s_rresp;
    logic        dma_s_awvalid, dma_s_awready, dma_s_wvalid, dma_s_wready;
    logic        dma_s_bvalid, dma_s_bready, dma_s_arvalid, dma_s_arready;
    logic        dma_s_rvalid, dma_s_rready;

    logic [31:0] bram_awaddr, bram_wdata, bram_araddr, bram_rdata;
    logic [2:0]  bram_awprot, bram_arprot;
    logic [3:0]  bram_wstrb;
    logic [1:0]  bram_bresp, bram_rresp;
    logic        bram_awvalid, bram_awready, bram_wvalid, bram_wready;
    logic        bram_bvalid, bram_bready, bram_arvalid, bram_arready;
    logic        bram_rvalid, bram_rready;

    //--------------------------------------------------------------------------
    // Mode Muxes
    //   tb_mode_dma = 0: m1_drv_if -> xbar_s1_if, xbar_m1_if -> s1_rsp_if
    //   tb_mode_dma = 1: dma_m_*   -> xbar_s1_if, xbar_m1_if -> dma_s_*
    //   tb_use_bram = 0: xbar_m0_if -> s0_rsp_if
    //   tb_use_bram = 1: xbar_m0_if -> bram_*
    //--------------------------------------------------------------------------
    // S1_AXI mux
    assign xbar_s1_if.awaddr  = sb_if.tb_mode_dma ? dma_m_awaddr  : m1_drv_if.awaddr;
    assign xbar_s1_if.awprot  = sb_if.tb_mode_dma ? dma_m_awprot  : m1_drv_if.awprot;
    assign xbar_s1_if.awvalid = sb_if.tb_mode_dma ? dma_m_awvalid : m1_drv_if.awvalid;
    assign xbar_s1_if.wdata   = sb_if.tb_mode_dma ? dma_m_wdata   : m1_drv_if.wdata;
    assign xbar_s1_if.wstrb   = sb_if.tb_mode_dma ? dma_m_wstrb   : m1_drv_if.wstrb;
    assign xbar_s1_if.wvalid  = sb_if.tb_mode_dma ? dma_m_wvalid  : m1_drv_if.wvalid;
    assign xbar_s1_if.bready  = sb_if.tb_mode_dma ? dma_m_bready  : m1_drv_if.bready;
    assign xbar_s1_if.araddr  = sb_if.tb_mode_dma ? dma_m_araddr  : m1_drv_if.araddr;
    assign xbar_s1_if.arprot  = sb_if.tb_mode_dma ? dma_m_arprot  : m1_drv_if.arprot;
    assign xbar_s1_if.arvalid = sb_if.tb_mode_dma ? dma_m_arvalid : m1_drv_if.arvalid;
    assign xbar_s1_if.rready  = sb_if.tb_mode_dma ? dma_m_rready  : m1_drv_if.rready;

    assign dma_m_awready   = sb_if.tb_mode_dma ? xbar_s1_if.awready : 1'b0;
    assign dma_m_wready    = sb_if.tb_mode_dma ? xbar_s1_if.wready  : 1'b0;
    assign dma_m_bresp     = xbar_s1_if.bresp;
    assign dma_m_bvalid    = sb_if.tb_mode_dma ? xbar_s1_if.bvalid  : 1'b0;
    assign dma_m_arready   = sb_if.tb_mode_dma ? xbar_s1_if.arready : 1'b0;
    assign dma_m_rdata     = xbar_s1_if.rdata;
    assign dma_m_rresp     = xbar_s1_if.rresp;
    assign dma_m_rvalid    = sb_if.tb_mode_dma ? xbar_s1_if.rvalid  : 1'b0;

    assign m1_drv_if.awready = sb_if.tb_mode_dma ? 1'b0 : xbar_s1_if.awready;
    assign m1_drv_if.wready  = sb_if.tb_mode_dma ? 1'b0 : xbar_s1_if.wready;
    assign m1_drv_if.bresp   = xbar_s1_if.bresp;
    assign m1_drv_if.bvalid  = sb_if.tb_mode_dma ? 1'b0 : xbar_s1_if.bvalid;
    assign m1_drv_if.arready = sb_if.tb_mode_dma ? 1'b0 : xbar_s1_if.arready;
    assign m1_drv_if.rdata   = xbar_s1_if.rdata;
    assign m1_drv_if.rresp   = xbar_s1_if.rresp;
    assign m1_drv_if.rvalid  = sb_if.tb_mode_dma ? 1'b0 : xbar_s1_if.rvalid;

    // M0_AXI mux
    assign bram_awaddr      = xbar_m0_if.awaddr;
    assign bram_awprot      = xbar_m0_if.awprot;
    assign bram_awvalid     = sb_if.tb_use_bram ? xbar_m0_if.awvalid : 1'b0;
    assign bram_wdata       = xbar_m0_if.wdata;
    assign bram_wstrb       = xbar_m0_if.wstrb;
    assign bram_wvalid      = sb_if.tb_use_bram ? xbar_m0_if.wvalid  : 1'b0;
    assign bram_bready      = sb_if.tb_use_bram ? xbar_m0_if.bready  : 1'b0;
    assign bram_araddr      = xbar_m0_if.araddr;
    assign bram_arprot      = xbar_m0_if.arprot;
    assign bram_arvalid     = sb_if.tb_use_bram ? xbar_m0_if.arvalid : 1'b0;
    assign bram_rready      = sb_if.tb_use_bram ? xbar_m0_if.rready  : 1'b0;

    assign s0_rsp_if.awaddr  = xbar_m0_if.awaddr;
    assign s0_rsp_if.awprot  = xbar_m0_if.awprot;
    assign s0_rsp_if.awvalid = sb_if.tb_use_bram ? 1'b0 : xbar_m0_if.awvalid;
    assign s0_rsp_if.wdata   = xbar_m0_if.wdata;
    assign s0_rsp_if.wstrb   = xbar_m0_if.wstrb;
    assign s0_rsp_if.wvalid  = sb_if.tb_use_bram ? 1'b0 : xbar_m0_if.wvalid;
    assign s0_rsp_if.bready  = sb_if.tb_use_bram ? 1'b0 : xbar_m0_if.bready;
    assign s0_rsp_if.araddr  = xbar_m0_if.araddr;
    assign s0_rsp_if.arprot  = xbar_m0_if.arprot;
    assign s0_rsp_if.arvalid = sb_if.tb_use_bram ? 1'b0 : xbar_m0_if.arvalid;
    assign s0_rsp_if.rready  = sb_if.tb_use_bram ? 1'b0 : xbar_m0_if.rready;

    assign xbar_m0_if.awready = sb_if.tb_use_bram ? bram_awready : s0_rsp_if.awready;
    assign xbar_m0_if.wready  = sb_if.tb_use_bram ? bram_wready  : s0_rsp_if.wready;
    assign xbar_m0_if.bresp   = sb_if.tb_use_bram ? bram_bresp   : s0_rsp_if.bresp;
    assign xbar_m0_if.bvalid  = sb_if.tb_use_bram ? bram_bvalid  : s0_rsp_if.bvalid;
    assign xbar_m0_if.arready = sb_if.tb_use_bram ? bram_arready : s0_rsp_if.arready;
    assign xbar_m0_if.rdata   = sb_if.tb_use_bram ? bram_rdata   : s0_rsp_if.rdata;
    assign xbar_m0_if.rresp   = sb_if.tb_use_bram ? bram_rresp   : s0_rsp_if.rresp;
    assign xbar_m0_if.rvalid  = sb_if.tb_use_bram ? bram_rvalid  : s0_rsp_if.rvalid;

    // M1_AXI mux
    assign dma_s_awaddr      = xbar_m1_if.awaddr;
    assign dma_s_awprot      = xbar_m1_if.awprot;
    assign dma_s_awvalid     = sb_if.tb_mode_dma ? xbar_m1_if.awvalid : 1'b0;
    assign dma_s_wdata       = xbar_m1_if.wdata;
    assign dma_s_wstrb       = xbar_m1_if.wstrb;
    assign dma_s_wvalid      = sb_if.tb_mode_dma ? xbar_m1_if.wvalid  : 1'b0;
    assign dma_s_bready      = sb_if.tb_mode_dma ? xbar_m1_if.bready  : 1'b0;
    assign dma_s_araddr      = xbar_m1_if.araddr;
    assign dma_s_arprot      = xbar_m1_if.arprot;
    assign dma_s_arvalid     = sb_if.tb_mode_dma ? xbar_m1_if.arvalid : 1'b0;
    assign dma_s_rready      = sb_if.tb_mode_dma ? xbar_m1_if.rready  : 1'b0;

    assign s1_rsp_if.awaddr  = xbar_m1_if.awaddr;
    assign s1_rsp_if.awprot  = xbar_m1_if.awprot;
    assign s1_rsp_if.awvalid = sb_if.tb_mode_dma ? 1'b0 : xbar_m1_if.awvalid;
    assign s1_rsp_if.wdata   = xbar_m1_if.wdata;
    assign s1_rsp_if.wstrb   = xbar_m1_if.wstrb;
    assign s1_rsp_if.wvalid  = sb_if.tb_mode_dma ? 1'b0 : xbar_m1_if.wvalid;
    assign s1_rsp_if.bready  = sb_if.tb_mode_dma ? 1'b0 : xbar_m1_if.bready;
    assign s1_rsp_if.araddr  = xbar_m1_if.araddr;
    assign s1_rsp_if.arprot  = xbar_m1_if.arprot;
    assign s1_rsp_if.arvalid = sb_if.tb_mode_dma ? 1'b0 : xbar_m1_if.arvalid;
    assign s1_rsp_if.rready  = sb_if.tb_mode_dma ? 1'b0 : xbar_m1_if.rready;

    assign xbar_m1_if.awready = sb_if.tb_mode_dma ? dma_s_awready : s1_rsp_if.awready;
    assign xbar_m1_if.wready  = sb_if.tb_mode_dma ? dma_s_wready  : s1_rsp_if.wready;
    assign xbar_m1_if.bresp   = sb_if.tb_mode_dma ? dma_s_bresp   : s1_rsp_if.bresp;
    assign xbar_m1_if.bvalid  = sb_if.tb_mode_dma ? dma_s_bvalid  : s1_rsp_if.bvalid;
    assign xbar_m1_if.arready = sb_if.tb_mode_dma ? dma_s_arready : s1_rsp_if.arready;
    assign xbar_m1_if.rdata   = sb_if.tb_mode_dma ? dma_s_rdata   : s1_rsp_if.rdata;
    assign xbar_m1_if.rresp   = sb_if.tb_mode_dma ? dma_s_rresp   : s1_rsp_if.rresp;
    assign xbar_m1_if.rvalid  = sb_if.tb_mode_dma ? dma_s_rvalid  : s1_rsp_if.rvalid;

    //--------------------------------------------------------------------------
    // DUT Instantiations
    //--------------------------------------------------------------------------
    axi4_lite_xbar_2x2 u_xbar (
        .aclk            (axi_aclk),
        .aresetn         (aresetn),
        .arb_mode        (sb_if.arb_mode),

        .s0_awaddr       (xbar_s0_if.awaddr),
        .s0_awprot       (xbar_s0_if.awprot),
        .s0_awvalid      (xbar_s0_if.awvalid),
        .s0_awready      (xbar_s0_if.awready),
        .s0_wdata        (xbar_s0_if.wdata),
        .s0_wstrb        (xbar_s0_if.wstrb),
        .s0_wvalid       (xbar_s0_if.wvalid),
        .s0_wready       (xbar_s0_if.wready),
        .s0_bresp        (xbar_s0_if.bresp),
        .s0_bvalid       (xbar_s0_if.bvalid),
        .s0_bready       (xbar_s0_if.bready),
        .s0_araddr       (xbar_s0_if.araddr),
        .s0_arprot       (xbar_s0_if.arprot),
        .s0_arvalid      (xbar_s0_if.arvalid),
        .s0_arready      (xbar_s0_if.arready),
        .s0_rdata        (xbar_s0_if.rdata),
        .s0_rresp        (xbar_s0_if.rresp),
        .s0_rvalid       (xbar_s0_if.rvalid),
        .s0_rready       (xbar_s0_if.rready),

        .s1_awaddr       (xbar_s1_if.awaddr),
        .s1_awprot       (xbar_s1_if.awprot),
        .s1_awvalid      (xbar_s1_if.awvalid),
        .s1_awready      (xbar_s1_if.awready),
        .s1_wdata        (xbar_s1_if.wdata),
        .s1_wstrb        (xbar_s1_if.wstrb),
        .s1_wvalid       (xbar_s1_if.wvalid),
        .s1_wready       (xbar_s1_if.wready),
        .s1_bresp        (xbar_s1_if.bresp),
        .s1_bvalid       (xbar_s1_if.bvalid),
        .s1_bready       (xbar_s1_if.bready),
        .s1_araddr       (xbar_s1_if.araddr),
        .s1_arprot       (xbar_s1_if.arprot),
        .s1_arvalid      (xbar_s1_if.arvalid),
        .s1_arready      (xbar_s1_if.arready),
        .s1_rdata        (xbar_s1_if.rdata),
        .s1_rresp        (xbar_s1_if.rresp),
        .s1_rvalid       (xbar_s1_if.rvalid),
        .s1_rready       (xbar_s1_if.rready),

        .m0_awaddr       (xbar_m0_if.awaddr),
        .m0_awprot       (xbar_m0_if.awprot),
        .m0_awvalid      (xbar_m0_if.awvalid),
        .m0_awready      (xbar_m0_if.awready),
        .m0_wdata        (xbar_m0_if.wdata),
        .m0_wstrb        (xbar_m0_if.wstrb),
        .m0_wvalid       (xbar_m0_if.wvalid),
        .m0_wready       (xbar_m0_if.wready),
        .m0_bresp        (xbar_m0_if.bresp),
        .m0_bvalid       (xbar_m0_if.bvalid),
        .m0_bready       (xbar_m0_if.bready),
        .m0_araddr       (xbar_m0_if.araddr),
        .m0_arprot       (xbar_m0_if.arprot),
        .m0_arvalid      (xbar_m0_if.arvalid),
        .m0_arready      (xbar_m0_if.arready),
        .m0_rdata        (xbar_m0_if.rdata),
        .m0_rresp        (xbar_m0_if.rresp),
        .m0_rvalid       (xbar_m0_if.rvalid),
        .m0_rready       (xbar_m0_if.rready),

        .m1_awaddr       (xbar_m1_if.awaddr),
        .m1_awprot       (xbar_m1_if.awprot),
        .m1_awvalid      (xbar_m1_if.awvalid),
        .m1_awready      (xbar_m1_if.awready),
        .m1_wdata        (xbar_m1_if.wdata),
        .m1_wstrb        (xbar_m1_if.wstrb),
        .m1_wvalid       (xbar_m1_if.wvalid),
        .m1_wready       (xbar_m1_if.wready),
        .m1_bresp        (xbar_m1_if.bresp),
        .m1_bvalid       (xbar_m1_if.bvalid),
        .m1_bready       (xbar_m1_if.bready),
        .m1_araddr       (xbar_m1_if.araddr),
        .m1_arprot       (xbar_m1_if.arprot),
        .m1_arvalid      (xbar_m1_if.arvalid),
        .m1_arready      (xbar_m1_if.arready),
        .m1_rdata        (xbar_m1_if.rdata),
        .m1_rresp        (xbar_m1_if.rresp),
        .m1_rvalid       (xbar_m1_if.rvalid),
        .m1_rready       (xbar_m1_if.rready),

        .wr_m0_grant     (wr_m0_grant),
        .wr_m1_grant     (wr_m1_grant),
        .rd_m0_grant     (rd_m0_grant),
        .rd_m1_grant     (rd_m1_grant),
        .stat_s0_wr_done (stat_s0_wr_done),
        .stat_s1_wr_done (stat_s1_wr_done),
        .stat_s0_rd_done (stat_s0_rd_done),
        .stat_s1_rd_done (stat_s1_rd_done),
        .stat_decerr_wr  (stat_decerr_wr),
        .stat_decerr_rd  (stat_decerr_rd)
    );

    async_axis_fifo u_async_fifo (
        .s_axis_aclk    (axis_aclk),
        .s_axis_aresetn (aresetn),
        .s_axis_tdata   (s_axis_if.tdata),
        .s_axis_tkeep   (s_axis_if.tkeep),
        .s_axis_tlast   (s_axis_if.tlast),
        .s_axis_tvalid  (s_axis_if.tvalid),
        .s_axis_tready  (s_axis_if.tready),

        .m_axis_aclk    (axi_aclk),
        .m_axis_aresetn (aresetn),
        .m_axis_tdata   (m_axis_if.tdata),
        .m_axis_tkeep   (m_axis_if.tkeep),
        .m_axis_tlast   (m_axis_if.tlast),
        .m_axis_tvalid  (m_axis_if.tvalid),
        .m_axis_tready  (m_axis_if.tready),

        .s_fifo_full    (s_fifo_full),
        .m_fifo_empty   (m_fifo_empty)
    );

    bram_axi_slave u_bram (
        .aclk           (axi_aclk),
        .aresetn        (aresetn),
        .wait_cycles    (4'd1),
        .s_axil_awaddr  (bram_awaddr),
        .s_axil_awprot  (bram_awprot),
        .s_axil_awvalid (bram_awvalid),
        .s_axil_awready (bram_awready),
        .s_axil_wdata   (bram_wdata),
        .s_axil_wstrb   (bram_wstrb),
        .s_axil_wvalid  (bram_wvalid),
        .s_axil_wready  (bram_wready),
        .s_axil_bresp   (bram_bresp),
        .s_axil_bvalid  (bram_bvalid),
        .s_axil_bready  (bram_bready),
        .s_axil_araddr  (bram_araddr),
        .s_axil_arprot  (bram_arprot),
        .s_axil_arvalid (bram_arvalid),
        .s_axil_arready (bram_arready),
        .s_axil_rdata   (bram_rdata),
        .s_axil_rresp   (bram_rresp),
        .s_axil_rvalid  (bram_rvalid),
        .s_axil_rready  (bram_rready)
    );

    axi_sg_dma u_dma (
        .aclk              (axi_aclk),
        .aresetn           (aresetn),

        .s_axil_awaddr     (dma_s_awaddr),
        .s_axil_awprot     (dma_s_awprot),
        .s_axil_awvalid    (dma_s_awvalid),
        .s_axil_awready    (dma_s_awready),
        .s_axil_wdata      (dma_s_wdata),
        .s_axil_wstrb      (dma_s_wstrb),
        .s_axil_wvalid     (dma_s_wvalid),
        .s_axil_wready     (dma_s_wready),
        .s_axil_bresp      (dma_s_bresp),
        .s_axil_bvalid     (dma_s_bvalid),
        .s_axil_bready     (dma_s_bready),
        .s_axil_araddr     (dma_s_araddr),
        .s_axil_arprot     (dma_s_arprot),
        .s_axil_arvalid    (dma_s_arvalid),
        .s_axil_arready    (dma_s_arready),
        .s_axil_rdata      (dma_s_rdata),
        .s_axil_rresp      (dma_s_rresp),
        .s_axil_rvalid     (dma_s_rvalid),
        .s_axil_rready     (dma_s_rready),

        .m_axil_awaddr     (dma_m_awaddr),
        .m_axil_awprot     (dma_m_awprot),
        .m_axil_awvalid    (dma_m_awvalid),
        .m_axil_awready    (dma_m_awready),
        .m_axil_wdata      (dma_m_wdata),
        .m_axil_wstrb      (dma_m_wstrb),
        .m_axil_wvalid     (dma_m_wvalid),
        .m_axil_wready     (dma_m_wready),
        .m_axil_bresp      (dma_m_bresp),
        .m_axil_bvalid     (dma_m_bvalid),
        .m_axil_bready     (dma_m_bready),
        .m_axil_araddr     (dma_m_araddr),
        .m_axil_arprot     (dma_m_arprot),
        .m_axil_arvalid    (dma_m_arvalid),
        .m_axil_arready    (dma_m_arready),
        .m_axil_rdata      (dma_m_rdata),
        .m_axil_rresp      (dma_m_rresp),
        .m_axil_rvalid     (dma_m_rvalid),
        .m_axil_rready     (dma_m_rready),

        .s_axis_tdata      (m_axis_if.tdata),
        .s_axis_tkeep      (m_axis_if.tkeep),
        .s_axis_tlast      (m_axis_if.tlast),
        .s_axis_tvalid     (m_axis_if.tvalid),
        .s_axis_tready     (m_axis_if.tready),

        .dma_irq           (dma_irq),
        .dma_busy          (dma_busy),
        .dma_err           (dma_err),
        .dma_words_written (dma_words_written),
        .dma_desc_done_cnt (dma_desc_done_cnt)
    );

    //--------------------------------------------------------------------------
    // Bind Reusable SVA Modules to ALL 4 Crossbar Ports + Arbiter + Async FIFO
    //--------------------------------------------------------------------------
    bind axi4_lite_xbar_2x2 axi4_lite_sva #(.PORT_NAME("S0")) u_sva_s0 (
        .aclk(aclk), .aresetn(aresetn),
        .awaddr(s0_awaddr), .awprot(s0_awprot), .awvalid(s0_awvalid), .awready(s0_awready),
        .wdata(s0_wdata), .wstrb(s0_wstrb), .wvalid(s0_wvalid), .wready(s0_wready),
        .bresp(s0_bresp), .bvalid(s0_bvalid), .bready(s0_bready),
        .araddr(s0_araddr), .arprot(s0_arprot), .arvalid(s0_arvalid), .arready(s0_arready),
        .rdata(s0_rdata), .rresp(s0_rresp), .rvalid(s0_rvalid), .rready(s0_rready)
    );

    bind axi4_lite_xbar_2x2 axi4_lite_sva #(.PORT_NAME("S1")) u_sva_s1 (
        .aclk(aclk), .aresetn(aresetn),
        .awaddr(s1_awaddr), .awprot(s1_awprot), .awvalid(s1_awvalid), .awready(s1_awready),
        .wdata(s1_wdata), .wstrb(s1_wstrb), .wvalid(s1_wvalid), .wready(s1_wready),
        .bresp(s1_bresp), .bvalid(s1_bvalid), .bready(s1_bready),
        .araddr(s1_araddr), .arprot(s1_arprot), .arvalid(s1_arvalid), .arready(s1_arready),
        .rdata(s1_rdata), .rresp(s1_rresp), .rvalid(s1_rvalid), .rready(s1_rready)
    );

    bind axi4_lite_xbar_2x2 axi4_lite_sva #(.PORT_NAME("M0")) u_sva_m0 (
        .aclk(aclk), .aresetn(aresetn),
        .awaddr(m0_awaddr), .awprot(m0_awprot), .awvalid(m0_awvalid), .awready(m0_awready),
        .wdata(m0_wdata), .wstrb(m0_wstrb), .wvalid(m0_wvalid), .wready(m0_wready),
        .bresp(m0_bresp), .bvalid(m0_bvalid), .bready(m0_bready),
        .araddr(m0_araddr), .arprot(m0_arprot), .arvalid(m0_arvalid), .arready(m0_arready),
        .rdata(m0_rdata), .rresp(m0_rresp), .rvalid(m0_rvalid), .rready(m0_rready)
    );

    bind axi4_lite_xbar_2x2 axi4_lite_sva #(.PORT_NAME("M1")) u_sva_m1 (
        .aclk(aclk), .aresetn(aresetn),
        .awaddr(m1_awaddr), .awprot(m1_awprot), .awvalid(m1_awvalid), .awready(m1_awready),
        .wdata(m1_wdata), .wstrb(m1_wstrb), .wvalid(m1_wvalid), .wready(m1_wready),
        .bresp(m1_bresp), .bvalid(m1_bvalid), .bready(m1_bready),
        .araddr(m1_araddr), .arprot(m1_arprot), .arvalid(m1_arvalid), .arready(m1_arready),
        .rdata(m1_rdata), .rresp(m1_rresp), .rvalid(m1_rvalid), .rready(m1_rready)
    );

    bind axi4_lite_xbar_2x2 xbar_arbiter_sva u_sva_arb (
        .aclk(aclk), .aresetn(aresetn), .arb_mode(arb_mode),
        .wr_m0_grant(wr_m0_grant), .wr_m1_grant(wr_m1_grant),
        .rd_m0_grant(rd_m0_grant), .rd_m1_grant(rd_m1_grant),
        .m0_awvalid(m0_awvalid), .m0_awaddr(m0_awaddr),
        .m0_arvalid(m0_arvalid), .m0_araddr(m0_araddr),
        .m1_awvalid(m1_awvalid), .m1_awaddr(m1_awaddr),
        .m1_arvalid(m1_arvalid), .m1_araddr(m1_araddr),
        .s0_bvalid(s0_bvalid), .s0_bready(s0_bready), .s0_bresp(s0_bresp),
        .s1_bvalid(s1_bvalid), .s1_bready(s1_bready), .s1_bresp(s1_bresp),
        .s0_rvalid(s0_rvalid), .s0_rready(s0_rready), .s0_rresp(s0_rresp),
        .s1_rvalid(s1_rvalid), .s1_rready(s1_rready), .s1_rresp(s1_rresp),
        .stat_s0_wr_done(stat_s0_wr_done), .stat_s1_wr_done(stat_s1_wr_done),
        .stat_s0_rd_done(stat_s0_rd_done), .stat_s1_rd_done(stat_s1_rd_done),
        .stat_decerr_wr(stat_decerr_wr), .stat_decerr_rd(stat_decerr_rd)
    );

    bind async_axis_fifo async_fifo_sva u_sva_fifo (
        .s_axis_aclk(s_axis_aclk), .s_axis_aresetn(s_axis_aresetn),
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tready(s_axis_tready),
        .s_fifo_full(s_fifo_full),
        .wr_ptr_bin_q(wr_ptr_bin_q), .wr_ptr_gray_q(wr_ptr_gray_q),
        .m_axis_aclk(m_axis_aclk), .m_axis_aresetn(m_axis_aresetn),
        .m_axis_tdata(m_axis_tdata), .m_axis_tkeep(m_axis_tkeep),
        .m_axis_tlast(m_axis_tlast), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_fifo_empty(m_fifo_empty),
        .rd_ptr_bin_q(rd_ptr_bin_q), .rd_ptr_gray_q(rd_ptr_gray_q)
    );

    //--------------------------------------------------------------------------
    // UVM Configuration & Test Launch
    //--------------------------------------------------------------------------
    initial begin
        // Drivers/responders bind to dedicated muxed interfaces
        uvm_config_db #(virtual axi4_lite_if)::set(null, "uvm_test_top.env.m0_agent.drv", "vif", xbar_s0_if);
        uvm_config_db #(virtual axi4_lite_if)::set(null, "uvm_test_top.env.m1_agent.drv", "vif", m1_drv_if);
        uvm_config_db #(virtual axi4_lite_if)::set(null, "uvm_test_top.env.s0_agent.rsp", "vif", s0_rsp_if);
        uvm_config_db #(virtual axi4_lite_if)::set(null, "uvm_test_top.env.s1_agent.rsp", "vif", s1_rsp_if);

        // Monitors observe ACTUAL crossbar ports regardless of mode mux
        uvm_config_db #(virtual axi4_lite_if)::set(null, "uvm_test_top.env.m0_agent.mon", "vif", xbar_s0_if);
        uvm_config_db #(virtual axi4_lite_if)::set(null, "uvm_test_top.env.m1_agent.mon", "vif", xbar_s1_if);
        uvm_config_db #(virtual axi4_lite_if)::set(null, "uvm_test_top.env.s0_agent.mon", "vif", xbar_m0_if);
        uvm_config_db #(virtual axi4_lite_if)::set(null, "uvm_test_top.env.s1_agent.mon", "vif", xbar_m1_if);

        // AXI4-Stream source agent (66.67 MHz domain)
        uvm_config_db #(virtual axi4_stream_if)::set(null, "uvm_test_top.env.axis_agent.*", "vif", s_axis_if);

        // Sideband control interface
        uvm_config_db #(virtual tb_sideband_if)::set(null, "uvm_test_top.env", "sb_vif", sb_if);

        run_test();
    end

endmodule : tb_uvm_top
