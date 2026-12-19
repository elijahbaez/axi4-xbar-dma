//==============================================================================
// File: basys3_hil_top.sv
// Description: Digilent Basys 3 (xc7a35tcpg236-1) Hardware-in-the-Loop (HIL)
//              top-level wrapper.
//              - Dual-clock MMCME2_BASE:
//                  clk_axi  = 100.00 MHz (Crossbar, BRAM, SG DMA, Host FSM)
//                  clk_axis =  66.67 MHz (Stream producer, Async FIFO wr side)
//              - Self-driving Host FSM + Stream Producer executing continuous
//                2-descriptor SG DMA chains with live contention & DECERR tests
//              - Synthesizable sticky AXI4-Lite protocol monitors on all 4
//                crossbar ports (S0, S1, M0, M1)
//              - Live 4-digit 7-segment stats display & status LEDs
//==============================================================================
`timescale 1ns/1ps

//------------------------------------------------------------------------------
// Synthesizable Hardware AXI4-Lite Protocol Monitor (sticky violation flag)
//------------------------------------------------------------------------------
module axi4_lite_hw_mon #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32
) (
    input  logic                    aclk,
    input  logic                    aresetn,
    input  logic [ADDR_WIDTH-1:0]   awaddr,
    input  logic [2:0]              awprot,
    input  logic                    awvalid,
    input  logic                    awready,
    input  logic [DATA_WIDTH-1:0]   wdata,
    input  logic [DATA_WIDTH/8-1:0] wstrb,
    input  logic                    wvalid,
    input  logic                    wready,
    input  logic [1:0]              bresp,
    input  logic                    bvalid,
    input  logic                    bready,
    input  logic [ADDR_WIDTH-1:0]   araddr,
    input  logic [2:0]              arprot,
    input  logic                    arvalid,
    input  logic                    arready,
    input  logic [DATA_WIDTH-1:0]   rdata,
    input  logic [1:0]              rresp,
    input  logic                    rvalid,
    input  logic                    rready,
    output logic                    violation_sticky
);
    logic                    aw_hold_q, w_hold_q, b_hold_q, ar_hold_q, r_hold_q;
    logic [ADDR_WIDTH-1:0]   awaddr_q, araddr_q;
    logic [2:0]              awprot_q, arprot_q;
    logic [DATA_WIDTH-1:0]   wdata_q, rdata_q;
    logic [DATA_WIDTH/8-1:0] wstrb_q;
    logic [1:0]              bresp_q, rresp_q;

    always_ff @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin
            aw_hold_q        <= 1'b0;
            w_hold_q         <= 1'b0;
            b_hold_q         <= 1'b0;
            ar_hold_q        <= 1'b0;
            r_hold_q         <= 1'b0;
            awaddr_q         <= '0;
            awprot_q         <= '0;
            wdata_q          <= '0;
            wstrb_q          <= '0;
            bresp_q          <= '0;
            araddr_q         <= '0;
            arprot_q         <= '0;
            rdata_q          <= '0;
            rresp_q          <= '0;
            violation_sticky <= 1'b0;
        end else begin
            // Check stability whenever previous cycle had VALID && !READY
            if (aw_hold_q && (!awvalid || (awaddr != awaddr_q) || (awprot != awprot_q)))
                violation_sticky <= 1'b1;
            if (w_hold_q  && (!wvalid  || (wdata  != wdata_q)  || (wstrb  != wstrb_q)))
                violation_sticky <= 1'b1;
            if (b_hold_q  && (!bvalid  || (bresp  != bresp_q)))
                violation_sticky <= 1'b1;
            if (ar_hold_q && (!arvalid || (araddr != araddr_q) || (arprot != arprot_q)))
                violation_sticky <= 1'b1;
            if (r_hold_q  && (!rvalid  || (rdata  != rdata_q)  || (rresp  != rresp_q)))
                violation_sticky <= 1'b1;

            // Capture hold flags & payload
            aw_hold_q <= awvalid && !awready;
            awaddr_q  <= awaddr;
            awprot_q  <= awprot;

            w_hold_q  <= wvalid && !wready;
            wdata_q   <= wdata;
            wstrb_q   <= wstrb;

            b_hold_q  <= bvalid && !bready;
            bresp_q   <= bresp;

            ar_hold_q <= arvalid && !arready;
            araddr_q  <= araddr;
            arprot_q  <= arprot;

            r_hold_q  <= rvalid && !rready;
            rdata_q   <= rdata;
            rresp_q   <= rresp;
        end
    end
endmodule : axi4_lite_hw_mon

//------------------------------------------------------------------------------
// Basys 3 HIL Top-Level Module
//------------------------------------------------------------------------------
module basys3_hil_top (
    input  logic        clk_100mhz,
    input  logic        btnC,
    input  logic [15:0] sw,
    output logic [15:0] led,
    output logic [6:0]  seg,
    output logic        dp,
    output logic [3:0]  an,
    output logic        uart_tx,
    input  logic        uart_rx
);
    // Keep UART idle high until telemetry TX is enabled
    assign uart_tx = 1'b1;
    logic _unused_uart_rx;
    assign _unused_uart_rx = uart_rx;

    //--------------------------------------------------------------------------
    // Dual-Clock Generation via MMCME2_BASE
    //   VCO      = 100.00 MHz * 10 = 1000.00 MHz
    //   clk_axi  = 1000.00 / 10    =  100.00 MHz
    //   clk_axis = 1000.00 / 15    =   66.67 MHz
    //--------------------------------------------------------------------------
    logic mmcm_clkfb, mmcm_clkfb_buf;
    logic clk_axi_unbuf, clk_axis_unbuf;
    logic clk_axi, clk_axis;
    logic mmcm_locked;

    MMCME2_BASE #(
        .BANDWIDTH          ("OPTIMIZED"),
        .CLKFBOUT_MULT_F    (10.0),
        .CLKFBOUT_PHASE     (0.0),
        .CLKIN1_PERIOD      (10.0),
        .CLKOUT0_DIVIDE_F   (10.0), // 100.00 MHz AXI/DMA domain
        .CLKOUT1_DIVIDE     (15),   //  66.67 MHz Stream domain
        .DIVCLK_DIVIDE      (1),
        .REF_JITTER1        (0.010),
        .STARTUP_WAIT       ("FALSE")
    ) u_mmcm (
        .CLKOUT0   (clk_axi_unbuf),
        .CLKOUT0B  (),
        .CLKOUT1   (clk_axis_unbuf),
        .CLKOUT1B  (),
        .CLKOUT2   (),
        .CLKOUT2B  (),
        .CLKOUT3   (),
        .CLKOUT3B  (),
        .CLKOUT4   (),
        .CLKOUT5   (),
        .CLKOUT6   (),
        .CLKFBOUT  (mmcm_clkfb),
        .CLKFBOUTB (),
        .LOCKED    (mmcm_locked),
        .CLKIN1    (clk_100mhz),
        .PWRDWN    (1'b0),
        .RST       (btnC),
        .CLKFBIN   (mmcm_clkfb_buf)
    );

    BUFG u_bufg_fb   (.I(mmcm_clkfb),     .O(mmcm_clkfb_buf));
    BUFG u_bufg_axi  (.I(clk_axi_unbuf),  .O(clk_axi));
    BUFG u_bufg_axis (.I(clk_axis_unbuf), .O(clk_axis));

    // Synchronized active-low resets per clock domain
    (* ASYNC_REG = "TRUE" *) logic [1:0] rst_axi_sync_q;
    (* ASYNC_REG = "TRUE" *) logic [1:0] rst_axis_sync_q;
    logic rst_axi_n, rst_axis_n;

    always_ff @(posedge clk_axi or negedge mmcm_locked) begin
        if (!mmcm_locked) rst_axi_sync_q <= 2'b00;
        else              rst_axi_sync_q <= {rst_axi_sync_q[0], 1'b1};
    end
    always_ff @(posedge clk_axis or negedge mmcm_locked) begin
        if (!mmcm_locked) rst_axis_sync_q <= 2'b00;
        else              rst_axis_sync_q <= {rst_axis_sync_q[0], 1'b1};
    end
    assign rst_axi_n  = rst_axi_sync_q[1];
    assign rst_axis_n = rst_axis_sync_q[1];

    // Synchronize switches into clk_axi (and dma_enable into clk_axis)
    (* ASYNC_REG = "TRUE" *) logic [15:0] sw_sync1_q, sw_sync2_q;
    (* ASYNC_REG = "TRUE" *) logic        dma_en_axis_s1_q, dma_en_axis_s2_q;
    always_ff @(posedge clk_axi or negedge rst_axi_n) begin
        if (!rst_axi_n) begin
            sw_sync1_q <= '0;
            sw_sync2_q <= '0;
        end else begin
            sw_sync1_q <= sw;
            sw_sync2_q <= sw_sync1_q;
        end
    end
    always_ff @(posedge clk_axis or negedge rst_axis_n) begin
        if (!rst_axis_n) begin
            dma_en_axis_s1_q <= 1'b0;
            dma_en_axis_s2_q <= 1'b0;
        end else begin
            dma_en_axis_s1_q <= sw[1];
            dma_en_axis_s2_q <= dma_en_axis_s1_q;
        end
    end

    logic       arb_mode_cfg;
    logic       dma_en_cfg;
    logic       decerr_inj_cfg;
    logic       host_stress_cfg;
    logic [3:0] bram_wait_cfg;
    logic [2:0] disp_sel_cfg;

    assign arb_mode_cfg    = sw_sync2_q[0];
    assign dma_en_cfg      = sw_sync2_q[1];
    assign decerr_inj_cfg  = sw_sync2_q[2];
    assign host_stress_cfg = sw_sync2_q[3];
    assign bram_wait_cfg   = sw_sync2_q[7:4];
    assign disp_sel_cfg    = sw_sync2_q[10:8];

    // Heartbeat counters & CDC sync for axis heartbeat LED + fifo full flag
    logic [25:0] hb_axi_cnt_q;
    logic [25:0] hb_axis_cnt_q;
    (* ASYNC_REG = "TRUE" *) logic hb_axis_s1_q, hb_axis_s2_q;
    (* ASYNC_REG = "TRUE" *) logic fifo_full_s1_q, fifo_full_s2_q;

    always_ff @(posedge clk_axi or negedge rst_axi_n) begin
        if (!rst_axi_n) hb_axi_cnt_q <= '0;
        else            hb_axi_cnt_q <= hb_axi_cnt_q + 26'd1;
    end
    always_ff @(posedge clk_axis or negedge rst_axis_n) begin
        if (!rst_axis_n) hb_axis_cnt_q <= '0;
        else            hb_axis_cnt_q <= hb_axis_cnt_q + 26'd1;
    end

    //--------------------------------------------------------------------------
    // Interconnect, FIFO, BRAM, and DMA Signals
    //--------------------------------------------------------------------------
    logic [31:0] s0_awaddr, s0_wdata, s0_araddr, s0_rdata;
    logic [2:0]  s0_awprot, s0_arprot;
    logic [3:0]  s0_wstrb;
    logic [1:0]  s0_bresp, s0_rresp;
    logic        s0_awvalid, s0_awready, s0_wvalid, s0_wready;
    logic        s0_bvalid, s0_bready, s0_arvalid, s0_arready;
    logic        s0_rvalid, s0_rready;

    logic [31:0] s1_awaddr, s1_wdata, s1_araddr, s1_rdata;
    logic [2:0]  s1_awprot, s1_arprot;
    logic [3:0]  s1_wstrb;
    logic [1:0]  s1_bresp, s1_rresp;
    logic        s1_awvalid, s1_awready, s1_wvalid, s1_wready;
    logic        s1_bvalid, s1_bready, s1_arvalid, s1_arready;
    logic        s1_rvalid, s1_rready;

    logic [31:0] m0_awaddr, m0_wdata, m0_araddr, m0_rdata;
    logic [2:0]  m0_awprot, m0_arprot;
    logic [3:0]  m0_wstrb;
    logic [1:0]  m0_bresp, m0_rresp;
    logic        m0_awvalid, m0_awready, m0_wvalid, m0_wready;
    logic        m0_bvalid, m0_bready, m0_arvalid, m0_arready;
    logic        m0_rvalid, m0_rready;

    logic [31:0] m1_awaddr, m1_wdata, m1_araddr, m1_rdata;
    logic [2:0]  m1_awprot, m1_arprot;
    logic [3:0]  m1_wstrb;
    logic [1:0]  m1_bresp, m1_rresp;
    logic        m1_awvalid, m1_awready, m1_wvalid, m1_wready;
    logic        m1_bvalid, m1_bready, m1_arvalid, m1_arready;
    logic        m1_rvalid, m1_rready;

    logic [1:0]  wr_m0_grant, wr_m1_grant, rd_m0_grant, rd_m1_grant;
    logic        stat_s0_wr_done, stat_s1_wr_done, stat_s0_rd_done, stat_s1_rd_done;
    logic        stat_decerr_wr, stat_decerr_rd;

    logic [31:0] s_axis_tdata, m_axis_tdata;
    logic [3:0]  s_axis_tkeep, m_axis_tkeep;
    logic        s_axis_tlast, m_axis_tlast;
    logic        s_axis_tvalid, s_axis_tready;
    logic        m_axis_tvalid, m_axis_tready;
    logic        s_fifo_full, m_fifo_empty;

    logic        dma_irq, dma_busy, dma_err;
    logic [31:0] dma_words_written, dma_desc_done_cnt;

    always_ff @(posedge clk_axi or negedge rst_axi_n) begin
        if (!rst_axi_n) begin
            hb_axis_s1_q   <= 1'b0;
            hb_axis_s2_q   <= 1'b0;
            fifo_full_s1_q <= 1'b0;
            fifo_full_s2_q <= 1'b0;
        end else begin
            hb_axis_s1_q   <= hb_axis_cnt_q[25];
            hb_axis_s2_q   <= hb_axis_s1_q;
            fifo_full_s1_q <= s_fifo_full;
            fifo_full_s2_q <= fifo_full_s1_q;
        end
    end

    //--------------------------------------------------------------------------
    // Core DUT Instances
    //--------------------------------------------------------------------------
    axi4_lite_xbar_2x2 u_xbar (
        .aclk(clk_axi), .aresetn(rst_axi_n), .arb_mode(arb_mode_cfg),

        .s0_awaddr(s0_awaddr), .s0_awprot(s0_awprot), .s0_awvalid(s0_awvalid), .s0_awready(s0_awready),
        .s0_wdata(s0_wdata), .s0_wstrb(s0_wstrb), .s0_wvalid(s0_wvalid), .s0_wready(s0_wready),
        .s0_bresp(s0_bresp), .s0_bvalid(s0_bvalid), .s0_bready(s0_bready),
        .s0_araddr(s0_araddr), .s0_arprot(s0_arprot), .s0_arvalid(s0_arvalid), .s0_arready(s0_arready),
        .s0_rdata(s0_rdata), .s0_rresp(s0_rresp), .s0_rvalid(s0_rvalid), .s0_rready(s0_rready),

        .s1_awaddr(s1_awaddr), .s1_awprot(s1_awprot), .s1_awvalid(s1_awvalid), .s1_awready(s1_awready),
        .s1_wdata(s1_wdata), .s1_wstrb(s1_wstrb), .s1_wvalid(s1_wvalid), .s1_wready(s1_wready),
        .s1_bresp(s1_bresp), .s1_bvalid(s1_bvalid), .s1_bready(s1_bready),
        .s1_araddr(s1_araddr), .s1_arprot(s1_arprot), .s1_arvalid(s1_arvalid), .s1_arready(s1_arready),
        .s1_rdata(s1_rdata), .s1_rresp(s1_rresp), .s1_rvalid(s1_rvalid), .s1_rready(s1_rready),

        .m0_awaddr(m0_awaddr), .m0_awprot(m0_awprot), .m0_awvalid(m0_awvalid), .m0_awready(m0_awready),
        .m0_wdata(m0_wdata), .m0_wstrb(m0_wstrb), .m0_wvalid(m0_wvalid), .m0_wready(m0_wready),
        .m0_bresp(m0_bresp), .m0_bvalid(m0_bvalid), .m0_bready(m0_bready),
        .m0_araddr(m0_araddr), .m0_arprot(m0_arprot), .m0_arvalid(m0_arvalid), .m0_arready(m0_arready),
        .m0_rdata(m0_rdata), .m0_rresp(m0_rresp), .m0_rvalid(m0_rvalid), .m0_rready(m0_rready),

        .m1_awaddr(m1_awaddr), .m1_awprot(m1_awprot), .m1_awvalid(m1_awvalid), .m1_awready(m1_awready),
        .m1_wdata(m1_wdata), .m1_wstrb(m1_wstrb), .m1_wvalid(m1_wvalid), .m1_wready(m1_wready),
        .m1_bresp(m1_bresp), .m1_bvalid(m1_bvalid), .m1_bready(m1_bready),
        .m1_araddr(m1_araddr), .m1_arprot(m1_arprot), .m1_arvalid(m1_arvalid), .m1_arready(m1_arready),
        .m1_rdata(m1_rdata), .m1_rresp(m1_rresp), .m1_rvalid(m1_rvalid), .m1_rready(m1_rready),

        .wr_m0_grant(wr_m0_grant), .wr_m1_grant(wr_m1_grant),
        .rd_m0_grant(rd_m0_grant), .rd_m1_grant(rd_m1_grant),
        .stat_s0_wr_done(stat_s0_wr_done), .stat_s1_wr_done(stat_s1_wr_done),
        .stat_s0_rd_done(stat_s0_rd_done), .stat_s1_rd_done(stat_s1_rd_done),
        .stat_decerr_wr(stat_decerr_wr), .stat_decerr_rd(stat_decerr_rd)
    );

    async_axis_fifo u_async_fifo (
        .s_axis_aclk(clk_axis), .s_axis_aresetn(rst_axis_n),
        .s_axis_tdata(s_axis_tdata), .s_axis_tkeep(s_axis_tkeep),
        .s_axis_tlast(s_axis_tlast), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready),

        .m_axis_aclk(clk_axi), .m_axis_aresetn(rst_axi_n),
        .m_axis_tdata(m_axis_tdata), .m_axis_tkeep(m_axis_tkeep),
        .m_axis_tlast(m_axis_tlast), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready),

        .s_fifo_full(s_fifo_full), .m_fifo_empty(m_fifo_empty)
    );

    bram_axi_slave #(
        .MEM_WORDS (4096) // 16 KB (4 RAMB36E1 blocks on Artix-7)
    ) u_bram (
        .aclk(clk_axi), .aresetn(rst_axi_n), .wait_cycles(bram_wait_cfg),
        .s_axil_awaddr(m0_awaddr), .s_axil_awprot(m0_awprot), .s_axil_awvalid(m0_awvalid), .s_axil_awready(m0_awready),
        .s_axil_wdata(m0_wdata), .s_axil_wstrb(m0_wstrb), .s_axil_wvalid(m0_wvalid), .s_axil_wready(m0_wready),
        .s_axil_bresp(m0_bresp), .s_axil_bvalid(m0_bvalid), .s_axil_bready(m0_bready),
        .s_axil_araddr(m0_araddr), .s_axil_arprot(m0_arprot), .s_axil_arvalid(m0_arvalid), .s_axil_arready(m0_arready),
        .s_axil_rdata(m0_rdata), .s_axil_rresp(m0_rresp), .s_axil_rvalid(m0_rvalid), .s_axil_rready(m0_rready)
    );

    axi_sg_dma u_dma (
        .aclk(clk_axi), .aresetn(rst_axi_n),
        .s_axil_awaddr(m1_awaddr), .s_axil_awprot(m1_awprot), .s_axil_awvalid(m1_awvalid), .s_axil_awready(m1_awready),
        .s_axil_wdata(m1_wdata), .s_axil_wstrb(m1_wstrb), .s_axil_wvalid(m1_wvalid), .s_axil_wready(m1_wready),
        .s_axil_bresp(m1_bresp), .s_axil_bvalid(m1_bvalid), .s_axil_bready(m1_bready),
        .s_axil_araddr(m1_araddr), .s_axil_arprot(m1_arprot), .s_axil_arvalid(m1_arvalid), .s_axil_arready(m1_arready),
        .s_axil_rdata(m1_rdata), .s_axil_rresp(m1_rresp), .s_axil_rvalid(m1_rvalid), .s_axil_rready(m1_rready),

        .m_axil_awaddr(s1_awaddr), .m_axil_awprot(s1_awprot), .m_axil_awvalid(s1_awvalid), .m_axil_awready(s1_awready),
        .m_axil_wdata(s1_wdata), .m_axil_wstrb(s1_wstrb), .m_axil_wvalid(s1_wvalid), .m_axil_wready(s1_wready),
        .m_axil_bresp(s1_bresp), .m_axil_bvalid(s1_bvalid), .m_axil_bready(s1_bready),
        .m_axil_araddr(s1_araddr), .m_axil_arprot(s1_arprot), .m_axil_arvalid(s1_arvalid), .m_axil_arready(s1_arready),
        .m_axil_rdata(s1_rdata), .m_axil_rresp(s1_rresp), .m_axil_rvalid(s1_rvalid), .m_axil_rready(s1_rready),

        .s_axis_tdata(m_axis_tdata), .s_axis_tkeep(m_axis_tkeep),
        .s_axis_tlast(m_axis_tlast), .s_axis_tvalid(m_axis_tvalid),
        .s_axis_tready(m_axis_tready),

        .dma_irq(dma_irq), .dma_busy(dma_busy), .dma_err(dma_err),
        .dma_words_written(dma_words_written), .dma_desc_done_cnt(dma_desc_done_cnt)
    );

    //--------------------------------------------------------------------------
    // Hardware SVA Protocol Monitors on All 4 Crossbar Ports
    //--------------------------------------------------------------------------
    logic mon_err_s0, mon_err_s1, mon_err_m0, mon_err_m1;
    logic hw_sva_violation_sticky;

    axi4_lite_hw_mon u_mon_s0 (
        .aclk(clk_axi), .aresetn(rst_axi_n),
        .awaddr(s0_awaddr), .awprot(s0_awprot), .awvalid(s0_awvalid), .awready(s0_awready),
        .wdata(s0_wdata), .wstrb(s0_wstrb), .wvalid(s0_wvalid), .wready(s0_wready),
        .bresp(s0_bresp), .bvalid(s0_bvalid), .bready(s0_bready),
        .araddr(s0_araddr), .arprot(s0_arprot), .arvalid(s0_arvalid), .arready(s0_arready),
        .rdata(s0_rdata), .rresp(s0_rresp), .rvalid(s0_rvalid), .rready(s0_rready),
        .violation_sticky(mon_err_s0)
    );
    axi4_lite_hw_mon u_mon_s1 (
        .aclk(clk_axi), .aresetn(rst_axi_n),
        .awaddr(s1_awaddr), .awprot(s1_awprot), .awvalid(s1_awvalid), .awready(s1_awready),
        .wdata(s1_wdata), .wstrb(s1_wstrb), .wvalid(s1_wvalid), .wready(s1_wready),
        .bresp(s1_bresp), .bvalid(s1_bvalid), .bready(s1_bready),
        .araddr(s1_araddr), .arprot(s1_arprot), .arvalid(s1_arvalid), .arready(s1_arready),
        .rdata(s1_rdata), .rresp(s1_rresp), .rvalid(s1_rvalid), .rready(s1_rready),
        .violation_sticky(mon_err_s1)
    );
    axi4_lite_hw_mon u_mon_m0 (
        .aclk(clk_axi), .aresetn(rst_axi_n),
        .awaddr(m0_awaddr), .awprot(m0_awprot), .awvalid(m0_awvalid), .awready(m0_awready),
        .wdata(m0_wdata), .wstrb(m0_wstrb), .wvalid(m0_wvalid), .wready(m0_wready),
        .bresp(m0_bresp), .bvalid(m0_bvalid), .bready(m0_bready),
        .araddr(m0_araddr), .arprot(m0_arprot), .arvalid(m0_arvalid), .arready(m0_arready),
        .rdata(m0_rdata), .rresp(m0_rresp), .rvalid(m0_rvalid), .rready(m0_rready),
        .violation_sticky(mon_err_m0)
    );
    axi4_lite_hw_mon u_mon_m1 (
        .aclk(clk_axi), .aresetn(rst_axi_n),
        .awaddr(m1_awaddr), .awprot(m1_awprot), .awvalid(m1_awvalid), .awready(m1_awready),
        .wdata(m1_wdata), .wstrb(m1_wstrb), .wvalid(m1_wvalid), .wready(m1_wready),
        .bresp(m1_bresp), .bvalid(m1_bvalid), .bready(m1_bready),
        .araddr(m1_araddr), .arprot(m1_arprot), .arvalid(m1_arvalid), .arready(m1_arready),
        .rdata(m1_rdata), .rresp(m1_rresp), .rvalid(m1_rvalid), .rready(m1_rready),
        .violation_sticky(mon_err_m1)
    );
    assign hw_sva_violation_sticky = mon_err_s0 | mon_err_s1 | mon_err_m0 | mon_err_m1;

    //--------------------------------------------------------------------------
    // Self-Driving AXI4-Stream Producer (66.67 MHz clk_axis domain)
    // Generates continuous 8-word incrementing packets (TLAST on beat 7)
    //--------------------------------------------------------------------------
    logic [31:0] axis_word_cnt_q;
    logic [2:0]  axis_beat_q;

    assign s_axis_tvalid = dma_en_axis_s2_q;
    assign s_axis_tdata  = axis_word_cnt_q;
    assign s_axis_tkeep  = 4'hF;
    assign s_axis_tlast  = (axis_beat_q == 3'd7);

    always_ff @(posedge clk_axis or negedge rst_axis_n) begin
        if (!rst_axis_n) begin
            axis_word_cnt_q <= 32'h0000_0001;
            axis_beat_q     <= 3'd0;
        end else if (s_axis_tvalid && s_axis_tready) begin
            axis_word_cnt_q <= axis_word_cnt_q + 32'd1;
            axis_beat_q     <= axis_beat_q + 3'd1;
        end
    end

    //--------------------------------------------------------------------------
    // Self-Driving Host Controller FSM (100 MHz clk_axi domain, S0_AXI)
    // Loops: Program 2-BD chain -> Start DMA -> Contend / Poll / Optional DECERR
    //        -> Verify DMA payload integrity in BRAM -> W1C clear -> Repeat
    //--------------------------------------------------------------------------
    typedef enum logic [2:0] {
        H_PROG_BD  = 3'd0,
        H_WR_ISSUE = 3'd1,
        H_WR_WAIT  = 3'd2,
        H_POLL_AR  = 3'd3,
        H_POLL_R   = 3'd4,
        H_VERIFY   = 3'd5,
        H_CLEAR    = 3'd6
    } host_state_t;

    host_state_t h_state_q;
    logic [3:0]  h_step_q;
    logic        h_aw_sent_q, h_w_sent_q;
    logic [31:0] h_awaddr_q, h_wdata_q, h_araddr_q;
    logic [31:0] h_exp_word_q;
    logic [15:0] match_cnt_q;
    logic        data_mismatch_sticky_q;
    logic        decerr_seen_sticky_q;

    // Crossbar Telemetry Counters
    logic [15:0] s0_win_cnt_q, s1_win_cnt_q, decerr_cnt_q;
    logic [31:0] total_dma_words_q, total_dma_descs_q;

    always_ff @(posedge clk_axi or negedge rst_axi_n) begin
        if (!rst_axi_n) begin
            s0_win_cnt_q         <= '0;
            s1_win_cnt_q         <= '0;
            decerr_cnt_q         <= '0;
            decerr_seen_sticky_q <= 1'b0;
        end else begin
            if (stat_s0_wr_done || stat_s0_rd_done) s0_win_cnt_q <= s0_win_cnt_q + 16'd1;
            if (stat_s1_wr_done || stat_s1_rd_done) s1_win_cnt_q <= s1_win_cnt_q + 16'd1;
            if (stat_decerr_wr  || stat_decerr_rd) begin
                decerr_cnt_q         <= decerr_cnt_q + 16'd1;
                decerr_seen_sticky_q <= 1'b1;
            end
        end
    end

    // BD setup table (10 writes: 4 words BD0 + 4 words BD1 + CUR_DESC + CTRL)
    always_comb begin
        case (h_step_q)
            4'd0: begin h_awaddr_q = 32'h0000_0100; h_wdata_q = 32'h0000_0110; end // BD0.next = BD1
            4'd1: begin h_awaddr_q = 32'h0000_0104; h_wdata_q = 32'h0000_1000; end // BD0.dst
            4'd2: begin h_awaddr_q = 32'h0000_0108; h_wdata_q = 32'd32;        end // BD0.len = 8 words
            4'd3: begin h_awaddr_q = 32'h0000_010C; h_wdata_q = 32'h0000_0001; end // BD0.ctrl = VALID
            4'd4: begin h_awaddr_q = 32'h0000_0110; h_wdata_q = 32'h0000_0000; end // BD1.next = NULL
            4'd5: begin h_awaddr_q = 32'h0000_0114; h_wdata_q = 32'h0000_1100; end // BD1.dst
            4'd6: begin h_awaddr_q = 32'h0000_0118; h_wdata_q = 32'd32;        end // BD1.len = 8 words
            4'd7: begin h_awaddr_q = 32'h0000_011C; h_wdata_q = 32'h0000_0003; end // BD1.ctrl = VALID|LAST
            4'd8: begin h_awaddr_q = 32'h4000_0008; h_wdata_q = 32'h0000_0100; end // DMA.CUR_DESC
            4'd9: begin h_awaddr_q = 32'h4000_0000; h_wdata_q = 32'h0000_0003; end // DMA.CTRL = IRQ_EN|START
            default: begin h_awaddr_q = 32'h4000_0004; h_wdata_q = 32'h0000_0006; end // W1C DONE|ERR
        endcase
    end

    // Host AXI4-Lite S0 outputs
    assign s0_awprot  = 3'b000;
    assign s0_wstrb   = 4'hF;
    assign s0_awvalid = ((h_state_q == H_WR_ISSUE) || (h_state_q == H_CLEAR)) && !h_aw_sent_q;
    assign s0_awaddr  = (h_state_q == H_CLEAR) ? 32'h4000_0004 : h_awaddr_q;
    assign s0_wvalid  = ((h_state_q == H_WR_ISSUE) || (h_state_q == H_CLEAR)) && !h_w_sent_q;
    assign s0_wdata   = (h_state_q == H_CLEAR) ? 32'h0000_0006 : h_wdata_q;
    assign s0_bready  = (h_state_q == H_WR_WAIT);

    assign s0_arprot  = 3'b000;
    assign s0_arvalid = (h_state_q == H_POLL_AR);
    assign s0_araddr  = h_araddr_q;
    assign s0_rready  = (h_state_q == H_POLL_R);

    logic h_aw_done, h_w_done;
    assign h_aw_done = h_aw_sent_q || (s0_awvalid && s0_awready);
    assign h_w_done  = h_w_sent_q  || (s0_wvalid  && s0_wready);

    // Track cumulative counters across chains
    logic [31:0] prev_words_q;
    always_ff @(posedge clk_axi or negedge rst_axi_n) begin
        if (!rst_axi_n) begin
            h_state_q              <= H_PROG_BD;
            h_step_q               <= 4'd0;
            h_aw_sent_q            <= 1'b0;
            h_w_sent_q             <= 1'b0;
            h_araddr_q             <= 32'h4000_0004;
            h_exp_word_q           <= 32'h0000_0001;
            match_cnt_q            <= 16'd0;
            data_mismatch_sticky_q <= 1'b0;
            total_dma_words_q      <= 32'd0;
            total_dma_descs_q      <= 32'd0;
            prev_words_q           <= 32'd0;
        end else begin
            case (h_state_q)
                H_PROG_BD: begin
                    h_aw_sent_q <= 1'b0;
                    h_w_sent_q  <= 1'b0;
                    if (dma_en_cfg) begin
                        h_step_q  <= 4'd0;
                        h_state_q <= H_WR_ISSUE;
                    end
                end

                H_WR_ISSUE: begin
                    if (s0_awvalid && s0_awready) h_aw_sent_q <= 1'b1;
                    if (s0_wvalid  && s0_wready)  h_w_sent_q  <= 1'b1;
                    if (h_aw_done && h_w_done)    h_state_q   <= H_WR_WAIT;
                end

                H_WR_WAIT: begin
                    if (s0_bvalid && s0_bready) begin
                        h_aw_sent_q <= 1'b0;
                        h_w_sent_q  <= 1'b0;
                        if (h_step_q == 4'd10) begin
                            // Returned from H_CLEAR write
                            h_state_q <= H_PROG_BD;
                        end else if (h_step_q == 4'd9) begin
                            // DMA started; begin polling STATUS (or stress/DECERR)
                            h_araddr_q <= 32'h4000_0004;
                            h_state_q  <= H_POLL_AR;
                        end else begin
                            h_step_q  <= h_step_q + 4'd1;
                            h_state_q <= H_WR_ISSUE;
                        end
                    end
                end

                H_POLL_AR: begin
                    if (s0_arvalid && s0_arready) h_state_q <= H_POLL_R;
                end

                H_POLL_R: begin
                    if (s0_rvalid && s0_rready) begin
                        if (h_araddr_q == 32'h8000_0000) begin
                            // Deliberate DECERR probe completed
                            h_araddr_q <= 32'h4000_0004;
                            h_state_q  <= H_POLL_AR;
                        end else if (h_araddr_q == 32'h0000_1000) begin
                            // Host BRAM contention readback check
                            if (s0_rdata == h_exp_word_q) begin
                                match_cnt_q  <= match_cnt_q + 16'd1;
                                h_exp_word_q <= h_exp_word_q + 32'd16; // Next chain BD0[0]
                            end else if (dma_en_cfg && (total_dma_descs_q != 32'd0)) begin
                                data_mismatch_sticky_q <= 1'b1;
                            end
                            h_step_q    <= 4'd10;
                            h_aw_sent_q <= 1'b0;
                            h_w_sent_q  <= 1'b0;
                            h_state_q   <= H_CLEAR;
                        end else begin
                            // STATUS poll response
                            if (s0_rdata[1] && !s0_rdata[0]) begin
                                total_dma_words_q <= total_dma_words_q + dma_words_written;
                                total_dma_descs_q <= total_dma_descs_q + dma_desc_done_cnt;
                                prev_words_q      <= dma_words_written;
                                h_araddr_q        <= 32'h0000_1000;
                                h_state_q         <= H_VERIFY;
                            end else if (decerr_inj_cfg && !s0_rdata[0] && !dma_en_cfg) begin
                                h_araddr_q <= 32'h8000_0000;
                                h_state_q  <= H_POLL_AR;
                            end else if (decerr_inj_cfg && hb_axi_cnt_q[5:0] == 6'd0) begin
                                h_araddr_q <= 32'h8000_0000;
                                h_state_q  <= H_POLL_AR;
                            end else if (host_stress_cfg) begin
                                // Keep contending against S1 DMA on crossbar
                                h_araddr_q <= 32'h4000_0004;
                                h_state_q  <= H_POLL_AR;
                            end else begin
                                h_araddr_q <= 32'h4000_0004;
                                h_state_q  <= H_POLL_AR;
                            end
                        end
                    end
                end

                H_VERIFY: begin
                    h_araddr_q <= 32'h0000_1000;
                    h_state_q  <= H_POLL_AR;
                end

                H_CLEAR: begin
                    if (s0_awvalid && s0_awready) h_aw_sent_q <= 1'b1;
                    if (s0_wvalid  && s0_wready)  h_w_sent_q  <= 1'b1;
                    if (h_aw_done && h_w_done)    h_state_q   <= H_WR_WAIT;
                end

                default: h_state_q <= H_PROG_BD;
            endcase
        end
    end

    // Suppress unused lint warnings on diagnostic signals
    logic _unused_dbg;
    assign _unused_dbg = ^{wr_m1_grant, rd_m1_grant, prev_words_q};

    //--------------------------------------------------------------------------
    // 4-Digit Multiplexed 7-Segment Display (active-low anodes & segments)
    //--------------------------------------------------------------------------
    logic [15:0] disp_val;
    always_comb begin
        case (disp_sel_cfg)
            3'b000:  disp_val = total_dma_words_q[15:0];
            3'b001:  disp_val = {s0_win_cnt_q[15:8], s1_win_cnt_q[15:8]};
            3'b010:  disp_val = total_dma_descs_q[15:0];
            3'b011:  disp_val = decerr_cnt_q;
            3'b100:  disp_val = match_cnt_q;
            default: disp_val = 16'hA4DA;
        endcase
    end

    logic [17:0] seg_div_q;
    logic [3:0]  nibble;
    always_ff @(posedge clk_axi or negedge rst_axi_n) begin
        if (!rst_axi_n) seg_div_q <= '0;
        else            seg_div_q <= seg_div_q + 18'd1;
    end

    always_comb begin
        case (seg_div_q[17:16])
            2'd0: begin an = 4'b1110; nibble = disp_val[3:0];   end
            2'd1: begin an = 4'b1101; nibble = disp_val[7:4];   end
            2'd2: begin an = 4'b1011; nibble = disp_val[11:8];  end
            2'd3: begin an = 4'b0111; nibble = disp_val[15:12]; end
        endcase
        dp = 1'b1;
        case (nibble)
            4'h0: seg = 7'b1000000;
            4'h1: seg = 7'b1111001;
            4'h2: seg = 7'b0100100;
            4'h3: seg = 7'b0110000;
            4'h4: seg = 7'b0011001;
            4'h5: seg = 7'b0010010;
            4'h6: seg = 7'b0000010;
            4'h7: seg = 7'b1111000;
            4'h8: seg = 7'b0000000;
            4'h9: seg = 7'b0010000;
            4'hA: seg = 7'b0001000;
            4'hB: seg = 7'b0000011;
            4'hC: seg = 7'b1000110;
            4'hD: seg = 7'b0100001;
            4'hE: seg = 7'b0000110;
            4'hF: seg = 7'b0001110;
        endcase
    end

    //--------------------------------------------------------------------------
    // Status LEDs
    //--------------------------------------------------------------------------
    assign led[0]     = mmcm_locked;
    assign led[1]     = arb_mode_cfg;
    assign led[2]     = dma_busy;
    assign led[3]     = dma_irq;
    assign led[4]     = dma_err;
    assign led[5]     = fifo_full_s2_q;
    assign led[6]     = m_fifo_empty;
    assign led[7]     = hw_sva_violation_sticky; // Sticky SVA violation flag (must stay OFF)
    assign led[8]     = data_mismatch_sticky_q;  // Sticky payload mismatch (must stay OFF)
    assign led[9]     = decerr_seen_sticky_q;
    assign led[10]    = hb_axi_cnt_q[25];
    assign led[11]    = hb_axis_s2_q;
    assign led[13:12] = wr_m0_grant;
    assign led[15:14] = rd_m0_grant;

endmodule : basys3_hil_top
