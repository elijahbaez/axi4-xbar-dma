//==============================================================================
// File: xbar_formal_tb.sv
// Description: SymbiYosys formal verification harness for axi4_lite_xbar_2x2.
//              Proves:
//                - Downstream M0/M1 and upstream S0/S1 AXI4-Lite stability
//                - Mutual exclusion & single-target exclusivity
//                - Address decode exclusivity & DECERR routing
//                - Bounded liveness / deadlock freedom under bounded wait
//              Covers:
//                - Simultaneous M0 read + M1 write (no HoL blocking)
//                - Contention alternation on M0
//                - DECERR read and write completions
//==============================================================================
`timescale 1ns/1ps

module xbar_formal_tb #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32
) (
    input logic                    aclk,
    input logic                    aresetn,
    input logic                    arb_mode,

    // Upstream Master S0 inputs (driven by solver)
    input logic [ADDR_WIDTH-1:0]   s0_awaddr,
    input logic [2:0]              s0_awprot,
    input logic                    s0_awvalid,
    input logic [DATA_WIDTH-1:0]   s0_wdata,
    input logic [DATA_WIDTH/8-1:0] s0_wstrb,
    input logic                    s0_wvalid,
    input logic                    s0_bready,
    input logic [ADDR_WIDTH-1:0]   s0_araddr,
    input logic [2:0]              s0_arprot,
    input logic                    s0_arvalid,
    input logic                    s0_rready,

    // Upstream Master S1 inputs (driven by solver)
    input logic [ADDR_WIDTH-1:0]   s1_awaddr,
    input logic [2:0]              s1_awprot,
    input logic                    s1_awvalid,
    input logic [DATA_WIDTH-1:0]   s1_wdata,
    input logic [DATA_WIDTH/8-1:0] s1_wstrb,
    input logic                    s1_wvalid,
    input logic                    s1_bready,
    input logic [ADDR_WIDTH-1:0]   s1_araddr,
    input logic [2:0]              s1_arprot,
    input logic                    s1_arvalid,
    input logic                    s1_rready,

    // Downstream Slave M0 inputs (driven by solver)
    input logic                    m0_awready,
    input logic                    m0_wready,
    input logic [1:0]              m0_bresp,
    input logic                    m0_bvalid,
    input logic                    m0_arready,
    input logic [DATA_WIDTH-1:0]   m0_rdata,
    input logic [1:0]              m0_rresp,
    input logic                    m0_rvalid,

    // Downstream Slave M1 inputs (driven by solver)
    input logic                    m1_awready,
    input logic                    m1_wready,
    input logic [1:0]              m1_bresp,
    input logic                    m1_bvalid,
    input logic                    m1_arready,
    input logic [DATA_WIDTH-1:0]   m1_rdata,
    input logic [1:0]              m1_rresp,
    input logic                    m1_rvalid
);
    // DUT outputs
    logic                    s0_awready, s0_wready, s0_bvalid, s0_arready, s0_rvalid;
    logic [1:0]              s0_bresp, s0_rresp;
    logic [DATA_WIDTH-1:0]   s0_rdata;

    logic                    s1_awready, s1_wready, s1_bvalid, s1_arready, s1_rvalid;
    logic [1:0]              s1_bresp, s1_rresp;
    logic [DATA_WIDTH-1:0]   s1_rdata;

    logic [ADDR_WIDTH-1:0]   m0_awaddr, m0_araddr;
    logic [2:0]              m0_awprot, m0_arprot;
    logic                    m0_awvalid, m0_wvalid, m0_bready, m0_arvalid, m0_rready;
    logic [DATA_WIDTH-1:0]   m0_wdata;
    logic [DATA_WIDTH/8-1:0] m0_wstrb;

    logic [ADDR_WIDTH-1:0]   m1_awaddr, m1_araddr;
    logic [2:0]              m1_awprot, m1_arprot;
    logic                    m1_awvalid, m1_wvalid, m1_bready, m1_arvalid, m1_rready;
    logic [DATA_WIDTH-1:0]   m1_wdata;
    logic [DATA_WIDTH/8-1:0] m1_wstrb;

    logic [1:0]              wr_m0_grant, wr_m1_grant, rd_m0_grant, rd_m1_grant;
    logic                    stat_s0_wr_done, stat_s1_wr_done;
    logic                    stat_s0_rd_done, stat_s1_rd_done;
    logic                    stat_decerr_wr, stat_decerr_rd;

    axi4_lite_xbar_2x2 #(
        .ADDR_WIDTH (ADDR_WIDTH),
        .DATA_WIDTH (DATA_WIDTH)
    ) dut (
        .aclk            (aclk),
        .aresetn         (aresetn),
        .arb_mode        (arb_mode),

        .s0_awaddr       (s0_awaddr),
        .s0_awprot       (s0_awprot),
        .s0_awvalid      (s0_awvalid),
        .s0_awready      (s0_awready),
        .s0_wdata        (s0_wdata),
        .s0_wstrb        (s0_wstrb),
        .s0_wvalid       (s0_wvalid),
        .s0_wready       (s0_wready),
        .s0_bresp        (s0_bresp),
        .s0_bvalid       (s0_bvalid),
        .s0_bready       (s0_bready),
        .s0_araddr       (s0_araddr),
        .s0_arprot       (s0_arprot),
        .s0_arvalid      (s0_arvalid),
        .s0_arready      (s0_arready),
        .s0_rdata        (s0_rdata),
        .s0_rresp        (s0_rresp),
        .s0_rvalid       (s0_rvalid),
        .s0_rready       (s0_rready),

        .s1_awaddr       (s1_awaddr),
        .s1_awprot       (s1_awprot),
        .s1_awvalid      (s1_awvalid),
        .s1_awready      (s1_awready),
        .s1_wdata        (s1_wdata),
        .s1_wstrb        (s1_wstrb),
        .s1_wvalid       (s1_wvalid),
        .s1_wready       (s1_wready),
        .s1_bresp        (s1_bresp),
        .s1_bvalid       (s1_bvalid),
        .s1_bready       (s1_bready),
        .s1_araddr       (s1_araddr),
        .s1_arprot       (s1_arprot),
        .s1_arvalid      (s1_arvalid),
        .s1_arready      (s1_arready),
        .s1_rdata        (s1_rdata),
        .s1_rresp        (s1_rresp),
        .s1_rvalid       (s1_rvalid),
        .s1_rready       (s1_rready),

        .m0_awaddr       (m0_awaddr),
        .m0_awprot       (m0_awprot),
        .m0_awvalid      (m0_awvalid),
        .m0_awready      (m0_awready),
        .m0_wdata        (m0_wdata),
        .m0_wstrb        (m0_wstrb),
        .m0_wvalid       (m0_wvalid),
        .m0_wready       (m0_wready),
        .m0_bresp        (m0_bresp),
        .m0_bvalid       (m0_bvalid),
        .m0_bready       (m0_bready),
        .m0_araddr       (m0_araddr),
        .m0_arprot       (m0_arprot),
        .m0_arvalid      (m0_arvalid),
        .m0_arready      (m0_arready),
        .m0_rdata        (m0_rdata),
        .m0_rresp        (m0_rresp),
        .m0_rvalid       (m0_rvalid),
        .m0_rready       (m0_rready),

        .m1_awaddr       (m1_awaddr),
        .m1_awprot       (m1_awprot),
        .m1_awvalid      (m1_awvalid),
        .m1_awready      (m1_awready),
        .m1_wdata        (m1_wdata),
        .m1_wstrb        (m1_wstrb),
        .m1_wvalid       (m1_wvalid),
        .m1_wready       (m1_wready),
        .m1_bresp        (m1_bresp),
        .m1_bvalid       (m1_bvalid),
        .m1_bready       (m1_bready),
        .m1_araddr       (m1_araddr),
        .m1_arprot       (m1_arprot),
        .m1_arvalid      (m1_arvalid),
        .m1_arready      (m1_arready),
        .m1_rdata        (m1_rdata),
        .m1_rresp        (m1_rresp),
        .m1_rvalid       (m1_rvalid),
        .m1_rready       (m1_rready),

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

    //--------------------------------------------------------------------------
    // Bind reusable AXI4-Lite SVA on downstream M0, M1, and upstream S0, S1
    //--------------------------------------------------------------------------
    axi4_lite_sva #(.ADDR_WIDTH(ADDR_WIDTH), .DATA_WIDTH(DATA_WIDTH), .PORT_NAME("M0")) u_sva_m0 (
        .aclk(aclk), .aresetn(aresetn),
        .awaddr(m0_awaddr), .awprot(m0_awprot), .awvalid(m0_awvalid), .awready(m0_awready),
        .wdata(m0_wdata), .wstrb(m0_wstrb), .wvalid(m0_wvalid), .wready(m0_wready),
        .bresp(m0_bresp), .bvalid(m0_bvalid), .bready(m0_bready),
        .araddr(m0_araddr), .arprot(m0_arprot), .arvalid(m0_arvalid), .arready(m0_arready),
        .rdata(m0_rdata), .rresp(m0_rresp), .rvalid(m0_rvalid), .rready(m0_rready)
    );

    axi4_lite_sva #(.ADDR_WIDTH(ADDR_WIDTH), .DATA_WIDTH(DATA_WIDTH), .PORT_NAME("M1")) u_sva_m1 (
        .aclk(aclk), .aresetn(aresetn),
        .awaddr(m1_awaddr), .awprot(m1_awprot), .awvalid(m1_awvalid), .awready(m1_awready),
        .wdata(m1_wdata), .wstrb(m1_wstrb), .wvalid(m1_wvalid), .wready(m1_wready),
        .bresp(m1_bresp), .bvalid(m1_bvalid), .bready(m1_bready),
        .araddr(m1_araddr), .arprot(m1_arprot), .arvalid(m1_arvalid), .arready(m1_arready),
        .rdata(m1_rdata), .rresp(m1_rresp), .rvalid(m1_rvalid), .rready(m1_rready)
    );

    axi4_lite_sva #(.ADDR_WIDTH(ADDR_WIDTH), .DATA_WIDTH(DATA_WIDTH), .PORT_NAME("S0")) u_sva_s0 (
        .aclk(aclk), .aresetn(aresetn),
        .awaddr(s0_awaddr), .awprot(s0_awprot), .awvalid(s0_awvalid), .awready(s0_awready),
        .wdata(s0_wdata), .wstrb(s0_wstrb), .wvalid(s0_wvalid), .wready(s0_wready),
        .bresp(s0_bresp), .bvalid(s0_bvalid), .bready(s0_bready),
        .araddr(s0_araddr), .arprot(s0_arprot), .arvalid(s0_arvalid), .arready(s0_arready),
        .rdata(s0_rdata), .rresp(s0_rresp), .rvalid(s0_rvalid), .rready(s0_rready)
    );

    axi4_lite_sva #(.ADDR_WIDTH(ADDR_WIDTH), .DATA_WIDTH(DATA_WIDTH), .PORT_NAME("S1")) u_sva_s1 (
        .aclk(aclk), .aresetn(aresetn),
        .awaddr(s1_awaddr), .awprot(s1_awprot), .awvalid(s1_awvalid), .awready(s1_awready),
        .wdata(s1_wdata), .wstrb(s1_wstrb), .wvalid(s1_wvalid), .wready(s1_wready),
        .bresp(s1_bresp), .bvalid(s1_bvalid), .bready(s1_bready),
        .araddr(s1_araddr), .arprot(s1_arprot), .arvalid(s1_arvalid), .arready(s1_arready),
        .rdata(s1_rdata), .rresp(s1_rresp), .rvalid(s1_rvalid), .rready(s1_rready)
    );

    xbar_arbiter_sva #(.ADDR_WIDTH(ADDR_WIDTH)) u_arb_sva (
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

    //--------------------------------------------------------------------------
    // Formal Assumptions (Legal AMBA AXI4-Lite Master/Slave Behavior)
    //--------------------------------------------------------------------------
    logic f_past_valid;
    initial f_past_valid = 1'b0;

    // Bounded latency counters for deadlock-freedom proof
    localparam int MAX_SLAVE_WAIT = 2;
    logic [2:0] m0_aw_stall, m0_w_stall, m0_ar_stall;
    logic [2:0] m1_aw_stall, m1_w_stall, m1_ar_stall;
    logic [2:0] m0_b_wait, m0_r_wait, m1_b_wait, m1_r_wait;
    logic [2:0] s0_b_stall, s0_r_stall, s1_b_stall, s1_r_stall;

    // Downstream slave outstanding tracker (prevents spurious bvalid/rvalid)
    logic m0_b_pending, m0_r_pending, m1_b_pending, m1_r_pending;
    logic m0_aw_seen, m0_w_seen, m1_aw_seen, m1_w_seen;

    // Black-box master request trackers (no hierarchical array refs for Yosys)
    logic s0_aw_pend, s0_w_pend, s0_ar_pend;
    logic s1_aw_pend, s1_w_pend, s1_ar_pend;

    // Track master request completion wait for bounded liveness
    logic [5:0] s0_wr_lat, s1_wr_lat, s0_rd_lat, s1_rd_lat;

    always @(posedge aclk) begin
        f_past_valid <= 1'b1;

        if (!f_past_valid) begin
            assume(!aresetn);
        end else begin
            assume(aresetn);
        end

        if (!aresetn) begin
            // Hold upstream valids low in reset
            assume(!s0_awvalid && !s0_wvalid && !s0_arvalid);
            assume(!s1_awvalid && !s1_wvalid && !s1_arvalid);
            assume(!m0_bvalid && !m0_rvalid && !m1_bvalid && !m1_rvalid);

            m0_aw_stall <= 0; m0_w_stall <= 0; m0_ar_stall <= 0;
            m1_aw_stall <= 0; m1_w_stall <= 0; m1_ar_stall <= 0;
            m0_b_wait   <= 0; m0_r_wait  <= 0; m1_b_wait   <= 0; m1_r_wait <= 0;
            s0_b_stall  <= 0; s0_r_stall <= 0; s1_b_stall  <= 0; s1_r_stall <= 0;
            m0_b_pending <= 0; m0_r_pending <= 0;
            m1_b_pending <= 0; m1_r_pending <= 0;
            m0_aw_seen <= 0; m0_w_seen <= 0;
            m1_aw_seen <= 0; m1_w_seen <= 0;
            s0_aw_pend <= 0; s0_w_pend <= 0; s0_ar_pend <= 0;
            s1_aw_pend <= 0; s1_w_pend <= 0; s1_ar_pend <= 0;
            s0_wr_lat <= 0; s1_wr_lat <= 0; s0_rd_lat <= 0; s1_rd_lat <= 0;
        end else begin
            // --- Legal upstream master stability assumptions ---
            if ($past(aresetn)) begin
                if ($past(s0_awvalid) && !$past(s0_awready)) begin
                    assume(s0_awvalid);
                    assume(s0_awaddr == $past(s0_awaddr));
                    assume(s0_awprot == $past(s0_awprot));
                end
                if ($past(s0_wvalid) && !$past(s0_wready)) begin
                    assume(s0_wvalid);
                    assume(s0_wdata == $past(s0_wdata));
                    assume(s0_wstrb == $past(s0_wstrb));
                end
                if ($past(s0_arvalid) && !$past(s0_arready)) begin
                    assume(s0_arvalid);
                    assume(s0_araddr == $past(s0_araddr));
                    assume(s0_arprot == $past(s0_arprot));
                end
                if ($past(s1_awvalid) && !$past(s1_awready)) begin
                    assume(s1_awvalid);
                    assume(s1_awaddr == $past(s1_awaddr));
                    assume(s1_awprot == $past(s1_awprot));
                end
                if ($past(s1_wvalid) && !$past(s1_wready)) begin
                    assume(s1_wvalid);
                    assume(s1_wdata == $past(s1_wdata));
                    assume(s1_wstrb == $past(s1_wstrb));
                end
                if ($past(s1_arvalid) && !$past(s1_arready)) begin
                    assume(s1_arvalid);
                    assume(s1_araddr == $past(s1_araddr));
                    assume(s1_arprot == $past(s1_arprot));
                end

                // --- Legal downstream slave stability assumptions ---
                if ($past(m0_bvalid) && !$past(m0_bready)) begin
                    assume(m0_bvalid);
                    assume(m0_bresp == $past(m0_bresp));
                end
                if ($past(m0_rvalid) && !$past(m0_rready)) begin
                    assume(m0_rvalid);
                    assume(m0_rdata == $past(m0_rdata));
                    assume(m0_rresp == $past(m0_rresp));
                end
                if ($past(m1_bvalid) && !$past(m1_bready)) begin
                    assume(m1_bvalid);
                    assume(m1_bresp == $past(m1_bresp));
                end
                if ($past(m1_rvalid) && !$past(m1_rready)) begin
                    assume(m1_rvalid);
                    assume(m1_rdata == $past(m1_rdata));
                    assume(m1_rresp == $past(m1_rresp));
                end
            end

            // --- Bounded slave wait assumptions (for liveness/deadlock proof) ---
            if (m0_awvalid && !m0_awready) m0_aw_stall <= m0_aw_stall + 1; else m0_aw_stall <= 0;
            if (m0_wvalid  && !m0_wready)  m0_w_stall  <= m0_w_stall  + 1; else m0_w_stall  <= 0;
            if (m0_arvalid && !m0_arready) m0_ar_stall <= m0_ar_stall + 1; else m0_ar_stall <= 0;
            if (m1_awvalid && !m1_awready) m1_aw_stall <= m1_aw_stall + 1; else m1_aw_stall <= 0;
            if (m1_wvalid  && !m1_wready)  m1_w_stall  <= m1_w_stall  + 1; else m1_w_stall  <= 0;
            if (m1_arvalid && !m1_arready) m1_ar_stall <= m1_ar_stall + 1; else m1_ar_stall <= 0;

            assume(m0_aw_stall <= MAX_SLAVE_WAIT);
            assume(m0_w_stall  <= MAX_SLAVE_WAIT);
            assume(m0_ar_stall <= MAX_SLAVE_WAIT);
            assume(m1_aw_stall <= MAX_SLAVE_WAIT);
            assume(m1_w_stall  <= MAX_SLAVE_WAIT);
            assume(m1_ar_stall <= MAX_SLAVE_WAIT);

            // Track downstream handshakes to bound response latency
            if (m0_awvalid && m0_awready) m0_aw_seen <= 1'b1;
            if (m0_wvalid  && m0_wready)  m0_w_seen  <= 1'b1;
            if ((m0_aw_seen || (m0_awvalid && m0_awready)) &&
                (m0_w_seen  || (m0_wvalid  && m0_wready))) begin
                m0_aw_seen   <= 1'b0;
                m0_w_seen    <= 1'b0;
                m0_b_pending <= 1'b1;
            end else if (m0_bvalid && m0_bready) begin
                m0_b_pending <= 1'b0;
            end

            if (m1_awvalid && m1_awready) m1_aw_seen <= 1'b1;
            if (m1_wvalid  && m1_wready)  m1_w_seen  <= 1'b1;
            if ((m1_aw_seen || (m1_awvalid && m1_awready)) &&
                (m1_w_seen  || (m1_wvalid  && m1_wready))) begin
                m1_aw_seen   <= 1'b0;
                m1_w_seen    <= 1'b0;
                m1_b_pending <= 1'b1;
            end else if (m1_bvalid && m1_bready) begin
                m1_b_pending <= 1'b0;
            end

            if (m0_arvalid && m0_arready) m0_r_pending <= 1'b1;
            else if (m0_rvalid && m0_rready) m0_r_pending <= 1'b0;

            if (m1_arvalid && m1_arready) m1_r_pending <= 1'b1;
            else if (m1_rvalid && m1_rready) m1_r_pending <= 1'b0;

            if (m0_b_pending && !m0_bvalid) m0_b_wait <= m0_b_wait + 1; else m0_b_wait <= 0;
            if (m0_r_pending && !m0_rvalid) m0_r_wait <= m0_r_wait + 1; else m0_r_wait <= 0;
            if (m1_b_pending && !m1_bvalid) m1_b_wait <= m1_b_wait + 1; else m1_b_wait <= 0;
            if (m1_r_pending && !m1_rvalid) m1_r_wait <= m1_r_wait + 1; else m1_r_wait <= 0;

            assume(m0_b_wait <= MAX_SLAVE_WAIT);
            assume(m0_r_wait <= MAX_SLAVE_WAIT);
            assume(m1_b_wait <= MAX_SLAVE_WAIT);
            assume(m1_r_wait <= MAX_SLAVE_WAIT);

            // Only allow downstream bvalid/rvalid when a request is actually pending
            if (!m0_b_pending) assume(!m0_bvalid);
            if (!m0_r_pending) assume(!m0_rvalid);
            if (!m1_b_pending) assume(!m1_bvalid);
            if (!m1_r_pending) assume(!m1_rvalid);

            // Bounded upstream master BREADY/RREADY wait
            if (s0_bvalid && !s0_bready) s0_b_stall <= s0_b_stall + 1; else s0_b_stall <= 0;
            if (s0_rvalid && !s0_rready) s0_r_stall <= s0_r_stall + 1; else s0_r_stall <= 0;
            if (s1_bvalid && !s1_bready) s1_b_stall <= s1_b_stall + 1; else s1_b_stall <= 0;
            if (s1_rvalid && !s1_rready) s1_r_stall <= s1_r_stall + 1; else s1_r_stall <= 0;

            assume(s0_b_stall <= MAX_SLAVE_WAIT);
            assume(s0_r_stall <= MAX_SLAVE_WAIT);
            assume(s1_b_stall <= MAX_SLAVE_WAIT);
            assume(s1_r_stall <= MAX_SLAVE_WAIT);

            // --- Black-box pending transaction tracking ---
            if (s0_bvalid && s0_bready) begin
                s0_aw_pend <= 1'b0;
                s0_w_pend  <= 1'b0;
            end else begin
                if (s0_awvalid && s0_awready) s0_aw_pend <= 1'b1;
                if (s0_wvalid  && s0_wready)  s0_w_pend  <= 1'b1;
            end

            if (s1_bvalid && s1_bready) begin
                s1_aw_pend <= 1'b0;
                s1_w_pend  <= 1'b0;
            end else begin
                if (s1_awvalid && s1_awready) s1_aw_pend <= 1'b1;
                if (s1_wvalid  && s1_wready)  s1_w_pend  <= 1'b1;
            end

            if (s0_rvalid && s0_rready)      s0_ar_pend <= 1'b0;
            else if (s0_arvalid && s0_arready) s0_ar_pend <= 1'b1;

            if (s1_rvalid && s1_rready)      s1_ar_pend <= 1'b0;
            else if (s1_arvalid && s1_arready) s1_ar_pend <= 1'b1;

            // --- Bounded liveness assertion (round-robin mode) ---
            if (arb_mode == 1'b0) begin
                if (s0_aw_pend && s0_w_pend && !(s0_bvalid && s0_bready))
                    s0_wr_lat <= s0_wr_lat + 1;
                else
                    s0_wr_lat <= 0;

                if (s1_aw_pend && s1_w_pend && !(s1_bvalid && s1_bready))
                    s1_wr_lat <= s1_wr_lat + 1;
                else
                    s1_wr_lat <= 0;

                if (s0_ar_pend && !(s0_rvalid && s0_rready))
                    s0_rd_lat <= s0_rd_lat + 1;
                else
                    s0_rd_lat <= 0;

                if (s1_ar_pend && !(s1_rvalid && s1_rready))
                    s1_rd_lat <= s1_rd_lat + 1;
                else
                    s1_rd_lat <= 0;

`ifndef FORMAL_INDUCT
                assert(s0_wr_lat <= 28);
                assert(s1_wr_lat <= 28);
                assert(s0_rd_lat <= 28);
                assert(s1_rd_lat <= 28);
`endif
            end else begin
                s0_wr_lat <= 0;
                s1_wr_lat <= 0;
                s0_rd_lat <= 0;
                s1_rd_lat <= 0;
            end

            // --- Cover points verifying reachability of key scenarios ---
            cover(rd_m0_grant != 2'b00 && wr_m1_grant != 2'b00); // Simultaneous M0 RD + M1 WR
            cover(stat_decerr_wr);
            cover(stat_decerr_rd);
            cover(stat_s0_wr_done && stat_s1_rd_done);
            cover(arb_mode && (wr_m0_grant == 2'b10));
        end
    end

endmodule : xbar_formal_tb
