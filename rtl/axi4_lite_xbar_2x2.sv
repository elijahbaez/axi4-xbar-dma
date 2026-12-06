//==============================================================================
// File: axi4_lite_xbar_2x2.sv
// Description: 2-Master x 2-Slave AMBA AXI4-Lite Crossbar Interconnect.
//              - S0_AXI: CPU/Host master port
//              - S1_AXI: Scatter-Gather DMA master port
//              - M0_AXI: BRAM target     (0x0000_0000 .. 0x0000_FFFF)
//              - M1_AXI: DMA CSR target  (0x4000_0000 .. 0x4000_0FFF)
//              - Unmapped addresses route to internal DECERR (2'b11) responder
//              - Independent Write (AW/W/B) and Read (AR/R) channels
//              - arb_mode = 0: Round-Robin per target (updates on B/R handshake)
//              - arb_mode = 1: Fixed Priority (S1 > S0)
//              - All valid/ready outputs are registered-state driven (no comb
//                ready-to-valid or valid-to-ready loops).
//==============================================================================
`timescale 1ns/1ps

module axi4_lite_xbar_2x2 #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32,
    parameter logic [ADDR_WIDTH-1:0] M0_BASE_ADDR = 32'h0000_0000,
    parameter logic [ADDR_WIDTH-1:0] M0_ADDR_MASK = 32'hFFFF_0000,
    parameter logic [ADDR_WIDTH-1:0] M1_BASE_ADDR = 32'h4000_0000,
    parameter logic [ADDR_WIDTH-1:0] M1_ADDR_MASK = 32'hFFFF_F000
) (
    input  logic                    aclk,
    input  logic                    aresetn,
    input  logic                    arb_mode, // 0 = Round-Robin, 1 = Fixed (S1 > S0)

    //--------------------------------------------------------------------------
    // Slave Port 0 (connects to Host/CPU Master)
    //--------------------------------------------------------------------------
    input  logic [ADDR_WIDTH-1:0]   s0_awaddr,
    input  logic [2:0]              s0_awprot,
    input  logic                    s0_awvalid,
    output logic                    s0_awready,
    input  logic [DATA_WIDTH-1:0]   s0_wdata,
    input  logic [DATA_WIDTH/8-1:0] s0_wstrb,
    input  logic                    s0_wvalid,
    output logic                    s0_wready,
    output logic [1:0]              s0_bresp,
    output logic                    s0_bvalid,
    input  logic                    s0_bready,
    input  logic [ADDR_WIDTH-1:0]   s0_araddr,
    input  logic [2:0]              s0_arprot,
    input  logic                    s0_arvalid,
    output logic                    s0_arready,
    output logic [DATA_WIDTH-1:0]   s0_rdata,
    output logic [1:0]              s0_rresp,
    output logic                    s0_rvalid,
    input  logic                    s0_rready,

    //--------------------------------------------------------------------------
    // Slave Port 1 (connects to DMA Master)
    //--------------------------------------------------------------------------
    input  logic [ADDR_WIDTH-1:0]   s1_awaddr,
    input  logic [2:0]              s1_awprot,
    input  logic                    s1_awvalid,
    output logic                    s1_awready,
    input  logic [DATA_WIDTH-1:0]   s1_wdata,
    input  logic [DATA_WIDTH/8-1:0] s1_wstrb,
    input  logic                    s1_wvalid,
    output logic                    s1_wready,
    output logic [1:0]              s1_bresp,
    output logic                    s1_bvalid,
    input  logic                    s1_bready,
    input  logic [ADDR_WIDTH-1:0]   s1_araddr,
    input  logic [2:0]              s1_arprot,
    input  logic                    s1_arvalid,
    output logic                    s1_arready,
    output logic [DATA_WIDTH-1:0]   s1_rdata,
    output logic [1:0]              s1_rresp,
    output logic                    s1_rvalid,
    input  logic                    s1_rready,

    //--------------------------------------------------------------------------
    // Master Port 0 (connects to BRAM Slave)
    //--------------------------------------------------------------------------
    output logic [ADDR_WIDTH-1:0]   m0_awaddr,
    output logic [2:0]              m0_awprot,
    output logic                    m0_awvalid,
    input  logic                    m0_awready,
    output logic [DATA_WIDTH-1:0]   m0_wdata,
    output logic [DATA_WIDTH/8-1:0] m0_wstrb,
    output logic                    m0_wvalid,
    input  logic                    m0_wready,
    input  logic [1:0]              m0_bresp,
    input  logic                    m0_bvalid,
    output logic                    m0_bready,
    output logic [ADDR_WIDTH-1:0]   m0_araddr,
    output logic [2:0]              m0_arprot,
    output logic                    m0_arvalid,
    input  logic                    m0_arready,
    input  logic [DATA_WIDTH-1:0]   m0_rdata,
    input  logic [1:0]              m0_rresp,
    input  logic                    m0_rvalid,
    output logic                    m0_rready,

    //--------------------------------------------------------------------------
    // Master Port 1 (connects to DMA CSR Slave)
    //--------------------------------------------------------------------------
    output logic [ADDR_WIDTH-1:0]   m1_awaddr,
    output logic [2:0]              m1_awprot,
    output logic                    m1_awvalid,
    input  logic                    m1_awready,
    output logic [DATA_WIDTH-1:0]   m1_wdata,
    output logic [DATA_WIDTH/8-1:0] m1_wstrb,
    output logic                    m1_wvalid,
    input  logic                    m1_wready,
    input  logic [1:0]              m1_bresp,
    input  logic                    m1_bvalid,
    output logic                    m1_bready,
    output logic [ADDR_WIDTH-1:0]   m1_araddr,
    output logic [2:0]              m1_arprot,
    output logic                    m1_arvalid,
    input  logic                    m1_arready,
    input  logic [DATA_WIDTH-1:0]   m1_rdata,
    input  logic [1:0]              m1_rresp,
    input  logic                    m1_rvalid,
    output logic                    m1_rready,

    //--------------------------------------------------------------------------
    // Observability / Telemetry Outputs (for SVA & Basys 3 HIL)
    //--------------------------------------------------------------------------
    output logic [1:0]              wr_m0_grant,
    output logic [1:0]              wr_m1_grant,
    output logic [1:0]              rd_m0_grant,
    output logic [1:0]              rd_m1_grant,
    output logic                    stat_s0_wr_done,
    output logic                    stat_s1_wr_done,
    output logic                    stat_s0_rd_done,
    output logic                    stat_s1_rd_done,
    output logic                    stat_decerr_wr,
    output logic                    stat_decerr_rd
);
    localparam int STRB_WIDTH = DATA_WIDTH / 8;

    localparam logic [1:0] TGT_M0     = 2'd0;
    localparam logic [1:0] TGT_M1     = 2'd1;
    localparam logic [1:0] TGT_DECERR = 2'd2;
    localparam logic [1:0] RESP_DECERR = 2'b11;

    // Write & Read per-target FSM states
    localparam logic [1:0] W_IDLE   = 2'd0;
    localparam logic [1:0] W_FWD    = 2'd1;
    localparam logic [1:0] W_WAIT_B = 2'd2;
    localparam logic [1:0] W_RESP   = 2'd3;

    localparam logic [1:0] R_IDLE   = 2'd0;
    localparam logic [1:0] R_FWD    = 2'd1;
    localparam logic [1:0] R_WAIT_R = 2'd2;
    localparam logic [1:0] R_RESP   = 2'd3;

    //--------------------------------------------------------------------------
    // Address Decoder
    //--------------------------------------------------------------------------
    function automatic logic [1:0] decode_addr(input logic [ADDR_WIDTH-1:0] addr);
        if ((addr & M0_ADDR_MASK) == M0_BASE_ADDR) begin
            decode_addr = TGT_M0;
        end else if ((addr & M1_ADDR_MASK) == M1_BASE_ADDR) begin
            decode_addr = TGT_M1;
        end else begin
            decode_addr = TGT_DECERR;
        end
    endfunction

    //--------------------------------------------------------------------------
    // Arbitration Helper
    //--------------------------------------------------------------------------
    function automatic logic pick_master(
        input logic       req0,
        input logic       req1,
        input logic       last_owner,
        input logic       fixed_prio
    );
        if (fixed_prio) begin
            pick_master = req1 ? 1'b1 : 1'b0;
        end else if (req0 && req1) begin
            pick_master = ~last_owner;
        end else begin
            pick_master = req1 ? 1'b1 : 1'b0;
        end
    endfunction

    //--------------------------------------------------------------------------
    // Per-Master Input Buffers (decouples AW/W arrival order and breaks loops)
    //--------------------------------------------------------------------------
    logic                  aw_buf_valid_q [0:1];
    logic [ADDR_WIDTH-1:0] aw_buf_addr_q  [0:1];
    logic [2:0]            aw_buf_prot_q  [0:1];
    logic [1:0]            aw_buf_tgt_q   [0:1];

    logic                  w_buf_valid_q  [0:1];
    logic [DATA_WIDTH-1:0] w_buf_data_q   [0:1];
    logic [STRB_WIDTH-1:0] w_buf_strb_q   [0:1];

    logic                  ar_buf_valid_q [0:1];
    logic [ADDR_WIDTH-1:0] ar_buf_addr_q  [0:1];
    logic [2:0]            ar_buf_prot_q  [0:1];
    logic [1:0]            ar_buf_tgt_q   [0:1];

    logic [1:0] w_done_master;
    logic [1:0] r_done_master;

    assign s0_awready = !aw_buf_valid_q[0];
    assign s1_awready = !aw_buf_valid_q[1];
    assign s0_wready  = !w_buf_valid_q[0];
    assign s1_wready  = !w_buf_valid_q[1];
    assign s0_arready = !ar_buf_valid_q[0];
    assign s1_arready = !ar_buf_valid_q[1];

    always_ff @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin
            aw_buf_valid_q[0] <= 1'b0;
            aw_buf_addr_q[0]  <= '0;
            aw_buf_prot_q[0]  <= '0;
            aw_buf_tgt_q[0]   <= TGT_M0;
            w_buf_valid_q[0]  <= 1'b0;
            w_buf_data_q[0]   <= '0;
            w_buf_strb_q[0]   <= '0;
            ar_buf_valid_q[0] <= 1'b0;
            ar_buf_addr_q[0]  <= '0;
            ar_buf_prot_q[0]  <= '0;
            ar_buf_tgt_q[0]   <= TGT_M0;

            aw_buf_valid_q[1] <= 1'b0;
            aw_buf_addr_q[1]  <= '0;
            aw_buf_prot_q[1]  <= '0;
            aw_buf_tgt_q[1]   <= TGT_M0;
            w_buf_valid_q[1]  <= 1'b0;
            w_buf_data_q[1]   <= '0;
            w_buf_strb_q[1]   <= '0;
            ar_buf_valid_q[1] <= 1'b0;
            ar_buf_addr_q[1]  <= '0;
            ar_buf_prot_q[1]  <= '0;
            ar_buf_tgt_q[1]   <= TGT_M0;
        end else begin
            // S0 AW capture / release
            if (w_done_master[0]) begin
                aw_buf_valid_q[0] <= 1'b0;
            end else if (s0_awvalid && s0_awready) begin
                aw_buf_valid_q[0] <= 1'b1;
                aw_buf_addr_q[0]  <= s0_awaddr;
                aw_buf_prot_q[0]  <= s0_awprot;
                aw_buf_tgt_q[0]   <= decode_addr(s0_awaddr);
            end

            // S0 W capture / release
            if (w_done_master[0]) begin
                w_buf_valid_q[0] <= 1'b0;
            end else if (s0_wvalid && s0_wready) begin
                w_buf_valid_q[0] <= 1'b1;
                w_buf_data_q[0]  <= s0_wdata;
                w_buf_strb_q[0]  <= s0_wstrb;
            end

            // S0 AR capture / release
            if (r_done_master[0]) begin
                ar_buf_valid_q[0] <= 1'b0;
            end else if (s0_arvalid && s0_arready) begin
                ar_buf_valid_q[0] <= 1'b1;
                ar_buf_addr_q[0]  <= s0_araddr;
                ar_buf_prot_q[0]  <= s0_arprot;
                ar_buf_tgt_q[0]   <= decode_addr(s0_araddr);
            end

            // S1 AW capture / release
            if (w_done_master[1]) begin
                aw_buf_valid_q[1] <= 1'b0;
            end else if (s1_awvalid && s1_awready) begin
                aw_buf_valid_q[1] <= 1'b1;
                aw_buf_addr_q[1]  <= s1_awaddr;
                aw_buf_prot_q[1]  <= s1_awprot;
                aw_buf_tgt_q[1]   <= decode_addr(s1_awaddr);
            end

            // S1 W capture / release
            if (w_done_master[1]) begin
                w_buf_valid_q[1] <= 1'b0;
            end else if (s1_wvalid && s1_wready) begin
                w_buf_valid_q[1] <= 1'b1;
                w_buf_data_q[1]  <= s1_wdata;
                w_buf_strb_q[1]  <= s1_wstrb;
            end

            // S1 AR capture / release
            if (r_done_master[1]) begin
                ar_buf_valid_q[1] <= 1'b0;
            end else if (s1_arvalid && s1_arready) begin
                ar_buf_valid_q[1] <= 1'b1;
                ar_buf_addr_q[1]  <= s1_araddr;
                ar_buf_prot_q[1]  <= s1_arprot;
                ar_buf_tgt_q[1]   <= decode_addr(s1_araddr);
            end
        end
    end

    //--------------------------------------------------------------------------
    // Per-Target Write Channel State (t = 0: M0, t = 1: M1, t = 2: DECERR)
    //--------------------------------------------------------------------------
    logic [1:0] w_state_q   [0:2];
    logic       w_owner_q   [0:2];
    logic       w_rr_last_q [0:2];
    logic       w_aw_sent_q [0:2];
    logic       w_w_sent_q  [0:2];
    logic [1:0] w_bresp_q   [0:2];

    logic [1:0] w_req_tgt [0:2];
    assign w_req_tgt[0][0] = aw_buf_valid_q[0] && w_buf_valid_q[0] && (aw_buf_tgt_q[0] == TGT_M0);
    assign w_req_tgt[0][1] = aw_buf_valid_q[1] && w_buf_valid_q[1] && (aw_buf_tgt_q[1] == TGT_M0);
    assign w_req_tgt[1][0] = aw_buf_valid_q[0] && w_buf_valid_q[0] && (aw_buf_tgt_q[0] == TGT_M1);
    assign w_req_tgt[1][1] = aw_buf_valid_q[1] && w_buf_valid_q[1] && (aw_buf_tgt_q[1] == TGT_M1);
    assign w_req_tgt[2][0] = aw_buf_valid_q[0] && w_buf_valid_q[0] && (aw_buf_tgt_q[0] == TGT_DECERR);
    assign w_req_tgt[2][1] = aw_buf_valid_q[1] && w_buf_valid_q[1] && (aw_buf_tgt_q[1] == TGT_DECERR);

    // Target-side master handshake wiring (write)
    logic [2:0]            tgt_m_awvalid;
    logic [2:0]            tgt_m_awready;
    logic [2:0]            tgt_m_wvalid;
    logic [2:0]            tgt_m_wready;
    logic [2:0]            tgt_m_bvalid;
    logic [2:0]            tgt_m_bready;
    logic [1:0]            tgt_m_bresp [0:2];

    assign tgt_m_awready[0] = m0_awready;
    assign tgt_m_wready[0]  = m0_wready;
    assign tgt_m_bvalid[0]  = m0_bvalid;
    assign tgt_m_bresp[0]   = m0_bresp;

    assign tgt_m_awready[1] = m1_awready;
    assign tgt_m_wready[1]  = m1_wready;
    assign tgt_m_bvalid[1]  = m1_bvalid;
    assign tgt_m_bresp[1]   = m1_bresp;

    assign tgt_m_awready[2] = 1'b0;
    assign tgt_m_wready[2]  = 1'b0;
    assign tgt_m_bvalid[2]  = 1'b0;
    assign tgt_m_bresp[2]   = RESP_DECERR;

    logic [2:0] w_resp_hs;
    always_comb begin
        for (int t = 0; t < 3; t++) begin
            tgt_m_awvalid[t] = (w_state_q[t] == W_FWD) && !w_aw_sent_q[t];
            tgt_m_wvalid[t]  = (w_state_q[t] == W_FWD) && !w_w_sent_q[t];
            tgt_m_bready[t]  = (w_state_q[t] == W_WAIT_B);
            w_resp_hs[t]     = (w_state_q[t] == W_RESP) &&
                               (w_owner_q[t] ? s1_bready : s0_bready);
        end
    end

    // Drive M0 & M1 Write Outputs
    assign m0_awvalid = tgt_m_awvalid[0];
    assign m0_awaddr  = (w_state_q[0] == W_FWD) ? aw_buf_addr_q[w_owner_q[0]] : '0;
    assign m0_awprot  = (w_state_q[0] == W_FWD) ? aw_buf_prot_q[w_owner_q[0]] : '0;
    assign m0_wvalid  = tgt_m_wvalid[0];
    assign m0_wdata   = (w_state_q[0] == W_FWD) ? w_buf_data_q[w_owner_q[0]]  : '0;
    assign m0_wstrb   = (w_state_q[0] == W_FWD) ? w_buf_strb_q[w_owner_q[0]]  : '0;
    assign m0_bready  = tgt_m_bready[0];

    assign m1_awvalid = tgt_m_awvalid[1];
    assign m1_awaddr  = (w_state_q[1] == W_FWD) ? aw_buf_addr_q[w_owner_q[1]] : '0;
    assign m1_awprot  = (w_state_q[1] == W_FWD) ? aw_buf_prot_q[w_owner_q[1]] : '0;
    assign m1_wvalid  = tgt_m_wvalid[1];
    assign m1_wdata   = (w_state_q[1] == W_FWD) ? w_buf_data_q[w_owner_q[1]]  : '0;
    assign m1_wstrb   = (w_state_q[1] == W_FWD) ? w_buf_strb_q[w_owner_q[1]]  : '0;
    assign m1_bready  = tgt_m_bready[1];

    // Write FSM per target
    genvar gw;
    generate
        for (gw = 0; gw < 3; gw++) begin : gen_wr_target
            logic aw_done_now;
            logic w_done_now;
            assign aw_done_now = w_aw_sent_q[gw] || (tgt_m_awvalid[gw] && tgt_m_awready[gw]);
            assign w_done_now  = w_w_sent_q[gw]  || (tgt_m_wvalid[gw]  && tgt_m_wready[gw]);

            always_ff @(posedge aclk or negedge aresetn) begin
                if (!aresetn) begin
                    w_state_q[gw]   <= W_IDLE;
                    w_owner_q[gw]   <= 1'b0;
                    w_rr_last_q[gw] <= 1'b1; // S0 wins first tie after reset
                    w_aw_sent_q[gw] <= 1'b0;
                    w_w_sent_q[gw]  <= 1'b0;
                    w_bresp_q[gw]   <= 2'b00;
                end else begin
                    case (w_state_q[gw])
                        W_IDLE: begin
                            if (w_req_tgt[gw] != 2'b00) begin
                                w_owner_q[gw]   <= pick_master(
                                    w_req_tgt[gw][0],
                                    w_req_tgt[gw][1],
                                    w_rr_last_q[gw],
                                    arb_mode
                                );
                                w_aw_sent_q[gw] <= 1'b0;
                                w_w_sent_q[gw]  <= 1'b0;
                                if (gw == 2) begin
                                    w_bresp_q[gw] <= RESP_DECERR;
                                    w_state_q[gw] <= W_RESP;
                                end else begin
                                    w_state_q[gw] <= W_FWD;
                                end
                            end
                        end

                        W_FWD: begin
                            if (tgt_m_awvalid[gw] && tgt_m_awready[gw]) begin
                                w_aw_sent_q[gw] <= 1'b1;
                            end
                            if (tgt_m_wvalid[gw] && tgt_m_wready[gw]) begin
                                w_w_sent_q[gw] <= 1'b1;
                            end
                            if (aw_done_now && w_done_now) begin
                                w_state_q[gw] <= W_WAIT_B;
                            end
                        end

                        W_WAIT_B: begin
                            if (tgt_m_bvalid[gw] && tgt_m_bready[gw]) begin
                                w_bresp_q[gw] <= tgt_m_bresp[gw];
                                w_state_q[gw] <= W_RESP;
                            end
                        end

                        W_RESP: begin
                            if (w_resp_hs[gw]) begin
                                // Priority updates strictly upon completed B handshake
                                w_rr_last_q[gw] <= w_owner_q[gw];
                                w_aw_sent_q[gw] <= 1'b0;
                                w_w_sent_q[gw]  <= 1'b0;
                                w_state_q[gw]   <= W_IDLE;
                            end
                        end

                        default: w_state_q[gw] <= W_IDLE;
                    endcase
                end
            end
        end
    endgenerate

    // Multiplex B channel back to S0 and S1 (mutually exclusive by construction)
    always_comb begin
        s0_bvalid        = 1'b0;
        s0_bresp         = 2'b00;
        s1_bvalid        = 1'b0;
        s1_bresp         = 2'b00;
        w_done_master    = 2'b00;
        stat_s0_wr_done  = 1'b0;
        stat_s1_wr_done  = 1'b0;
        stat_decerr_wr   = 1'b0;

        for (int t = 0; t < 3; t++) begin
            if (w_state_q[t] == W_RESP) begin
                if (w_owner_q[t] == 1'b0) begin
                    s0_bvalid = 1'b1;
                    s0_bresp  = w_bresp_q[t];
                    if (s0_bready) begin
                        w_done_master[0] = 1'b1;
                        stat_s0_wr_done  = 1'b1;
                        if (t == 2) stat_decerr_wr = 1'b1;
                    end
                end else begin
                    s1_bvalid = 1'b1;
                    s1_bresp  = w_bresp_q[t];
                    if (s1_bready) begin
                        w_done_master[1] = 1'b1;
                        stat_s1_wr_done  = 1'b1;
                        if (t == 2) stat_decerr_wr = 1'b1;
                    end
                end
            end
        end
    end

    //--------------------------------------------------------------------------
    // Per-Target Read Channel State (t = 0: M0, t = 1: M1, t = 2: DECERR)
    //--------------------------------------------------------------------------
    logic [1:0]            r_state_q   [0:2];
    logic                  r_owner_q   [0:2];
    logic                  r_rr_last_q [0:2];
    logic [DATA_WIDTH-1:0] r_data_q    [0:2];
    logic [1:0]            r_resp_q    [0:2];

    logic [1:0] r_req_tgt [0:2];
    assign r_req_tgt[0][0] = ar_buf_valid_q[0] && (ar_buf_tgt_q[0] == TGT_M0);
    assign r_req_tgt[0][1] = ar_buf_valid_q[1] && (ar_buf_tgt_q[1] == TGT_M0);
    assign r_req_tgt[1][0] = ar_buf_valid_q[0] && (ar_buf_tgt_q[0] == TGT_M1);
    assign r_req_tgt[1][1] = ar_buf_valid_q[1] && (ar_buf_tgt_q[1] == TGT_M1);
    assign r_req_tgt[2][0] = ar_buf_valid_q[0] && (ar_buf_tgt_q[0] == TGT_DECERR);
    assign r_req_tgt[2][1] = ar_buf_valid_q[1] && (ar_buf_tgt_q[1] == TGT_DECERR);

    logic [2:0]            tgt_m_arvalid;
    logic [2:0]            tgt_m_arready;
    logic [2:0]            tgt_m_rvalid;
    logic [2:0]            tgt_m_rready;
    logic [DATA_WIDTH-1:0] tgt_m_rdata [0:2];
    logic [1:0]            tgt_m_rresp [0:2];

    assign tgt_m_arready[0] = m0_arready;
    assign tgt_m_rvalid[0]  = m0_rvalid;
    assign tgt_m_rdata[0]   = m0_rdata;
    assign tgt_m_rresp[0]   = m0_rresp;

    assign tgt_m_arready[1] = m1_arready;
    assign tgt_m_rvalid[1]  = m1_rvalid;
    assign tgt_m_rdata[1]   = m1_rdata;
    assign tgt_m_rresp[1]   = m1_rresp;

    assign tgt_m_arready[2] = 1'b0;
    assign tgt_m_rvalid[2]  = 1'b0;
    assign tgt_m_rdata[2]   = '0;
    assign tgt_m_rresp[2]   = RESP_DECERR;

    logic [2:0] r_resp_hs;
    always_comb begin
        for (int t = 0; t < 3; t++) begin
            tgt_m_arvalid[t] = (r_state_q[t] == R_FWD);
            tgt_m_rready[t]  = (r_state_q[t] == R_WAIT_R);
            r_resp_hs[t]     = (r_state_q[t] == R_RESP) &&
                               (r_owner_q[t] ? s1_rready : s0_rready);
        end
    end

    // Drive M0 & M1 Read Outputs
    assign m0_arvalid = tgt_m_arvalid[0];
    assign m0_araddr  = (r_state_q[0] == R_FWD) ? ar_buf_addr_q[r_owner_q[0]] : '0;
    assign m0_arprot  = (r_state_q[0] == R_FWD) ? ar_buf_prot_q[r_owner_q[0]] : '0;
    assign m0_rready  = tgt_m_rready[0];

    assign m1_arvalid = tgt_m_arvalid[1];
    assign m1_araddr  = (r_state_q[1] == R_FWD) ? ar_buf_addr_q[r_owner_q[1]] : '0;
    assign m1_arprot  = (r_state_q[1] == R_FWD) ? ar_buf_prot_q[r_owner_q[1]] : '0;
    assign m1_rready  = tgt_m_rready[1];

    // Read FSM per target
    genvar gr;
    generate
        for (gr = 0; gr < 3; gr++) begin : gen_rd_target
            always_ff @(posedge aclk or negedge aresetn) begin
                if (!aresetn) begin
                    r_state_q[gr]   <= R_IDLE;
                    r_owner_q[gr]   <= 1'b0;
                    r_rr_last_q[gr] <= 1'b1; // S0 wins first tie after reset
                    r_data_q[gr]    <= '0;
                    r_resp_q[gr]    <= 2'b00;
                end else begin
                    case (r_state_q[gr])
                        R_IDLE: begin
                            if (r_req_tgt[gr] != 2'b00) begin
                                r_owner_q[gr] <= pick_master(
                                    r_req_tgt[gr][0],
                                    r_req_tgt[gr][1],
                                    r_rr_last_q[gr],
                                    arb_mode
                                );
                                if (gr == 2) begin
                                    r_data_q[gr]  <= 32'hDEAD_BEEF;
                                    r_resp_q[gr]  <= RESP_DECERR;
                                    r_state_q[gr] <= R_RESP;
                                end else begin
                                    r_state_q[gr] <= R_FWD;
                                end
                            end
                        end

                        R_FWD: begin
                            if (tgt_m_arvalid[gr] && tgt_m_arready[gr]) begin
                                r_state_q[gr] <= R_WAIT_R;
                            end
                        end

                        R_WAIT_R: begin
                            if (tgt_m_rvalid[gr] && tgt_m_rready[gr]) begin
                                r_data_q[gr]  <= tgt_m_rdata[gr];
                                r_resp_q[gr]  <= tgt_m_rresp[gr];
                                r_state_q[gr] <= R_RESP;
                            end
                        end

                        R_RESP: begin
                            if (r_resp_hs[gr]) begin
                                // Priority updates strictly upon completed R handshake
                                r_rr_last_q[gr] <= r_owner_q[gr];
                                r_state_q[gr]   <= R_IDLE;
                            end
                        end

                        default: r_state_q[gr] <= R_IDLE;
                    endcase
                end
            end
        end
    endgenerate

    // Multiplex R channel back to S0 and S1 (mutually exclusive by construction)
    always_comb begin
        s0_rvalid        = 1'b0;
        s0_rdata         = '0;
        s0_rresp         = 2'b00;
        s1_rvalid        = 1'b0;
        s1_rdata         = '0;
        s1_rresp         = 2'b00;
        r_done_master    = 2'b00;
        stat_s0_rd_done  = 1'b0;
        stat_s1_rd_done  = 1'b0;
        stat_decerr_rd   = 1'b0;

        for (int t = 0; t < 3; t++) begin
            if (r_state_q[t] == R_RESP) begin
                if (r_owner_q[t] == 1'b0) begin
                    s0_rvalid = 1'b1;
                    s0_rdata  = r_data_q[t];
                    s0_rresp  = r_resp_q[t];
                    if (s0_rready) begin
                        r_done_master[0] = 1'b1;
                        stat_s0_rd_done  = 1'b1;
                        if (t == 2) stat_decerr_rd = 1'b1;
                    end
                end else begin
                    s1_rvalid = 1'b1;
                    s1_rdata  = r_data_q[t];
                    s1_rresp  = r_resp_q[t];
                    if (s1_rready) begin
                        r_done_master[1] = 1'b1;
                        stat_s1_rd_done  = 1'b1;
                        if (t == 2) stat_decerr_rd = 1'b1;
                    end
                end
            end
        end
    end

    //--------------------------------------------------------------------------
    // One-Hot Grant Observability Outputs
    //--------------------------------------------------------------------------
    assign wr_m0_grant = (w_state_q[0] == W_IDLE) ? 2'b00 : (w_owner_q[0] ? 2'b10 : 2'b01);
    assign wr_m1_grant = (w_state_q[1] == W_IDLE) ? 2'b00 : (w_owner_q[1] ? 2'b10 : 2'b01);
    assign rd_m0_grant = (r_state_q[0] == R_IDLE) ? 2'b00 : (r_owner_q[0] ? 2'b10 : 2'b01);
    assign rd_m1_grant = (r_state_q[1] == R_IDLE) ? 2'b00 : (r_owner_q[1] ? 2'b10 : 2'b01);

`ifdef FORMAL
    //--------------------------------------------------------------------------
    // Inductive Invariants (asserted, never assumed — verified from reset by
    // BMC/basecase and used by k-induction to prove unbounded safety)
    //--------------------------------------------------------------------------
    always @(posedge aclk) begin
        if (aresetn) begin
            // Buffer decoded target always matches buffered address
            if (aw_buf_valid_q[0]) assert(aw_buf_tgt_q[0] == decode_addr(aw_buf_addr_q[0]));
            if (aw_buf_valid_q[1]) assert(aw_buf_tgt_q[1] == decode_addr(aw_buf_addr_q[1]));
            if (ar_buf_valid_q[0]) assert(ar_buf_tgt_q[0] == decode_addr(ar_buf_addr_q[0]));
            if (ar_buf_valid_q[1]) assert(ar_buf_tgt_q[1] == decode_addr(ar_buf_addr_q[1]));

            // Active target owns a valid master requesting that exact target
            for (int t = 0; t < 3; t++) begin
                if (w_state_q[t] != W_IDLE) begin
                    assert(aw_buf_valid_q[w_owner_q[t]]);
                    assert(w_buf_valid_q[w_owner_q[t]]);
                    assert(aw_buf_tgt_q[w_owner_q[t]] == t[1:0]);
                end
                if (r_state_q[t] != R_IDLE) begin
                    assert(ar_buf_valid_q[r_owner_q[t]]);
                    assert(ar_buf_tgt_q[r_owner_q[t]] == t[1:0]);
                end
            end

            // No two targets simultaneously own the same master
            assert(!((w_state_q[0] != W_IDLE) && (w_state_q[1] != W_IDLE) && (w_owner_q[0] == w_owner_q[1])));
            assert(!((w_state_q[0] != W_IDLE) && (w_state_q[2] != W_IDLE) && (w_owner_q[0] == w_owner_q[2])));
            assert(!((w_state_q[1] != W_IDLE) && (w_state_q[2] != W_IDLE) && (w_owner_q[1] == w_owner_q[2])));

            assert(!((r_state_q[0] != R_IDLE) && (r_state_q[1] != R_IDLE) && (r_owner_q[0] == r_owner_q[1])));
            assert(!((r_state_q[0] != R_IDLE) && (r_state_q[2] != R_IDLE) && (r_owner_q[0] == r_owner_q[2])));
            assert(!((r_state_q[1] != R_IDLE) && (r_state_q[2] != R_IDLE) && (r_owner_q[1] == r_owner_q[2])));

            // DECERR target only occupies IDLE or RESP with DECERR code
            assert((w_state_q[2] == W_IDLE) || (w_state_q[2] == W_RESP));
            if (w_state_q[2] == W_RESP) assert(w_bresp_q[2] == RESP_DECERR);
            assert((r_state_q[2] == R_IDLE) || (r_state_q[2] == R_RESP));
            if (r_state_q[2] == R_RESP) assert(r_resp_q[2] == RESP_DECERR);
        end
    end
`endif

endmodule : axi4_lite_xbar_2x2
