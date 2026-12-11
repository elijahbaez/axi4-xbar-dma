//==============================================================================
// File: axi_sg_dma.sv
// Description: Scatter-Gather DMA Engine (AXI4-Stream -> AXI4-Lite Memory-Mapped)
//              - CSR Slave Port (M1: 0x4000_0000 .. 0x4000_0FFF)
//              - Master Port    (S1: fetches linked-list BDs & writes payloads)
//              - Stream Slave   (connected to async_axis_fifo read port)
//
// Descriptor Format (16 bytes, 4 x 32-bit words, 16-byte aligned in BRAM):
//   +0x00: next_desc_addr  (0x0000_0000 terminates chain)
//   +0x04: dst_addr        (destination byte address in BRAM)
//   +0x08: byte_len        (transfer byte length; ceil(byte_len/4) 32-bit beats)
//   +0x0C: ctrl_flags      [0]=VALID, [1]=LAST, [16]=DONE (WB), [17]=ERR (WB)
//
// CSR Register Map (offset from M1 base 0x4000_0000):
//   0x00 CTRL          [0]=START(W1P), [1]=IRQ_EN(RW), [2]=SOFT_RST(W1P)
//   0x04 STATUS        [0]=BUSY(RO), [1]=DONE(W1C), [2]=ERR(W1C), [3]=IRQ(RO)
//   0x08 CUR_DESC_ADDR (RW) Current/first Buffer Descriptor byte address
//   0x0C WORDS_WRITTEN (RO) Total payload words written in current/last run
//   0x10 DESC_DONE_CNT (RO) Completed descriptor count in current/last run
//   0x14 LAST_RESP     (RO) [1:0] last AXI response observed
//   0x18 VERSION       (RO) 32'h0001_0000
//==============================================================================
`timescale 1ns/1ps

module axi_sg_dma #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32
) (
    input  logic                    aclk,
    input  logic                    aresetn,

    // AXI4-Lite Slave CSR Interface (connects to Crossbar M1_AXI)
    input  logic [ADDR_WIDTH-1:0]   s_axil_awaddr,
    input  logic [2:0]              s_axil_awprot,
    input  logic                    s_axil_awvalid,
    output logic                    s_axil_awready,
    input  logic [DATA_WIDTH-1:0]   s_axil_wdata,
    input  logic [DATA_WIDTH/8-1:0] s_axil_wstrb,
    input  logic                    s_axil_wvalid,
    output logic                    s_axil_wready,
    output logic [1:0]              s_axil_bresp,
    output logic                    s_axil_bvalid,
    input  logic                    s_axil_bready,
    input  logic [ADDR_WIDTH-1:0]   s_axil_araddr,
    input  logic [2:0]              s_axil_arprot,
    input  logic                    s_axil_arvalid,
    output logic                    s_axil_arready,
    output logic [DATA_WIDTH-1:0]   s_axil_rdata,
    output logic [1:0]              s_axil_rresp,
    output logic                    s_axil_rvalid,
    input  logic                    s_axil_rready,

    // AXI4-Lite Master Interface (connects to Crossbar S1_AXI)
    output logic [ADDR_WIDTH-1:0]   m_axil_awaddr,
    output logic [2:0]              m_axil_awprot,
    output logic                    m_axil_awvalid,
    input  logic                    m_axil_awready,
    output logic [DATA_WIDTH-1:0]   m_axil_wdata,
    output logic [DATA_WIDTH/8-1:0] m_axil_wstrb,
    output logic                    m_axil_wvalid,
    input  logic                    m_axil_wready,
    input  logic [1:0]              m_axil_bresp,
    input  logic                    m_axil_bvalid,
    output logic                    m_axil_bready,
    output logic [ADDR_WIDTH-1:0]   m_axil_araddr,
    output logic [2:0]              m_axil_arprot,
    output logic                    m_axil_arvalid,
    input  logic                    m_axil_arready,
    input  logic [DATA_WIDTH-1:0]   m_axil_rdata,
    input  logic [1:0]              m_axil_rresp,
    input  logic                    m_axil_rvalid,
    output logic                    m_axil_rready,

    // AXI4-Stream Slave Interface (from async_axis_fifo read port)
    input  logic [DATA_WIDTH-1:0]   s_axis_tdata,
    input  logic [DATA_WIDTH/8-1:0] s_axis_tkeep,
    input  logic                    s_axis_tlast,
    input  logic                    s_axis_tvalid,
    output logic                    s_axis_tready,

    // Interrupt & Telemetry Outputs
    output logic                    dma_irq,
    output logic                    dma_busy,
    output logic                    dma_err,
    output logic [31:0]             dma_words_written,
    output logic [31:0]             dma_desc_done_cnt
);
    localparam int STRB_WIDTH = DATA_WIDTH / 8;

    localparam logic [1:0]  RESP_OKAY   = 2'b00;
    localparam logic [1:0]  RESP_SLVERR = 2'b10;
    localparam logic [31:0] DMA_VERSION = 32'h0001_0000;

    // CSR Offsets (word-aligned offset [7:0])
    localparam logic [7:0] REG_CTRL          = 8'h00;
    localparam logic [7:0] REG_STATUS        = 8'h04;
    localparam logic [7:0] REG_CUR_DESC_ADDR = 8'h08;
    localparam logic [7:0] REG_WORDS_WRITTEN = 8'h0C;
    localparam logic [7:0] REG_DESC_DONE_CNT = 8'h10;
    localparam logic [7:0] REG_LAST_RESP     = 8'h14;
    localparam logic [7:0] REG_VERSION       = 8'h18;

    // DMA Engine FSM States
    typedef enum logic [3:0] {
        ST_IDLE           = 4'd0,
        ST_FETCH_AR       = 4'd1,
        ST_FETCH_R        = 4'd2,
        ST_CHECK_DESC     = 4'd3,
        ST_WAIT_AXIS      = 4'd4,
        ST_WR_PAYLOAD     = 4'd5,
        ST_WAIT_PAYLOAD_B = 4'd6,
        ST_WB_CTRL        = 4'd7,
        ST_WAIT_WB_B      = 4'd8,
        ST_NEXT_DESC      = 4'd9
    } dma_state_t;

    dma_state_t state_q;

    // CSR registers
    logic        irq_en_q;
    logic        done_flag_q;
    logic        err_flag_q;
    logic [31:0] cur_desc_addr_q;
    logic [31:0] words_written_q;
    logic [31:0] desc_done_cnt_q;
    logic [1:0]  last_resp_q;

    // Descriptor working registers
    logic [1:0]  fetch_idx_q;
    logic [31:0] next_desc_q;
    logic [31:0] cur_dst_q;
    logic [31:0] byte_len_q;
    logic [31:0] ctrl_flags_q;
    logic [31:0] words_rem_q;
    logic        desc_err_q;

    // Stream beat capture
    logic [DATA_WIDTH-1:0] axis_data_q;
    logic [STRB_WIDTH-1:0] axis_keep_q;
    logic                  axis_tlast_q;

    // Master AXI write handshake tracking
    logic m_aw_sent_q;
    logic m_w_sent_q;

    // CSR Slave Interface state
    logic                  csr_aw_valid_q;
    logic [ADDR_WIDTH-1:0] csr_aw_addr_q;
    logic                  csr_w_valid_q;
    logic [DATA_WIDTH-1:0] csr_w_data_q;
    logic [STRB_WIDTH-1:0] csr_w_strb_q;
    logic                  csr_b_valid_q;
    logic [1:0]            csr_b_resp_q;

    logic                  csr_ar_valid_q;
    logic [ADDR_WIDTH-1:0] csr_ar_addr_q;
    logic                  csr_r_valid_q;
    logic [DATA_WIDTH-1:0] csr_r_data_q;
    logic [1:0]            csr_r_resp_q;

    // Unused sideband/upper-address/replaced-status bits lint suppression
    logic _unused_bits;
    assign _unused_bits = ^{s_axil_awprot, s_axil_arprot,
                            ctrl_flags_q[17:16],
                            csr_aw_addr_q[ADDR_WIDTH-1:8],
                            csr_ar_addr_q[ADDR_WIDTH-1:8]};

    // Status & Telemetry outputs
    assign dma_busy          = (state_q != ST_IDLE);
    assign dma_err           = err_flag_q;
    assign dma_irq           = (done_flag_q || err_flag_q) && irq_en_q;
    assign dma_words_written = words_written_q;
    assign dma_desc_done_cnt = desc_done_cnt_q;

    // CSR Slave AXI4-Lite wiring
    assign s_axil_awready = !csr_aw_valid_q && !csr_b_valid_q;
    assign s_axil_wready  = !csr_w_valid_q  && !csr_b_valid_q;
    assign s_axil_bvalid  = csr_b_valid_q;
    assign s_axil_bresp   = csr_b_resp_q;

    assign s_axil_arready = !csr_ar_valid_q && !csr_r_valid_q;
    assign s_axil_rvalid  = csr_r_valid_q;
    assign s_axil_rdata   = csr_r_data_q;
    assign s_axil_rresp   = csr_r_resp_q;

    logic csr_wr_fire;
    logic csr_rd_fire;
    assign csr_wr_fire = csr_aw_valid_q && csr_w_valid_q && !csr_b_valid_q;
    assign csr_rd_fire = csr_ar_valid_q && !csr_r_valid_q;

    // One-cycle pulses from CSR writes
    logic cmd_start;
    logic cmd_soft_rst;
    logic w1c_done;
    logic w1c_err;

    assign cmd_start    = csr_wr_fire && (csr_aw_addr_q[7:0] == REG_CTRL)   &&
                          csr_w_strb_q[0] && csr_w_data_q[0];
    assign cmd_soft_rst = csr_wr_fire && (csr_aw_addr_q[7:0] == REG_CTRL)   &&
                          csr_w_strb_q[0] && csr_w_data_q[2];
    assign w1c_done     = csr_wr_fire && (csr_aw_addr_q[7:0] == REG_STATUS) &&
                          csr_w_strb_q[0] && csr_w_data_q[1];
    assign w1c_err      = csr_wr_fire && (csr_aw_addr_q[7:0] == REG_STATUS) &&
                          csr_w_strb_q[0] && csr_w_data_q[2];

    // CSR Slave Handshake Registers (B and R channels)
    always_ff @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin
            csr_aw_valid_q <= 1'b0;
            csr_aw_addr_q  <= '0;
            csr_w_valid_q  <= 1'b0;
            csr_w_data_q   <= '0;
            csr_w_strb_q   <= '0;
            csr_b_valid_q  <= 1'b0;
            csr_b_resp_q   <= RESP_OKAY;
            csr_ar_valid_q <= 1'b0;
            csr_ar_addr_q  <= '0;
            csr_r_valid_q  <= 1'b0;
            csr_r_data_q   <= '0;
            csr_r_resp_q   <= RESP_OKAY;
        end else begin
            if (s_axil_awvalid && s_axil_awready) begin
                csr_aw_valid_q <= 1'b1;
                csr_aw_addr_q  <= s_axil_awaddr;
            end
            if (s_axil_wvalid && s_axil_wready) begin
                csr_w_valid_q <= 1'b1;
                csr_w_data_q  <= s_axil_wdata;
                csr_w_strb_q  <= s_axil_wstrb;
            end

            if (csr_b_valid_q && s_axil_bready) begin
                csr_b_valid_q <= 1'b0;
            end else if (csr_wr_fire) begin
                csr_aw_valid_q <= 1'b0;
                csr_w_valid_q  <= 1'b0;
                csr_b_valid_q  <= 1'b1;
                case (csr_aw_addr_q[7:0])
                    REG_CTRL,
                    REG_STATUS,
                    REG_CUR_DESC_ADDR: csr_b_resp_q <= RESP_OKAY;
                    default:           csr_b_resp_q <= RESP_SLVERR;
                endcase
            end

            if (s_axil_arvalid && s_axil_arready) begin
                csr_ar_valid_q <= 1'b1;
                csr_ar_addr_q  <= s_axil_araddr;
            end

            if (csr_r_valid_q && s_axil_rready) begin
                csr_r_valid_q <= 1'b0;
            end else if (csr_rd_fire) begin
                csr_ar_valid_q <= 1'b0;
                csr_r_valid_q  <= 1'b1;
                csr_r_resp_q   <= RESP_OKAY;
                case (csr_ar_addr_q[7:0])
                    REG_CTRL:          csr_r_data_q <= {30'd0, irq_en_q, 1'b0};
                    REG_STATUS:        csr_r_data_q <= {28'd0, dma_irq, err_flag_q, done_flag_q, dma_busy};
                    REG_CUR_DESC_ADDR: csr_r_data_q <= cur_desc_addr_q;
                    REG_WORDS_WRITTEN: csr_r_data_q <= words_written_q;
                    REG_DESC_DONE_CNT: csr_r_data_q <= desc_done_cnt_q;
                    REG_LAST_RESP:     csr_r_data_q <= {30'd0, last_resp_q};
                    REG_VERSION:       csr_r_data_q <= DMA_VERSION;
                    default: begin
                        csr_r_data_q <= '0;
                        csr_r_resp_q <= RESP_SLVERR;
                    end
                endcase
            end
        end
    end

    //--------------------------------------------------------------------------
    // Master AXI4-Lite & Stream Outputs (strictly state-qualified)
    //--------------------------------------------------------------------------
    logic m_aw_done_now;
    logic m_w_done_now;
    assign m_aw_done_now = m_aw_sent_q || (m_axil_awvalid && m_axil_awready);
    assign m_w_done_now  = m_w_sent_q  || (m_axil_wvalid  && m_axil_wready);

    // Master Write Address / Data / Response
    assign m_axil_awprot  = 3'b000;
    assign m_axil_awvalid = ((state_q == ST_WR_PAYLOAD) || (state_q == ST_WB_CTRL)) && !m_aw_sent_q;
    assign m_axil_awaddr  = (state_q == ST_WR_PAYLOAD) ? cur_dst_q :
                            (state_q == ST_WB_CTRL)    ? (cur_desc_addr_q + 32'h0000_000C) :
                                                         '0;

    assign m_axil_wvalid  = ((state_q == ST_WR_PAYLOAD) || (state_q == ST_WB_CTRL)) && !m_w_sent_q;
    assign m_axil_wdata   = (state_q == ST_WR_PAYLOAD) ? axis_data_q :
                            (state_q == ST_WB_CTRL)    ? {ctrl_flags_q[31:18], desc_err_q, ~desc_err_q, ctrl_flags_q[15:0]} :
                                                         '0;
    assign m_axil_wstrb   = (state_q == ST_WR_PAYLOAD) ? axis_keep_q :
                            (state_q == ST_WB_CTRL)    ? 4'b1111     :
                                                         '0;
    assign m_axil_bready  = (state_q == ST_WAIT_PAYLOAD_B) || (state_q == ST_WAIT_WB_B);

    // Master Read Address / Data
    assign m_axil_arprot  = 3'b000;
    assign m_axil_arvalid = (state_q == ST_FETCH_AR);
    assign m_axil_araddr  = (state_q == ST_FETCH_AR) ? (cur_desc_addr_q + {28'd0, fetch_idx_q, 2'b00}) : '0;
    assign m_axil_rready  = (state_q == ST_FETCH_R);

    // Stream Slave Ready
    assign s_axis_tready  = (state_q == ST_WAIT_AXIS);

    //--------------------------------------------------------------------------
    // Main Scatter-Gather DMA Engine FSM & Registers
    //--------------------------------------------------------------------------
    always_ff @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin
            state_q         <= ST_IDLE;
            irq_en_q        <= 1'b0;
            done_flag_q     <= 1'b0;
            err_flag_q      <= 1'b0;
            cur_desc_addr_q <= '0;
            words_written_q <= '0;
            desc_done_cnt_q <= '0;
            last_resp_q     <= RESP_OKAY;
            fetch_idx_q     <= 2'd0;
            next_desc_q     <= '0;
            cur_dst_q       <= '0;
            byte_len_q      <= '0;
            ctrl_flags_q    <= '0;
            words_rem_q     <= '0;
            desc_err_q      <= 1'b0;
            axis_data_q     <= '0;
            axis_keep_q     <= '0;
            axis_tlast_q    <= 1'b0;
            m_aw_sent_q     <= 1'b0;
            m_w_sent_q      <= 1'b0;
        end else if (cmd_soft_rst) begin
            state_q         <= ST_IDLE;
            irq_en_q        <= 1'b0;
            done_flag_q     <= 1'b0;
            err_flag_q      <= 1'b0;
            words_written_q <= '0;
            desc_done_cnt_q <= '0;
            last_resp_q     <= RESP_OKAY;
            fetch_idx_q     <= 2'd0;
            desc_err_q      <= 1'b0;
            m_aw_sent_q     <= 1'b0;
            m_w_sent_q      <= 1'b0;
        end else begin
            // CSR RW updates
            if (csr_wr_fire && (csr_aw_addr_q[7:0] == REG_CTRL) && csr_w_strb_q[0]) begin
                irq_en_q <= csr_w_data_q[1];
            end
            if (csr_wr_fire && (csr_aw_addr_q[7:0] == REG_CUR_DESC_ADDR) && (state_q == ST_IDLE)) begin
                for (int b = 0; b < STRB_WIDTH; b++) begin
                    if (csr_w_strb_q[b]) begin
                        cur_desc_addr_q[b*8 +: 8] <= csr_w_data_q[b*8 +: 8];
                    end
                end
            end
            if (w1c_done) done_flag_q <= 1'b0;
            if (w1c_err)  err_flag_q  <= 1'b0;

            case (state_q)
                ST_IDLE: begin
                    m_aw_sent_q <= 1'b0;
                    m_w_sent_q  <= 1'b0;
                    if (cmd_start) begin
                        done_flag_q     <= 1'b0;
                        err_flag_q      <= 1'b0;
                        words_written_q <= '0;
                        desc_done_cnt_q <= '0;
                        last_resp_q     <= RESP_OKAY;
                        fetch_idx_q     <= 2'd0;
                        desc_err_q      <= 1'b0;
                        state_q         <= ST_FETCH_AR;
                    end
                end

                ST_FETCH_AR: begin
                    if (m_axil_arvalid && m_axil_arready) begin
                        state_q <= ST_FETCH_R;
                    end
                end

                ST_FETCH_R: begin
                    if (m_axil_rvalid && m_axil_rready) begin
                        if (m_axil_rresp != RESP_OKAY) begin
                            last_resp_q <= m_axil_rresp;
                            err_flag_q  <= 1'b1;
                            desc_err_q  <= 1'b1;
                            state_q     <= ST_IDLE;
                        end else begin
                            case (fetch_idx_q)
                                2'd0: next_desc_q  <= m_axil_rdata;
                                2'd1: cur_dst_q    <= m_axil_rdata;
                                2'd2: byte_len_q   <= m_axil_rdata;
                                2'd3: ctrl_flags_q <= m_axil_rdata;
                                default: ;
                            endcase
                            if (fetch_idx_q == 2'd3) begin
                                state_q <= ST_CHECK_DESC;
                            end else begin
                                fetch_idx_q <= fetch_idx_q + 2'd1;
                                state_q     <= ST_FETCH_AR;
                            end
                        end
                    end
                end

                ST_CHECK_DESC: begin
                    desc_err_q  <= 1'b0;
                    m_aw_sent_q <= 1'b0;
                    m_w_sent_q  <= 1'b0;
                    if (!ctrl_flags_q[0]) begin
                        // Descriptor VALID bit not set
                        err_flag_q  <= 1'b1;
                        desc_err_q  <= 1'b1;
                        last_resp_q <= RESP_SLVERR;
                        state_q     <= ST_IDLE;
                    end else if (byte_len_q == 32'd0) begin
                        words_rem_q <= 32'd0;
                        state_q     <= ST_WB_CTRL;
                    end else begin
                        words_rem_q <= (byte_len_q + 32'd3) >> 2;
                        state_q     <= ST_WAIT_AXIS;
                    end
                end

                ST_WAIT_AXIS: begin
                    if (s_axis_tvalid && s_axis_tready) begin
                        axis_data_q  <= s_axis_tdata;
                        axis_keep_q  <= s_axis_tkeep;
                        axis_tlast_q <= s_axis_tlast;
                        m_aw_sent_q  <= 1'b0;
                        m_w_sent_q   <= 1'b0;
                        state_q      <= ST_WR_PAYLOAD;
                    end
                end

                ST_WR_PAYLOAD: begin
                    if (m_axil_awvalid && m_axil_awready) m_aw_sent_q <= 1'b1;
                    if (m_axil_wvalid  && m_axil_wready)  m_w_sent_q  <= 1'b1;
                    if (m_aw_done_now && m_w_done_now) begin
                        state_q <= ST_WAIT_PAYLOAD_B;
                    end
                end

                ST_WAIT_PAYLOAD_B: begin
                    if (m_axil_bvalid && m_axil_bready) begin
                        m_aw_sent_q <= 1'b0;
                        m_w_sent_q  <= 1'b0;
                        if (m_axil_bresp != RESP_OKAY) begin
                            // Record error and still write back descriptor status
                            last_resp_q <= m_axil_bresp;
                            desc_err_q  <= 1'b1;
                            err_flag_q  <= 1'b1;
                            state_q     <= ST_WB_CTRL;
                        end else begin
                            words_written_q <= words_written_q + 32'd1;
                            cur_dst_q       <= cur_dst_q + 32'd4;
                            words_rem_q     <= words_rem_q - 32'd1;
                            if (axis_tlast_q || (words_rem_q == 32'd1)) begin
                                state_q <= ST_WB_CTRL;
                            end else begin
                                state_q <= ST_WAIT_AXIS;
                            end
                        end
                    end
                end

                ST_WB_CTRL: begin
                    if (m_axil_awvalid && m_axil_awready) m_aw_sent_q <= 1'b1;
                    if (m_axil_wvalid  && m_axil_wready)  m_w_sent_q  <= 1'b1;
                    if (m_aw_done_now && m_w_done_now) begin
                        state_q <= ST_WAIT_WB_B;
                    end
                end

                ST_WAIT_WB_B: begin
                    if (m_axil_bvalid && m_axil_bready) begin
                        m_aw_sent_q <= 1'b0;
                        m_w_sent_q  <= 1'b0;
                        if (m_axil_bresp != RESP_OKAY) begin
                            last_resp_q <= m_axil_bresp;
                            desc_err_q  <= 1'b1;
                            err_flag_q  <= 1'b1;
                        end
                        state_q <= ST_NEXT_DESC;
                    end
                end

                ST_NEXT_DESC: begin
                    if (desc_err_q || err_flag_q) begin
                        state_q <= ST_IDLE;
                    end else begin
                        desc_done_cnt_q <= desc_done_cnt_q + 32'd1;
                        if (ctrl_flags_q[1] || (next_desc_q == 32'd0)) begin
                            done_flag_q <= 1'b1;
                            state_q     <= ST_IDLE;
                        end else begin
                            cur_desc_addr_q <= next_desc_q;
                            fetch_idx_q     <= 2'd0;
                            state_q         <= ST_FETCH_AR;
                        end
                    end
                end

                default: state_q <= ST_IDLE;
            endcase
        end
    end

endmodule : axi_sg_dma
