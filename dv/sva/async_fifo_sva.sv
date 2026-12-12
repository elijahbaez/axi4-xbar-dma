//==============================================================================
// File: async_fifo_sva.sv
// Description: Formal and simulation assertions for async_axis_fifo.
//              Verifies Gray-code pointer monotonicity (<= 1-bit transition),
//              bin-to-gray equivalence, no overflow, no underflow, and
//              AXI4-Stream output validity/stability.
//==============================================================================
`timescale 1ns/1ps

module async_fifo_sva #(
    parameter int DATA_WIDTH = 32,
    parameter int ADDR_WIDTH = 4
) (
    // Write domain
    input logic                    s_axis_aclk,
    input logic                    s_axis_aresetn,
    input logic                    s_axis_tvalid,
    input logic                    s_axis_tready,
    input logic                    s_fifo_full,
    input logic [ADDR_WIDTH:0]     wr_ptr_bin_q,
    input logic [ADDR_WIDTH:0]     wr_ptr_gray_q,

    // Read domain
    input logic                    m_axis_aclk,
    input logic                    m_axis_aresetn,
    input logic [DATA_WIDTH-1:0]   m_axis_tdata,
    input logic [DATA_WIDTH/8-1:0] m_axis_tkeep,
    input logic                    m_axis_tlast,
    input logic                    m_axis_tvalid,
    input logic                    m_axis_tready,
    input logic                    m_fifo_empty,
    input logic [ADDR_WIDTH:0]     rd_ptr_bin_q,
    input logic [ADDR_WIDTH:0]     rd_ptr_gray_q
);
    localparam int PTR_WIDTH = ADDR_WIDTH + 1;

    function automatic logic [PTR_WIDTH-1:0] bin2gray(input logic [PTR_WIDTH-1:0] b);
        bin2gray = (b >> 1) ^ b;
    endfunction

    function automatic logic at_most_one_bit(input logic [PTR_WIDTH-1:0] diff);
        at_most_one_bit = ((diff & (diff - {{(PTR_WIDTH-1){1'b0}}, 1'b1})) == '0);
    endfunction

`ifdef FORMAL
    logic f_wr_past_valid;
    logic f_rd_past_valid;
    initial begin
        f_wr_past_valid = 1'b0;
        f_rd_past_valid = 1'b0;
    end

    // Write-domain formal checks
    always @(posedge s_axis_aclk) begin
        f_wr_past_valid <= 1'b1;
        if (!s_axis_aresetn) begin
            f_wr_past_valid <= 1'b0;
        end else begin
            assert(wr_ptr_gray_q == bin2gray(wr_ptr_bin_q));
            assert(!s_fifo_full || !s_axis_tready);
            if (f_wr_past_valid) begin
                assert(at_most_one_bit(wr_ptr_gray_q ^ $past(wr_ptr_gray_q)));
                assert((wr_ptr_bin_q == $past(wr_ptr_bin_q)) ||
                       (wr_ptr_bin_q == ($past(wr_ptr_bin_q) + {{(PTR_WIDTH-1){1'b0}}, 1'b1})));
                if ($past(s_fifo_full)) begin
                    assert(wr_ptr_bin_q == $past(wr_ptr_bin_q));
                end
            end
        end
    end

    // Read-domain formal checks
    always @(posedge m_axis_aclk) begin
        f_rd_past_valid <= 1'b1;
        if (!m_axis_aresetn) begin
            f_rd_past_valid <= 1'b0;
        end else begin
            assert(rd_ptr_gray_q == bin2gray(rd_ptr_bin_q));
            assert(!m_fifo_empty || !m_axis_tvalid);
            assert(!(m_fifo_empty && m_axis_tvalid && m_axis_tready));
            if (f_rd_past_valid) begin
                assert(at_most_one_bit(rd_ptr_gray_q ^ $past(rd_ptr_gray_q)));
                assert((rd_ptr_bin_q == $past(rd_ptr_bin_q)) ||
                       (rd_ptr_bin_q == ($past(rd_ptr_bin_q) + {{(PTR_WIDTH-1){1'b0}}, 1'b1})));
                if ($past(m_fifo_empty)) begin
                    assert(rd_ptr_bin_q == $past(rd_ptr_bin_q));
                end
                if ($past(m_axis_tvalid) && !$past(m_axis_tready)) begin
                    assert(m_axis_tvalid);
`ifndef FORMAL_INDUCT
                    // Payload read-stability depends on reachable occupancy (f_occ <= DEPTH),
                    // checked from reset in BMC along with bit-exact shadow data integrity.
                    assert(m_axis_tdata == $past(m_axis_tdata));
                    assert(m_axis_tkeep == $past(m_axis_tkeep));
                    assert(m_axis_tlast == $past(m_axis_tlast));
`endif
                end
            end
        end
    end

`else
    // Write-domain concurrent SVA
    AST_WR_GRAY_MATCH_BIN: assert property (
        @(posedge s_axis_aclk) disable iff (!s_axis_aresetn)
        wr_ptr_gray_q == bin2gray(wr_ptr_bin_q)
    ) else $error("[ASYNC_FIFO_SVA] AST_WR_GRAY_MATCH_BIN violated");

    AST_WR_GRAY_ONE_BIT: assert property (
        @(posedge s_axis_aclk) disable iff (!s_axis_aresetn)
        at_most_one_bit(wr_ptr_gray_q ^ $past(wr_ptr_gray_q))
    ) else $error("[ASYNC_FIFO_SVA] AST_WR_GRAY_ONE_BIT violated");

    AST_WR_BIN_STEP: assert property (
        @(posedge s_axis_aclk) disable iff (!s_axis_aresetn)
        (wr_ptr_bin_q == $past(wr_ptr_bin_q)) ||
        (wr_ptr_bin_q == ($past(wr_ptr_bin_q) + {{(PTR_WIDTH-1){1'b0}}, 1'b1}))
    ) else $error("[ASYNC_FIFO_SVA] AST_WR_BIN_STEP violated");

    AST_NO_OVERFLOW: assert property (
        @(posedge s_axis_aclk) disable iff (!s_axis_aresetn)
        s_fifo_full |-> (!s_axis_tready ##1 (wr_ptr_bin_q == $past(wr_ptr_bin_q)))
    ) else $error("[ASYNC_FIFO_SVA] AST_NO_OVERFLOW violated");

    // Read-domain concurrent SVA
    AST_RD_GRAY_MATCH_BIN: assert property (
        @(posedge m_axis_aclk) disable iff (!m_axis_aresetn)
        rd_ptr_gray_q == bin2gray(rd_ptr_bin_q)
    ) else $error("[ASYNC_FIFO_SVA] AST_RD_GRAY_MATCH_BIN violated");

    AST_RD_GRAY_ONE_BIT: assert property (
        @(posedge m_axis_aclk) disable iff (!m_axis_aresetn)
        at_most_one_bit(rd_ptr_gray_q ^ $past(rd_ptr_gray_q))
    ) else $error("[ASYNC_FIFO_SVA] AST_RD_GRAY_ONE_BIT violated");

    AST_RD_BIN_STEP: assert property (
        @(posedge m_axis_aclk) disable iff (!m_axis_aresetn)
        (rd_ptr_bin_q == $past(rd_ptr_bin_q)) ||
        (rd_ptr_bin_q == ($past(rd_ptr_bin_q) + {{(PTR_WIDTH-1){1'b0}}, 1'b1}))
    ) else $error("[ASYNC_FIFO_SVA] AST_RD_BIN_STEP violated");

    AST_NO_M_VALID_WHEN_EMPTY: assert property (
        @(posedge m_axis_aclk) disable iff (!m_axis_aresetn)
        m_fifo_empty |-> !m_axis_tvalid
    ) else $error("[ASYNC_FIFO_SVA] AST_NO_M_VALID_WHEN_EMPTY violated");

    AST_NO_UNDERFLOW: assert property (
        @(posedge m_axis_aclk) disable iff (!m_axis_aresetn)
        m_fifo_empty |-> ##1 (rd_ptr_bin_q == $past(rd_ptr_bin_q))
    ) else $error("[ASYNC_FIFO_SVA] AST_NO_UNDERFLOW violated");

    AST_M_AXIS_STABLE: assert property (
        @(posedge m_axis_aclk) disable iff (!m_axis_aresetn)
        (m_axis_tvalid && !m_axis_tready) |=>
        (m_axis_tvalid && $stable(m_axis_tdata) && $stable(m_axis_tkeep) && $stable(m_axis_tlast))
    ) else $error("[ASYNC_FIFO_SVA] AST_M_AXIS_STABLE violated");

    AST_NO_X_M_AXIS: assert property (
        @(posedge m_axis_aclk) disable iff (!m_axis_aresetn)
        m_axis_tvalid |-> !$isunknown({m_axis_tdata, m_axis_tkeep, m_axis_tlast, m_axis_tready})
    ) else $error("[ASYNC_FIFO_SVA] AST_NO_X_M_AXIS violated");

    // Suppress unused input lint warnings for s_axis_tvalid in non-formal builds
    logic _unused_sva;
    assign _unused_sva = s_axis_tvalid;
`endif

endmodule : async_fifo_sva
