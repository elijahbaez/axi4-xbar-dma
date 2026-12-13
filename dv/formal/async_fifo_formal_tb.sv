//==============================================================================
// File: async_fifo_formal_tb.sv
// Description: Multi-clock ($global_clock) formal clock/reset wrapper for
//              async_axis_fifo. Assertions, global occupancy check, shadow
//              data-integrity tracker, and cover points execute directly inside
//              async_axis_fifo (`ifdef FORMAL) via async_fifo_sva.
//==============================================================================
`timescale 1ns/1ps

module async_fifo_formal_tb #(
    parameter int DATA_WIDTH = 32,
    parameter int ADDR_WIDTH = 4
) (
    input logic                    s_axis_aclk,
    input logic                    m_axis_aclk,
    input logic                    aresetn,
    input logic [DATA_WIDTH-1:0]   s_axis_tdata,
    input logic [DATA_WIDTH/8-1:0] s_axis_tkeep,
    input logic                    s_axis_tlast,
    input logic                    s_axis_tvalid,
    input logic                    m_axis_tready
);
    logic                    s_axis_tready;
    logic [DATA_WIDTH-1:0]   m_axis_tdata;
    logic [DATA_WIDTH/8-1:0] m_axis_tkeep;
    logic                    m_axis_tlast;
    logic                    m_axis_tvalid;
    logic                    s_fifo_full;
    logic                    m_fifo_empty;

    async_axis_fifo #(
        .DATA_WIDTH (DATA_WIDTH),
        .ADDR_WIDTH (ADDR_WIDTH)
    ) dut (
        .s_axis_aclk    (s_axis_aclk),
        .s_axis_aresetn (aresetn),
        .s_axis_tdata   (s_axis_tdata),
        .s_axis_tkeep   (s_axis_tkeep),
        .s_axis_tlast   (s_axis_tlast),
        .s_axis_tvalid  (s_axis_tvalid),
        .s_axis_tready  (s_axis_tready),

        .m_axis_aclk    (m_axis_aclk),
        .m_axis_aresetn (aresetn),
        .m_axis_tdata   (m_axis_tdata),
        .m_axis_tkeep   (m_axis_tkeep),
        .m_axis_tlast   (m_axis_tlast),
        .m_axis_tvalid  (m_axis_tvalid),
        .m_axis_tready  (m_axis_tready),

        .s_fifo_full    (s_fifo_full),
        .m_fifo_empty   (m_fifo_empty)
    );

    logic [1:0] f_rst_cnt;
    logic       f_prev_s_clk, f_prev_m_clk;
    logic [1:0] f_s_hold, f_m_hold;
    initial begin
        f_rst_cnt    = 2'd0;
        f_prev_s_clk = 1'b0;
        f_prev_m_clk = 1'b0;
        f_s_hold     = 2'd0;
        f_m_hold     = 2'd0;
    end

    always @($global_clock) begin
        f_prev_s_clk <= s_axis_aclk;
        f_prev_m_clk <= m_axis_aclk;

        if (f_rst_cnt < 2'd3) begin
            f_rst_cnt <= f_rst_cnt + 2'd1;
        end

        case (f_rst_cnt)
            2'd0: begin
                assume(!aresetn);
                assume(!s_axis_aclk);
                assume(!m_axis_aclk);
                f_s_hold <= 2'd0;
                f_m_hold <= 2'd0;
            end
            2'd1: begin
                assume(!aresetn);
                assume(s_axis_aclk);
                assume(m_axis_aclk);
                f_s_hold <= 2'd0;
                f_m_hold <= 2'd0;
            end
            2'd2: begin
                assume(!aresetn);
                assume(!s_axis_aclk);
                assume(!m_axis_aclk);
                f_s_hold <= 2'd0;
                f_m_hold <= 2'd0;
            end
            default: begin
                assume(aresetn);
                // Fairness: neither clock freezes indefinitely (allows 1:1, 1:2,
                // 2:3 [66.67/100 MHz], 3:2, and arbitrary phase shifts)
                if (s_axis_aclk == f_prev_s_clk) f_s_hold <= f_s_hold + 2'd1;
                else                             f_s_hold <= 2'd0;
                if (m_axis_aclk == f_prev_m_clk) f_m_hold <= f_m_hold + 2'd1;
                else                             f_m_hold <= 2'd0;

                assume(f_s_hold <= 2'd1);
                assume(f_m_hold <= 2'd1);
            end
        endcase
    end

endmodule : async_fifo_formal_tb
