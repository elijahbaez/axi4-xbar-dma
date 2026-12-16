//==============================================================================
// File: tb_sideband_if.sv
// Description: Sideband control interface for UVM testbench mode muxing,
//              arbitration mode control, and DMA status/IRQ observability.
//==============================================================================
`timescale 1ns/1ps

interface tb_sideband_if (
    input logic aclk,
    input logic dma_irq,
    input logic dma_busy,
    input logic dma_err
);
    logic tb_mode_dma; // 0 = m1_agent -> S1_AXI & M1_AXI -> s1_agent; 1 = DMA connected
    logic tb_use_bram; // 0 = M0_AXI -> s0_agent; 1 = M0_AXI -> bram_axi_slave
    logic arb_mode;    // 0 = Round-Robin, 1 = Fixed Priority (S1 > S0)
    logic aresetn_req; // Optional soft reset trigger from test
endinterface : tb_sideband_if
