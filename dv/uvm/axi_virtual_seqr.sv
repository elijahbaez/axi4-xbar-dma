//==============================================================================
// File: axi_virtual_seqr.sv
// Description: Virtual Sequencer coordinating M0 (S0_AXI), M1 (S1_AXI), and
//              AXI4-Stream traffic simultaneously, with direct TB control
//              hooks for mode muxing, arbitration mode, and DMA IRQ sampling.
//==============================================================================

class axi_virtual_seqr extends uvm_sequencer;
    `uvm_component_utils(axi_virtual_seqr)

    uvm_sequencer #(axi_seq_item)  m0_sqr;
    uvm_sequencer #(axi_seq_item)  m1_sqr;
    uvm_sequencer #(axis_seq_item) axis_sqr;

    axi_slave_cfg                  s0_cfg;
    axi_slave_cfg                  s1_cfg;
    virtual tb_sideband_if         sb_vif;

    function new(string name = "axi_virtual_seqr", uvm_component parent = null);
        super.new(name, parent);
    endfunction

endclass : axi_virtual_seqr
