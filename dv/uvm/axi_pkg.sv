//==============================================================================
// File: axi_pkg.sv
// Description: UVM 1.2 package aggregating seq_items, agents, virtual
//              sequencer, sequences, scoreboard, coverage, environment, and
//              all four verification tests.
//==============================================================================
`timescale 1ns/1ps

package axi_pkg;

    import uvm_pkg::*;
    `include "uvm_macros.svh"

    `include "axi_seq_item.sv"
    `include "axi_master_agent.sv"
    `include "axi_slave_agent.sv"
    `include "axis_source_agent.sv"
    `include "axi_virtual_seqr.sv"
    `include "axi_sequences.sv"
    `include "axi_scoreboard.sv"
    `include "axi_coverage.sv"

    //--------------------------------------------------------------------------
    // Verification Environment
    //--------------------------------------------------------------------------
    class axi_env extends uvm_env;
        `uvm_component_utils(axi_env)

        axi_master_agent  m0_agent;
        axi_master_agent  m1_agent;
        axi_slave_agent   s0_agent;
        axi_slave_agent   s1_agent;
        axis_source_agent axis_agent;

        axi_virtual_seqr  v_seqr;
        axi_scoreboard    scb;
        axi_coverage      cov;

        axi_slave_cfg     s0_cfg;
        axi_slave_cfg     s1_cfg;

        function new(string name = "axi_env", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        function void build_phase(uvm_phase phase);
            super.build_phase(phase);

            s0_cfg = axi_slave_cfg::type_id::create("s0_cfg");
            s1_cfg = axi_slave_cfg::type_id::create("s1_cfg");
            uvm_config_db #(axi_slave_cfg)::set(this, "s0_agent.rsp", "cfg", s0_cfg);
            uvm_config_db #(axi_slave_cfg)::set(this, "s1_agent.rsp", "cfg", s1_cfg);

            uvm_config_db #(bit)::set(this, "m0_agent.*", "master_id", 1'b0);
            uvm_config_db #(bit)::set(this, "m1_agent.*", "master_id", 1'b1);
            uvm_config_db #(bit)::set(this, "s0_agent.mon", "is_slave_side", 1'b1);
            uvm_config_db #(bit)::set(this, "s1_agent.mon", "is_slave_side", 1'b1);

            m0_agent   = axi_master_agent::type_id::create("m0_agent", this);
            m1_agent   = axi_master_agent::type_id::create("m1_agent", this);
            s0_agent   = axi_slave_agent::type_id::create("s0_agent", this);
            s1_agent   = axi_slave_agent::type_id::create("s1_agent", this);
            axis_agent = axis_source_agent::type_id::create("axis_agent", this);

            v_seqr = axi_virtual_seqr::type_id::create("v_seqr", this);
            scb    = axi_scoreboard::type_id::create("scb", this);
            cov    = axi_coverage::type_id::create("cov", this);
        endfunction

        function void connect_phase(uvm_phase phase);
            virtual tb_sideband_if sb_vif;
            super.connect_phase(phase);

            v_seqr.m0_sqr   = m0_agent.sqr;
            v_seqr.m1_sqr   = m1_agent.sqr;
            v_seqr.axis_sqr = axis_agent.sqr;
            v_seqr.s0_cfg   = s0_cfg;
            v_seqr.s1_cfg   = s1_cfg;

            if (!uvm_config_db #(virtual tb_sideband_if)::get(this, "", "sb_vif", sb_vif)) begin
                `uvm_fatal("NOSBVIF", "axi_env: missing tb_sideband_if")
            end
            v_seqr.sb_vif = sb_vif;

            // Connect monitors to scoreboard & functional coverage
            m0_agent.ap.connect(scb.s0_imp);
            m1_agent.ap.connect(scb.s1_imp);
            s0_agent.ap.connect(scb.m0_imp);
            s1_agent.ap.connect(scb.m1_imp);
            axis_agent.ap.connect(scb.axis_imp);

            m0_agent.ap.connect(cov.analysis_export);
            m1_agent.ap.connect(cov.analysis_export);
        endfunction

    endclass : axi_env

    //--------------------------------------------------------------------------
    // Base Test
    //--------------------------------------------------------------------------
    class axi_base_test extends uvm_test;
        `uvm_component_utils(axi_base_test)

        axi_env env;

        function new(string name = "axi_base_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        function void build_phase(uvm_phase phase);
            super.build_phase(phase);
            env = axi_env::type_id::create("env", this);
        endfunction

        function void report_phase(uvm_phase phase);
            uvm_report_server svr = uvm_report_server::get_server();
            super.report_phase(phase);
            if (svr.get_severity_count(UVM_ERROR) == 0 && svr.get_severity_count(UVM_FATAL) == 0) begin
                `uvm_info("TEST_RESULT", $sformatf("*** %s PASSED ***", get_type_name()), UVM_NONE)
            end else begin
                `uvm_info("TEST_RESULT", $sformatf("*** %s FAILED (errors=%0d fatals=%0d) ***",
                    get_type_name(), svr.get_severity_count(UVM_ERROR), svr.get_severity_count(UVM_FATAL)), UVM_NONE)
            end
        endfunction

    endclass : axi_base_test

    //--------------------------------------------------------------------------
    // Test 1: axi_sanity_test
    //--------------------------------------------------------------------------
    class axi_sanity_test extends axi_base_test;
        `uvm_component_utils(axi_sanity_test)

        function new(string name = "axi_sanity_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        task run_phase(uvm_phase phase);
            axi_sanity_vseq vseq = axi_sanity_vseq::type_id::create("vseq");
            phase.raise_objection(this);
            env.s0_cfg.min_ready_delay = 0;
            env.s0_cfg.max_ready_delay = 2;
            env.s0_cfg.min_resp_delay  = 0;
            env.s0_cfg.max_resp_delay  = 2;
            env.s1_cfg.min_ready_delay = 0;
            env.s1_cfg.max_ready_delay = 2;
            env.s1_cfg.min_resp_delay  = 0;
            env.s1_cfg.max_resp_delay  = 2;
            env.scb.check_ref_mem      = 1'b1;
            vseq.start(env.v_seqr);
            repeat (10) @(posedge env.v_seqr.sb_vif.aclk);
            phase.drop_objection(this);
        endtask
    endclass : axi_sanity_test

    //--------------------------------------------------------------------------
    // Test 2: axi_contention_stress_test
    //--------------------------------------------------------------------------
    class axi_contention_stress_test extends axi_base_test;
        `uvm_component_utils(axi_contention_stress_test)

        function new(string name = "axi_contention_stress_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        task run_phase(uvm_phase phase);
            axi_contention_stress_vseq vseq = axi_contention_stress_vseq::type_id::create("vseq");
            phase.raise_objection(this);
            env.s0_cfg.min_ready_delay = 0;
            env.s0_cfg.max_ready_delay = 3;
            env.s0_cfg.min_resp_delay  = 0;
            env.s0_cfg.max_resp_delay  = 3;
            env.s1_cfg.min_ready_delay = 0;
            env.s1_cfg.max_ready_delay = 3;
            env.s1_cfg.min_resp_delay  = 0;
            env.s1_cfg.max_resp_delay  = 3;
            vseq.start(env.v_seqr);
            repeat (20) @(posedge env.v_seqr.sb_vif.aclk);
            phase.drop_objection(this);
        endtask
    endclass : axi_contention_stress_test

    //--------------------------------------------------------------------------
    // Test 3: axi_sg_dma_chain_test
    //--------------------------------------------------------------------------
    class axi_sg_dma_chain_test extends axi_base_test;
        `uvm_component_utils(axi_sg_dma_chain_test)

        function new(string name = "axi_sg_dma_chain_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        task run_phase(uvm_phase phase);
            axi_sg_dma_chain_vseq vseq = axi_sg_dma_chain_vseq::type_id::create("vseq");
            phase.raise_objection(this);
            vseq.start(env.v_seqr);
            repeat (20) @(posedge env.v_seqr.sb_vif.aclk);
            phase.drop_objection(this);
        endtask
    endclass : axi_sg_dma_chain_test

    //--------------------------------------------------------------------------
    // Test 4: axi_error_injection_test (SLVERR stress + mid-DMA SLVERR)
    //--------------------------------------------------------------------------
    class axi_error_injection_test extends axi_base_test;
        `uvm_component_utils(axi_error_injection_test)

        function new(string name = "axi_error_injection_test", uvm_component parent = null);
            super.new(name, parent);
        endfunction

        task run_phase(uvm_phase phase);
            axi_error_injection_vseq vseq = axi_error_injection_vseq::type_id::create("vseq");
            phase.raise_objection(this);
            env.s0_cfg.min_ready_delay = 0;
            env.s0_cfg.max_ready_delay = 2;
            env.s0_cfg.min_resp_delay  = 0;
            env.s0_cfg.max_resp_delay  = 2;
            env.s1_cfg.min_ready_delay = 0;
            env.s1_cfg.max_ready_delay = 2;
            env.s1_cfg.min_resp_delay  = 0;
            env.s1_cfg.max_resp_delay  = 2;
            vseq.start(env.v_seqr);
            repeat (20) @(posedge env.v_seqr.sb_vif.aclk);
            phase.drop_objection(this);
        endtask
    endclass : axi_error_injection_test

endpackage : axi_pkg
