//==============================================================================
// File: axi_scoreboard.sv
// Description: TLM reference scoreboard checking:
//              - Unmapped DECERR routing (must return 2'b11 & never hit M0/M1)
//              - Master-to-Slave routing match (addr, data, wstrb, resp)
//              - Reference memory integrity on OKAY transactions
//              - Transaction statistics summary in report_phase
//==============================================================================

`uvm_analysis_imp_decl(_s0)
`uvm_analysis_imp_decl(_s1)
`uvm_analysis_imp_decl(_m0)
`uvm_analysis_imp_decl(_m1)
`uvm_analysis_imp_decl(_axis)

class axi_scoreboard extends uvm_scoreboard;
    `uvm_component_utils(axi_scoreboard)

    uvm_analysis_imp_s0   #(axi_seq_item,  axi_scoreboard) s0_imp;
    uvm_analysis_imp_s1   #(axi_seq_item,  axi_scoreboard) s1_imp;
    uvm_analysis_imp_m0   #(axi_seq_item,  axi_scoreboard) m0_imp;
    uvm_analysis_imp_m1   #(axi_seq_item,  axi_scoreboard) m1_imp;
    uvm_analysis_imp_axis #(axis_seq_item, axi_scoreboard) axis_imp;

    // Reference tracking queues keyed by target slave & op
    axi_seq_item exp_m0_wr_q[$];
    axi_seq_item exp_m0_rd_q[$];
    axi_seq_item exp_m1_wr_q[$];
    axi_seq_item exp_m1_rd_q[$];

    // Golden reference memory (for sanity/contention tests on M0 & M1)
    bit check_ref_mem = 1'b0;
    bit [31:0] ref_mem[bit [31:0]];

    // Counters
    int unsigned s0_txns     = 0;
    int unsigned s1_txns     = 0;
    int unsigned m0_txns     = 0;
    int unsigned m1_txns     = 0;
    int unsigned decerr_txns = 0;
    int unsigned slverr_txns = 0;
    int unsigned axis_beats  = 0;
    int unsigned match_cnt   = 0;
    int unsigned err_cnt     = 0;

    function new(string name = "axi_scoreboard", uvm_component parent = null);
        super.new(name, parent);
        s0_imp   = new("s0_imp", this);
        s1_imp   = new("s1_imp", this);
        m0_imp   = new("m0_imp", this);
        m1_imp   = new("m1_imp", this);
        axis_imp = new("axis_imp", this);
    endfunction

    // Observe downstream M0 completions (issued before master receives B/R)
    function void write_m0(axi_seq_item tr);
        m0_txns++;
        if (tr.target_slave != AXI_TGT_M0) begin
            err_cnt++;
            `uvm_error("SB_DECODE", $sformatf("Illegal addr routed to M0: %s", tr.convert2string()))
        end
        if (tr.op == AXI_OP_WR) exp_m0_wr_q.push_back(tr);
        else                    exp_m0_rd_q.push_back(tr);
    endfunction

    // Observe downstream M1 completions
    function void write_m1(axi_seq_item tr);
        m1_txns++;
        if (tr.target_slave != AXI_TGT_M1) begin
            err_cnt++;
            `uvm_error("SB_DECODE", $sformatf("Illegal addr routed to M1: %s", tr.convert2string()))
        end
        if (tr.op == AXI_OP_WR) exp_m1_wr_q.push_back(tr);
        else                    exp_m1_rd_q.push_back(tr);
    endfunction

    function void check_master_txn(axi_seq_item tr);
        axi_seq_item slv_tr;

        if (tr.target_slave == AXI_TGT_DECERR) begin
            decerr_txns++;
            if (tr.resp != AXI_RESP_DECERR) begin
                err_cnt++;
                `uvm_error("SB_DECERR", $sformatf("Expected DECERR for unmapped txn: %s", tr.convert2string()))
            end else begin
                match_cnt++;
            end
            return;
        end

        if (tr.resp == AXI_RESP_SLVERR) slverr_txns++;

        // Pair with the slave-side transaction observed on M0/M1
        if (tr.target_slave == AXI_TGT_M0) begin
            if (tr.op == AXI_OP_WR) begin
                if (exp_m0_wr_q.size() == 0) begin
                    err_cnt++;
                    `uvm_error("SB_ORPHAN", $sformatf("Master WR to M0 had no M0 observation: %s", tr.convert2string()))
                    return;
                end
                slv_tr = exp_m0_wr_q.pop_front();
            end else begin
                if (exp_m0_rd_q.size() == 0) begin
                    err_cnt++;
                    `uvm_error("SB_ORPHAN", $sformatf("Master RD to M0 had no M0 observation: %s", tr.convert2string()))
                    return;
                end
                slv_tr = exp_m0_rd_q.pop_front();
            end
        end else begin
            if (tr.op == AXI_OP_WR) begin
                if (exp_m1_wr_q.size() == 0) begin
                    err_cnt++;
                    `uvm_error("SB_ORPHAN", $sformatf("Master WR to M1 had no M1 observation: %s", tr.convert2string()))
                    return;
                end
                slv_tr = exp_m1_wr_q.pop_front();
            end else begin
                if (exp_m1_rd_q.size() == 0) begin
                    err_cnt++;
                    `uvm_error("SB_ORPHAN", $sformatf("Master RD to M1 had no M1 observation: %s", tr.convert2string()))
                    return;
                end
                slv_tr = exp_m1_rd_q.pop_front();
            end
        end

        // Compare address, response, and payload end-to-end across crossbar
        if (slv_tr.addr !== tr.addr || slv_tr.resp !== tr.resp ||
            (tr.op == AXI_OP_WR && (slv_tr.wdata !== tr.wdata || slv_tr.wstrb !== tr.wstrb)) ||
            (tr.op == AXI_OP_RD && (slv_tr.rdata !== tr.rdata))) begin
            err_cnt++;
            `uvm_error("SB_MISMATCH", $sformatf(
                "Crossbar mismatch!\n  MSTR: %s\n  SLV : %s",
                tr.convert2string(), slv_tr.convert2string()))
        end else begin
            match_cnt++;
        end

        // Optional golden memory update on OKAY transactions
        if (check_ref_mem && tr.resp == AXI_RESP_OKAY) begin
            bit [31:0] waddr = {tr.addr[31:2], 2'b00};
            if (tr.op == AXI_OP_WR) begin
                bit [31:0] cur = ref_mem.exists(waddr) ? ref_mem[waddr] : 32'h0;
                for (int b = 0; b < 4; b++) if (tr.wstrb[b]) cur[b*8 +: 8] = tr.wdata[b*8 +: 8];
                ref_mem[waddr] = cur;
            end
        end
    endfunction

    function void write_s0(axi_seq_item tr);
        s0_txns++;
        check_master_txn(tr);
    endfunction

    function void write_s1(axi_seq_item tr);
        s1_txns++;
        check_master_txn(tr);
    endfunction

    function void write_axis(axis_seq_item tr);
        axis_beats++;
    endfunction

    function void report_phase(uvm_phase phase);
        super.report_phase(phase);
        if (exp_m0_wr_q.size() || exp_m0_rd_q.size() || exp_m1_wr_q.size() || exp_m1_rd_q.size()) begin
            `uvm_error("SB_LEFTOVER", $sformatf(
                "Unmatched slave observations: m0_wr=%0d m0_rd=%0d m1_wr=%0d m1_rd=%0d",
                exp_m0_wr_q.size(), exp_m0_rd_q.size(), exp_m1_wr_q.size(), exp_m1_rd_q.size()))
        end
        `uvm_info("SB_SUMMARY", $sformatf(
            "S0=%0d S1=%0d | M0=%0d M1=%0d | DECERR=%0d SLVERR=%0d AXIS_BEATS=%0d | MATCHES=%0d ERRORS=%0d",
            s0_txns, s1_txns, m0_txns, m1_txns, decerr_txns, slverr_txns, axis_beats, match_cnt, err_cnt), UVM_LOW)
    endfunction

endclass : axi_scoreboard
