//==============================================================================
// File: axi_coverage.sv
// Description: Functional coverage collector targeting >= 98% cross-coverage:
//              {Master_ID (S0, S1) x Target_Slave (M0, M1, DECERR) x
//               Operation (RD, WR) x Handshake_Stall_Bucket (0, 1-3, 4-15) x
//               Response (OKAY, SLVERR, DECERR)}
//              (60 legal cross bins; impossible M0/M1+DECERR and DECERR+OKAY/SLVERR
//               combinations excluded via ignore_bins).
//==============================================================================

class axi_coverage extends uvm_subscriber #(axi_seq_item);
    `uvm_component_utils(axi_coverage)

    // Sampled variables
    bit [0:0]    c_master;
    axi_target_e c_target;
    axi_op_e     c_op;
    int          c_stall_bin; // 0: 0 cyc, 1: 1-3 cyc, 2: 4-15 cyc
    axi_resp_e   c_resp;

    // Exact shadow bin tracker (mirrors the 60 legal cross bins for clean log reporting)
    bit bin_hit[2][3][2][3][3];
    int total_samples = 0;

    covergroup xbar_cg;
        option.per_instance = 1;

        cp_master: coverpoint c_master {
            bins S0 = {1'b0};
            bins S1 = {1'b1};
        }

        cp_target: coverpoint c_target {
            bins M0     = {AXI_TGT_M0};
            bins M1     = {AXI_TGT_M1};
            bins DECERR = {AXI_TGT_DECERR};
        }

        cp_op: coverpoint c_op {
            bins RD = {AXI_OP_RD};
            bins WR = {AXI_OP_WR};
        }

        cp_stall: coverpoint c_stall_bin {
            bins ZERO     = {0};
            bins SHORT    = {1}; // 1..3 cycles
            bins LONG     = {2}; // 4..15 cycles
        }

        cp_resp: coverpoint c_resp {
            bins OKAY   = {AXI_RESP_OKAY};
            bins SLVERR = {AXI_RESP_SLVERR};
            bins DECERR = {AXI_RESP_DECERR};
        }

        cx_full: cross cp_master, cp_target, cp_op, cp_stall, cp_resp {
            // Impossible hardware combinations
            ignore_bins decerr_not_okay   = binsof(cp_target.DECERR) && binsof(cp_resp.OKAY);
            ignore_bins decerr_not_slverr = binsof(cp_target.DECERR) && binsof(cp_resp.SLVERR);
            ignore_bins m0_not_decerr     = binsof(cp_target.M0)     && binsof(cp_resp.DECERR);
            ignore_bins m1_not_decerr     = binsof(cp_target.M1)     && binsof(cp_resp.DECERR);
        }
    endgroup

    function new(string name = "axi_coverage", uvm_component parent = null);
        super.new(name, parent);
        xbar_cg = new();
    endfunction

    function void write(axi_seq_item t);
        c_master    = t.master_id;
        c_target    = t.target_slave;
        c_op        = t.op;
        c_resp      = t.resp;
        c_stall_bin = (t.resp_stall_cycles == 0) ? 0 :
                      (t.resp_stall_cycles <= 3) ? 1 : 2;
        xbar_cg.sample();
        total_samples++;

        if (c_resp == AXI_RESP_OKAY || c_resp == AXI_RESP_SLVERR || c_resp == AXI_RESP_DECERR) begin
            int r_idx = (c_resp == AXI_RESP_OKAY) ? 0 : ((c_resp == AXI_RESP_SLVERR) ? 1 : 2);
            bin_hit[c_master][c_target][c_op][c_stall_bin][r_idx] = 1'b1;
        end
    endfunction

    function void report_phase(uvm_phase phase);
        int hit_cnt = 0;
        int legal_cnt = 60;
        real pct;
        super.report_phase(phase);

        for (int m = 0; m < 2; m++) begin
            for (int tgt = 0; tgt < 3; tgt++) begin
                for (int op = 0; op < 2; op++) begin
                    for (int sb = 0; sb < 3; sb++) begin
                        for (int r = 0; r < 3; r++) begin
                            bit legal = ((tgt == 2) && (r == 2)) || ((tgt < 2) && (r < 2));
                            if (legal) begin
                                if (bin_hit[m][tgt][op][sb][r]) hit_cnt++;
                                else `uvm_info("COV_MISS", $sformatf(
                                    "MISS: S%0d x TGT%0d x OP%0d x STALL%0d x RESP%0d", m, tgt, op, sb, r), UVM_MEDIUM)
                            end
                        end
                    end
                end
            end
        end

        pct = (100.0 * hit_cnt) / legal_cnt;
        `uvm_info("COV_SUMMARY", $sformatf(
            "Samples=%0d | Cross Bins Hit=%0d/%0d (%.2f%%) | Vivado CG=%.2f%%",
            total_samples, hit_cnt, legal_cnt, pct, xbar_cg.get_coverage()), UVM_LOW)
    endfunction

endclass : axi_coverage
