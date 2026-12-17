//==============================================================================
// File: axi_sequences.sv
// Description: UVM sequences covering sanity, heavy bus contention with
//              stratified backpressure buckets, 4-descriptor async SG DMA
//              chain, and reactive SLVERR injection mid-DMA burst.
//==============================================================================

//------------------------------------------------------------------------------
// Helper: Directed Single AXI4-Lite Read / Write Sequence
//------------------------------------------------------------------------------
class axi_single_seq extends uvm_sequence #(axi_seq_item);
    `uvm_object_utils(axi_single_seq)

    axi_op_e     op          = AXI_OP_WR;
    bit [31:0]   addr        = 32'h0;
    bit [31:0]   wdata       = 32'h0;
    bit [3:0]    wstrb       = 4'hF;
    int unsigned ready_delay = 0;
    int          aw_w_skew   = 0;

    // Captured response
    bit [31:0]   rdata;
    axi_resp_e   resp;

    function new(string name = "axi_single_seq");
        super.new(name);
    endfunction

    task body();
        axi_seq_item tr = axi_seq_item::type_id::create("tr");
        start_item(tr);
        tr.op               = op;
        tr.addr             = addr;
        tr.prot             = 3'b000;
        tr.wdata            = wdata;
        tr.wstrb            = wstrb;
        tr.target_slave     = axi_seq_item::decode_target(addr);
        tr.resp_ready_delay = ready_delay;
        tr.aw_w_skew        = aw_w_skew;
        finish_item(tr);
        rdata = tr.rdata;
        resp  = tr.resp;
    endtask

endclass : axi_single_seq

//------------------------------------------------------------------------------
// Helper: Constrained-Random AXI4-Lite Traffic Sequence
//------------------------------------------------------------------------------
class axi_rand_traffic_seq extends uvm_sequence #(axi_seq_item);
    `uvm_object_utils(axi_rand_traffic_seq)

    int unsigned num_txns      = 64;
    bit          use_fixed_tgt = 1'b0;
    axi_target_e fixed_tgt     = AXI_TGT_M0;
    bit          use_stall_bin = 1'b0;
    int          stall_bin     = 0; // 0: 0 cyc, 1: 1-3 cyc, 2: 4-15 cyc
    bit          hotspot_mode  = 1'b0;

    function new(string name = "axi_rand_traffic_seq");
        super.new(name);
    endfunction

    task body();
        for (int unsigned i = 0; i < num_txns; i++) begin
            axi_seq_item tr = axi_seq_item::type_id::create($sformatf("rand_tr_%0d", i));
            int sbin = use_stall_bin ? stall_bin : (i % 3);
            int dly_lo = (sbin == 0) ? 0 : ((sbin == 1) ? 1 : 4);
            int dly_hi = (sbin == 0) ? 0 : ((sbin == 1) ? 3 : 15);

            start_item(tr);
            if (!tr.randomize() with {
                if (use_fixed_tgt) target_slave == fixed_tgt;
                resp_ready_delay inside {[dly_lo : dly_hi]};
                if (hotspot_mode && target_slave == AXI_TGT_M0) addr inside {32'h0000_0040, 32'h0000_0044, 32'h0000_0048, 32'h0000_004C};
                if (hotspot_mode && target_slave == AXI_TGT_M1) addr inside {32'h4000_0020, 32'h4000_0024};
            }) begin
                `uvm_fatal("RANDFAIL", "axi_rand_traffic_seq randomization failed")
            end
            finish_item(tr);
        end
    endtask

endclass : axi_rand_traffic_seq

//------------------------------------------------------------------------------
// Helper: AXI4-Stream Packet Sequence
//------------------------------------------------------------------------------
class axis_packet_seq extends uvm_sequence #(axis_seq_item);
    `uvm_object_utils(axis_packet_seq)

    bit [31:0] payload_q[$];
    int unsigned max_bubble = 4;

    function new(string name = "axis_packet_seq");
        super.new(name);
    endfunction

    task body();
        int unsigned n = payload_q.size();
        for (int unsigned i = 0; i < n; i++) begin
            axis_seq_item tr = axis_seq_item::type_id::create($sformatf("axis_beat_%0d", i));
            start_item(tr);
            if (!tr.randomize() with {
                tdata == payload_q[i];
                tkeep == 4'hF;
                tlast == (i == n - 1);
                bubble_cycles inside {[0 : max_bubble]};
            }) begin
                `uvm_fatal("RANDFAIL", "axis_packet_seq randomization failed")
            end
            finish_item(tr);
        end
    endtask

endclass : axis_packet_seq

//------------------------------------------------------------------------------
// Base Virtual Sequence with convenience tasks
//------------------------------------------------------------------------------
class axi_base_vseq extends uvm_sequence;
    `uvm_object_utils(axi_base_vseq)
    `uvm_declare_p_sequencer(axi_virtual_seqr)

    function new(string name = "axi_base_vseq");
        super.new(name);
    endfunction

    task automatic xbar_wr(uvm_sequencer #(axi_seq_item) sqr, bit [31:0] addr, bit [31:0] data,
                           output axi_resp_e resp, input int unsigned dly = 0, input int skew = 0);
        axi_single_seq seq = axi_single_seq::type_id::create("wr_seq");
        seq.op          = AXI_OP_WR;
        seq.addr        = addr;
        seq.wdata       = data;
        seq.wstrb       = 4'hF;
        seq.ready_delay = dly;
        seq.aw_w_skew   = skew;
        seq.start(sqr);
        resp = seq.resp;
    endtask

    task automatic xbar_rd(uvm_sequencer #(axi_seq_item) sqr, bit [31:0] addr,
                           output bit [31:0] data, output axi_resp_e resp, input int unsigned dly = 0);
        axi_single_seq seq = axi_single_seq::type_id::create("rd_seq");
        seq.op          = AXI_OP_RD;
        seq.addr        = addr;
        seq.ready_delay = dly;
        seq.start(sqr);
        data = seq.rdata;
        resp = seq.resp;
    endtask

endclass : axi_base_vseq

//------------------------------------------------------------------------------
// 1. Sanity Virtual Sequence: Directed WR/RD across M0, M1, and DECERR
//------------------------------------------------------------------------------
class axi_sanity_vseq extends axi_base_vseq;
    `uvm_object_utils(axi_sanity_vseq)

    function new(string name = "axi_sanity_vseq");
        super.new(name);
    endfunction

    task body();
        axi_resp_e resp;
        bit [31:0] rdata;

        p_sequencer.sb_vif.tb_mode_dma = 1'b0;
        p_sequencer.sb_vif.tb_use_bram = 1'b0;
        p_sequencer.sb_vif.arb_mode    = 1'b0;

        `uvm_info("VSEQ", "=== axi_sanity_vseq: Directed M0, M1, and DECERR checks ===", UVM_LOW)

        // M0 from S0 and S1
        xbar_wr(p_sequencer.m0_sqr, 32'h0000_0010, 32'hCAFE_BABE, resp, 0,  0);
        if (resp != AXI_RESP_OKAY) `uvm_error("SANITY", "S0->M0 WR expected OKAY")
        xbar_rd(p_sequencer.m0_sqr, 32'h0000_0010, rdata, resp, 2);
        if (resp != AXI_RESP_OKAY || rdata !== 32'hCAFE_BABE)
            `uvm_error("SANITY", $sformatf("S0->M0 RD mismatch: data=0x%08h resp=%s", rdata, resp.name()))

        xbar_wr(p_sequencer.m1_sqr, 32'h0000_0014, 32'h1234_5678, resp, 5, -1);
        if (resp != AXI_RESP_OKAY) `uvm_error("SANITY", "S1->M0 WR expected OKAY")
        xbar_rd(p_sequencer.m1_sqr, 32'h0000_0014, rdata, resp, 0);
        if (resp != AXI_RESP_OKAY || rdata !== 32'h1234_5678)
            `uvm_error("SANITY", $sformatf("S1->M0 RD mismatch: data=0x%08h resp=%s", rdata, resp.name()))

        // M1 from S0 and S1
        xbar_wr(p_sequencer.m0_sqr, 32'h4000_0008, 32'hA5A5_1122, resp, 1,  1);
        if (resp != AXI_RESP_OKAY) `uvm_error("SANITY", "S0->M1 WR expected OKAY")
        xbar_rd(p_sequencer.m0_sqr, 32'h4000_0008, rdata, resp, 6);
        if (resp != AXI_RESP_OKAY || rdata !== 32'hA5A5_1122)
            `uvm_error("SANITY", $sformatf("S0->M1 RD mismatch: data=0x%08h resp=%s", rdata, resp.name()))

        xbar_wr(p_sequencer.m1_sqr, 32'h4000_000C, 32'h5A5A_3344, resp, 0, -2);
        if (resp != AXI_RESP_OKAY) `uvm_error("SANITY", "S1->M1 WR expected OKAY")
        xbar_rd(p_sequencer.m1_sqr, 32'h4000_000C, rdata, resp, 2);
        if (resp != AXI_RESP_OKAY || rdata !== 32'h5A5A_3344)
            `uvm_error("SANITY", $sformatf("S1->M1 RD mismatch: data=0x%08h resp=%s", rdata, resp.name()))

        // Unmapped DECERR from S0 and S1 (all 3 stall buckets)
        xbar_wr(p_sequencer.m0_sqr, 32'h8000_0000, 32'hDEAD_0001, resp, 0, 0);
        if (resp != AXI_RESP_DECERR) `uvm_error("SANITY", "S0->DECERR WR expected DECERR")
        xbar_rd(p_sequencer.m0_sqr, 32'h2000_0100, rdata, resp, 3);
        if (resp != AXI_RESP_DECERR) `uvm_error("SANITY", "S0->DECERR RD expected DECERR")

        xbar_wr(p_sequencer.m1_sqr, 32'hF000_0004, 32'hDEAD_0002, resp, 7, 1);
        if (resp != AXI_RESP_DECERR) `uvm_error("SANITY", "S1->DECERR WR expected DECERR")
        xbar_rd(p_sequencer.m1_sqr, 32'h4000_1000, rdata, resp, 1);
        if (resp != AXI_RESP_DECERR) `uvm_error("SANITY", "S1->DECERR RD expected DECERR")
    endtask

endclass : axi_sanity_vseq

//------------------------------------------------------------------------------
// 2. Contention Stress Virtual Sequence (concurrent S0 + S1, RR + Fixed prio)
//------------------------------------------------------------------------------
class axi_contention_stress_vseq extends axi_base_vseq;
    `uvm_object_utils(axi_contention_stress_vseq)

    function new(string name = "axi_contention_stress_vseq");
        super.new(name);
    endfunction

    task body();
        axi_rand_traffic_seq m0_seq, m1_seq;

        p_sequencer.sb_vif.tb_mode_dma = 1'b0;
        p_sequencer.sb_vif.tb_use_bram = 1'b0;
        p_sequencer.sb_vif.arb_mode    = 1'b0; // Round-Robin first

        `uvm_info("VSEQ", "=== axi_contention_stress_vseq: Round-Robin Hotspot Stress ===", UVM_LOW)
        m0_seq = axi_rand_traffic_seq::type_id::create("m0_rr_seq");
        m1_seq = axi_rand_traffic_seq::type_id::create("m1_rr_seq");
        m0_seq.num_txns     = 120;
        m1_seq.num_txns     = 120;
        m0_seq.hotspot_mode = 1'b1;
        m1_seq.hotspot_mode = 1'b1;

        fork
            m0_seq.start(p_sequencer.m0_sqr);
            m1_seq.start(p_sequencer.m1_sqr);
        join

        // Fixed Priority mode (S1 > S0) targeting M0 & M1 simultaneously
        p_sequencer.sb_vif.arb_mode = 1'b1;
        `uvm_info("VSEQ", "=== axi_contention_stress_vseq: Fixed-Priority Stress ===", UVM_LOW)
        m0_seq = axi_rand_traffic_seq::type_id::create("m0_fp_seq");
        m1_seq = axi_rand_traffic_seq::type_id::create("m1_fp_seq");
        m0_seq.num_txns     = 60;
        m1_seq.num_txns     = 60;
        m0_seq.hotspot_mode = 1'b1;
        m1_seq.hotspot_mode = 1'b1;

        fork
            m0_seq.start(p_sequencer.m0_sqr);
            m1_seq.start(p_sequencer.m1_sqr);
        join

        p_sequencer.sb_vif.arb_mode = 1'b0;
    endtask

endclass : axi_contention_stress_vseq

//------------------------------------------------------------------------------
// 3. 4-Descriptor Async Scatter-Gather DMA Chain Virtual Sequence
//------------------------------------------------------------------------------
class axi_sg_dma_chain_vseq extends axi_base_vseq;
    `uvm_object_utils(axi_sg_dma_chain_vseq)

    localparam bit [31:0] DMA_BASE     = 32'h4000_0000;
    localparam bit [31:0] DMA_CTRL     = DMA_BASE + 32'h00;
    localparam bit [31:0] DMA_STATUS   = DMA_BASE + 32'h04;
    localparam bit [31:0] DMA_CUR_DESC = DMA_BASE + 32'h08;
    localparam bit [31:0] DMA_WORDS    = DMA_BASE + 32'h0C;
    localparam bit [31:0] DMA_DESC_CNT = DMA_BASE + 32'h10;
    localparam bit [31:0] DMA_LASTRESP = DMA_BASE + 32'h14;
    localparam bit [31:0] DMA_VERSION  = DMA_BASE + 32'h18;

    function new(string name = "axi_sg_dma_chain_vseq");
        super.new(name);
    endfunction

    task body();
        axi_resp_e resp;
        bit [31:0] rdata;
        bit [31:0] desc_addr[4];
        bit [31:0] dst_addr[4];
        int        pkt_len[4];
        bit [31:0] exp_words[4][$];
        int        total_words = 0;
        bit        done = 1'b0;

        p_sequencer.sb_vif.tb_mode_dma = 1'b1;
        p_sequencer.sb_vif.tb_use_bram = 1'b1;
        p_sequencer.sb_vif.arb_mode    = 1'b0;

        `uvm_info("VSEQ", "=== axi_sg_dma_chain_vseq: 4-Descriptor Async CDC DMA Chain ===", UVM_LOW)

        // Verify DMA VERSION CSR
        xbar_rd(p_sequencer.m0_sqr, DMA_VERSION, rdata, resp, 0);
        if (resp != AXI_RESP_OKAY || rdata !== 32'h0001_0000) begin
            `uvm_error("DMA_CHAIN", $sformatf("DMA VERSION mismatch: 0x%08h resp=%s", rdata, resp.name()))
        end

        // Build 4-descriptor linked list in BRAM
        for (int d = 0; d < 4; d++) begin
            desc_addr[d] = 32'h0000_0100 + (d * 32'h10);
            dst_addr[d]  = 32'h0000_1000 + (d * 32'h100);
            pkt_len[d]   = $urandom_range(3, 8);
            total_words += pkt_len[d];

            // +0x00 next_desc_addr
            xbar_wr(p_sequencer.m0_sqr, desc_addr[d] + 32'h00,
                    (d < 3) ? (desc_addr[d] + 32'h10) : 32'h0000_0000, resp, 0);
            // +0x04 dst_addr
            xbar_wr(p_sequencer.m0_sqr, desc_addr[d] + 32'h04, dst_addr[d], resp, 0);
            // +0x08 byte_len
            xbar_wr(p_sequencer.m0_sqr, desc_addr[d] + 32'h08, pkt_len[d] * 4, resp, 0);
            // +0x0C ctrl_flags: [0]=VALID, [1]=LAST on descriptor 3
            xbar_wr(p_sequencer.m0_sqr, desc_addr[d] + 32'h0C,
                    (d == 3) ? 32'h0000_0003 : 32'h0000_0001, resp, 0);

            for (int w = 0; w < pkt_len[d]; w++) begin
                bit [31:0] word = $urandom();
                exp_words[d].push_back(word);
            end
        end

        // Program CUR_DESC_ADDR and start DMA with IRQ enabled
        xbar_wr(p_sequencer.m0_sqr, DMA_CUR_DESC, desc_addr[0], resp, 0);
        xbar_wr(p_sequencer.m0_sqr, DMA_CTRL, 32'h0000_0003, resp, 0); // IRQ_EN | START

        // Stream 4 packets across 66.67MHz->100MHz async FIFO while host polls STATUS
        fork
            begin : stream_packets
                for (int d = 0; d < 4; d++) begin
                    axis_packet_seq pseq = axis_packet_seq::type_id::create($sformatf("pkt_%0d", d));
                    for (int w = 0; w < exp_words[d].size(); w++) pseq.payload_q.push_back(exp_words[d][w]);
                    pseq.max_bubble = 4;
                    pseq.start(p_sequencer.axis_sqr);
                end
            end
            begin : host_poll
                int polls = 0;
                while (!done && polls < 400) begin
                    xbar_rd(p_sequencer.m0_sqr, DMA_STATUS, rdata, resp, 0);
                    if (resp != AXI_RESP_OKAY) begin
                        `uvm_error("DMA_CHAIN", "Unexpected non-OKAY polling DMA_STATUS")
                    end
                    if (rdata[2]) begin
                        `uvm_error("DMA_CHAIN", $sformatf("DMA reported ERR unexpectedly! STATUS=0x%08h", rdata))
                        done = 1'b1;
                    end else if (rdata[1] && !rdata[0]) begin
                        done = 1'b1;
                    end
                    polls++;
                end
                if (!done) `uvm_error("DMA_CHAIN", "Timed out waiting for DMA DONE")
            end
        join

        // Check IRQ, counters, and LAST_RESP
        if (p_sequencer.sb_vif.dma_irq !== 1'b1) begin
            `uvm_error("DMA_CHAIN", "Expected dma_irq == 1 upon completion")
        end

        xbar_rd(p_sequencer.m0_sqr, DMA_DESC_CNT, rdata, resp, 0);
        if (rdata !== 32'd4) `uvm_error("DMA_CHAIN", $sformatf("DESC_DONE_CNT=%0d expected 4", rdata))

        xbar_rd(p_sequencer.m0_sqr, DMA_WORDS, rdata, resp, 0);
        if (rdata !== total_words) `uvm_error("DMA_CHAIN", $sformatf("WORDS_WRITTEN=%0d expected %0d", rdata, total_words))

        xbar_rd(p_sequencer.m0_sqr, DMA_LASTRESP, rdata, resp, 0);
        if (rdata[1:0] !== 2'b00) `uvm_error("DMA_CHAIN", $sformatf("LAST_RESP=%b expected OKAY", rdata[1:0]))

        // Verify descriptor writeback status bits & bit-exact BRAM payload
        for (int d = 0; d < 4; d++) begin
            xbar_rd(p_sequencer.m0_sqr, desc_addr[d] + 32'h0C, rdata, resp, 0);
            if (!rdata[16] || rdata[17]) begin
                `uvm_error("DMA_CHAIN", $sformatf("BD[%0d] bad status wb: 0x%08h (exp DONE=1, ERR=0)", d, rdata))
            end

            for (int w = 0; w < pkt_len[d]; w++) begin
                xbar_rd(p_sequencer.m0_sqr, dst_addr[d] + (w * 4), rdata, resp, 0);
                if (resp != AXI_RESP_OKAY || rdata !== exp_words[d][w]) begin
                    `uvm_error("DMA_CHAIN", $sformatf(
                        "BD[%0d] word[%0d] addr=0x%08h mismatch: got=0x%08h exp=0x%08h resp=%s",
                        d, w, dst_addr[d] + (w * 4), rdata, exp_words[d][w], resp.name()))
                end
            end
        end

        // Clear DONE via W1C and verify dma_irq deasserts
        xbar_wr(p_sequencer.m0_sqr, DMA_STATUS, 32'h0000_0002, resp, 0);
        repeat (2) @(posedge p_sequencer.sb_vif.aclk);
        if (p_sequencer.sb_vif.dma_irq !== 1'b0) begin
            `uvm_error("DMA_CHAIN", "Expected dma_irq == 0 after W1C DONE clear")
        end
        `uvm_info("DMA_CHAIN", $sformatf("PASSED: 4 descriptors, %0d words verified bit-exact across async CDC", total_words), UVM_LOW)
    endtask

endclass : axi_sg_dma_chain_vseq

//------------------------------------------------------------------------------
// 4. Error Injection Virtual Sequence:
//    Part A: Crossbar SLVERR stress across ALL targets & stall buckets
//    Part B: Mid-DMA SLVERR injection verifying graceful error reporting
//------------------------------------------------------------------------------
class axi_error_injection_vseq extends axi_base_vseq;
    `uvm_object_utils(axi_error_injection_vseq)

    localparam bit [31:0] DMA_BASE     = 32'h4000_0000;
    localparam bit [31:0] DMA_CTRL     = DMA_BASE + 32'h00;
    localparam bit [31:0] DMA_STATUS   = DMA_BASE + 32'h04;
    localparam bit [31:0] DMA_CUR_DESC = DMA_BASE + 32'h08;
    localparam bit [31:0] DMA_LASTRESP = DMA_BASE + 32'h14;

    function new(string name = "axi_error_injection_vseq");
        super.new(name);
    endfunction

    task body();
        axi_rand_traffic_seq s0_err_seq, s1_err_seq;
        axi_resp_e resp;
        bit [31:0] rdata;
        bit        done = 1'b0;

        // ----- Part A: Full Cross-Coverage SLVERR + DECERR Stress -----
        p_sequencer.sb_vif.tb_mode_dma = 1'b0;
        p_sequencer.sb_vif.tb_use_bram = 1'b0;
        p_sequencer.sb_vif.arb_mode    = 1'b0;
        p_sequencer.s0_cfg.slverr_pct  = 45;
        p_sequencer.s1_cfg.slverr_pct  = 45;

        `uvm_info("VSEQ", "=== axi_error_injection_vseq Part A: Crossbar SLVERR Stress ===", UVM_LOW)

        // Drive explicit sweeps per (target x stall_bin) on both masters to guarantee >= 98% cross coverage
        fork
            begin : m0_sweep
                axi_target_e tgts[3] = '{AXI_TGT_M0, AXI_TGT_M1, AXI_TGT_DECERR};
                foreach (tgts[t]) begin
                    for (int sb = 0; sb < 3; sb++) begin
                        s0_err_seq = axi_rand_traffic_seq::type_id::create($sformatf("m0_e_%0d_%0d", t, sb));
                        s0_err_seq.num_txns      = 24;
                        s0_err_seq.use_fixed_tgt = 1'b1;
                        s0_err_seq.fixed_tgt     = tgts[t];
                        s0_err_seq.use_stall_bin = 1'b1;
                        s0_err_seq.stall_bin     = sb;
                        s0_err_seq.start(p_sequencer.m0_sqr);
                    end
                end
            end
            begin : m1_sweep
                axi_target_e tgts[3] = '{AXI_TGT_M0, AXI_TGT_M1, AXI_TGT_DECERR};
                foreach (tgts[t]) begin
                    for (int sb = 0; sb < 3; sb++) begin
                        s1_err_seq = axi_rand_traffic_seq::type_id::create($sformatf("m1_e_%0d_%0d", t, sb));
                        s1_err_seq.num_txns      = 24;
                        s1_err_seq.use_fixed_tgt = 1'b1;
                        s1_err_seq.fixed_tgt     = tgts[t];
                        s1_err_seq.use_stall_bin = 1'b1;
                        s1_err_seq.stall_bin     = sb;
                        s1_err_seq.start(p_sequencer.m1_sqr);
                    end
                end
            end
        join

        // ----- Part B: Deterministic Mid-DMA SLVERR Injection -----
        p_sequencer.s0_cfg.slverr_pct     = 0;
        p_sequencer.s1_cfg.slverr_pct     = 0;
        p_sequencer.s0_cfg.slverr_addr_en = 1'b1;
        p_sequencer.s0_cfg.slverr_addr_lo = 32'h0000_2008; // 3rd payload word triggers SLVERR!
        p_sequencer.s0_cfg.slverr_addr_hi = 32'h0000_2008;

        p_sequencer.sb_vif.tb_mode_dma = 1'b1;
        p_sequencer.sb_vif.tb_use_bram = 1'b0; // Route M0 to reactive s0_agent for SLVERR injection
        `uvm_info("VSEQ", "=== axi_error_injection_vseq Part B: Mid-DMA SLVERR Injection ===", UVM_LOW)

        // Program 1 descriptor targeting 0x0000_2000 for 5 words (20 bytes)
        xbar_wr(p_sequencer.m0_sqr, 32'h0000_0200, 32'h0000_0000, resp, 0); // next = NULL
        xbar_wr(p_sequencer.m0_sqr, 32'h0000_0204, 32'h0000_2000, resp, 0); // dst
        xbar_wr(p_sequencer.m0_sqr, 32'h0000_0208, 32'd20,        resp, 0); // 5 words
        xbar_wr(p_sequencer.m0_sqr, 32'h0000_020C, 32'h0000_0003, resp, 0); // VALID | LAST

        xbar_wr(p_sequencer.m0_sqr, DMA_CUR_DESC, 32'h0000_0200, resp, 0);
        xbar_wr(p_sequencer.m0_sqr, DMA_CTRL,     32'h0000_0003, resp, 0); // IRQ_EN | START

        fork
            begin : err_stream
                axis_packet_seq pseq = axis_packet_seq::type_id::create("err_pkt");
                for (int w = 0; w < 5; w++) pseq.payload_q.push_back(32'hE000_0000 + w);
                pseq.max_bubble = 2;
                pseq.start(p_sequencer.axis_sqr);
            end
            begin : err_poll
                int polls = 0;
                while (!done && polls < 300) begin
                    xbar_rd(p_sequencer.m0_sqr, DMA_STATUS, rdata, resp, 0);
                    if (rdata[2] && !rdata[0]) done = 1'b1;
                    polls++;
                end
                if (!done) `uvm_error("ERR_INJ", "Timed out waiting for DMA ERR after SLVERR injection")
            end
        join

        // Verify DMA reported SLVERR gracefully without locking the bus
        xbar_rd(p_sequencer.m0_sqr, DMA_LASTRESP, rdata, resp, 0);
        if (rdata[1:0] !== 2'b10) begin
            `uvm_error("ERR_INJ", $sformatf("Expected DMA LAST_RESP=SLVERR (10), got %b", rdata[1:0]))
        end
        if (p_sequencer.sb_vif.dma_irq !== 1'b1) begin
            `uvm_error("ERR_INJ", "Expected dma_irq == 1 on DMA SLVERR")
        end
        xbar_rd(p_sequencer.m0_sqr, 32'h0000_020C, rdata, resp, 0);
        if (!rdata[17] || rdata[16]) begin
            `uvm_error("ERR_INJ", $sformatf("Expected BD ERR=1/DONE=0 writeback, got 0x%08h", rdata))
        end

        // Disable SLVERR injection, soft-reset DMA, and verify bus stays healthy
        p_sequencer.s0_cfg.slverr_addr_en = 1'b0;
        xbar_wr(p_sequencer.m0_sqr, DMA_CTRL, 32'h0000_0004, resp, 0); // SOFT_RST
        xbar_wr(p_sequencer.m0_sqr, 32'h0000_0300, 32'h1122_3344, resp, 0);
        xbar_rd(p_sequencer.m0_sqr, 32'h0000_0300, rdata, resp, 0);
        if (resp != AXI_RESP_OKAY || rdata !== 32'h1122_3344) begin
            `uvm_error("ERR_INJ", "Post-SLVERR recovery read/write failed!")
        end
        `uvm_info("ERR_INJ", "PASSED: Mid-DMA SLVERR handled gracefully with zero bus lockup", UVM_LOW)
    endtask

endclass : axi_error_injection_vseq
