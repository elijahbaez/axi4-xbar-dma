//==============================================================================
// File: axi_master_agent.sv
// Description: Active AXI4-Lite Master Driver (independent AW/W/B and AR/R
//              channels, skewed AW/W arrival, randomized BREADY/RREADY stalls)
//              + Passive AXI4-Lite Protocol Monitor + Agent.
//==============================================================================

class axi_master_driver extends uvm_driver #(axi_seq_item);
    `uvm_component_utils(axi_master_driver)

    virtual axi4_lite_if vif;
    bit master_id = 1'b0;

    function new(string name = "axi_master_driver", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db #(virtual axi4_lite_if)::get(this, "", "vif", vif)) begin
            `uvm_fatal("NOVIF", $sformatf("axi_master_driver(%s): missing vif", get_full_name()))
        end
        void'(uvm_config_db #(bit)::get(this, "", "master_id", master_id));
    endfunction

    task automatic reset_outputs();
        vif.awaddr  <= '0;
        vif.awprot  <= '0;
        vif.awvalid <= 1'b0;
        vif.wdata   <= '0;
        vif.wstrb   <= '0;
        vif.wvalid  <= 1'b0;
        vif.bready  <= 1'b0;
        vif.araddr  <= '0;
        vif.arprot  <= '0;
        vif.arvalid <= 1'b0;
        vif.rready  <= 1'b0;
    endtask

    task automatic drive_write(axi_seq_item tr);
        int aw_delay = (tr.aw_w_skew < 0) ? -tr.aw_w_skew : 0;
        int w_delay  = (tr.aw_w_skew > 0) ?  tr.aw_w_skew : 0;

        fork
            begin : drv_aw
                repeat (aw_delay) @(posedge vif.aclk);
                vif.awaddr  <= tr.addr;
                vif.awprot  <= tr.prot;
                vif.awvalid <= 1'b1;
                do @(posedge vif.aclk); while (!vif.awready);
                vif.awvalid <= 1'b0;
            end
            begin : drv_w
                repeat (w_delay) @(posedge vif.aclk);
                vif.wdata  <= tr.wdata;
                vif.wstrb  <= tr.wstrb;
                vif.wvalid <= 1'b1;
                do @(posedge vif.aclk); while (!vif.wready);
                vif.wvalid <= 1'b0;
            end
        join

        // Apply exact BREADY backpressure (0..15 cycles of bvalid && !bready)
        if (tr.resp_ready_delay == 0) begin
            vif.bready <= 1'b1;
            do @(posedge vif.aclk); while (!vif.bvalid);
        end else begin
            vif.bready <= 1'b0;
            do @(posedge vif.aclk); while (!vif.bvalid);
            repeat (tr.resp_ready_delay - 1) @(posedge vif.aclk);
            vif.bready <= 1'b1;
            do @(posedge vif.aclk); while (!vif.bvalid);
        end
        tr.resp = axi_resp_e'(vif.bresp);
        vif.bready <= 1'b0;
    endtask

    task automatic drive_read(axi_seq_item tr);
        vif.araddr  <= tr.addr;
        vif.arprot  <= tr.prot;
        vif.arvalid <= 1'b1;
        do @(posedge vif.aclk); while (!vif.arready);
        vif.arvalid <= 1'b0;

        // Apply exact RREADY backpressure (0..15 cycles of rvalid && !rready)
        if (tr.resp_ready_delay == 0) begin
            vif.rready <= 1'b1;
            do @(posedge vif.aclk); while (!vif.rvalid);
        end else begin
            vif.rready <= 1'b0;
            do @(posedge vif.aclk); while (!vif.rvalid);
            repeat (tr.resp_ready_delay - 1) @(posedge vif.aclk);
            vif.rready <= 1'b1;
            do @(posedge vif.aclk); while (!vif.rvalid);
        end
        tr.rdata = vif.rdata;
        tr.resp  = axi_resp_e'(vif.rresp);
        vif.rready <= 1'b0;
    endtask

    task run_phase(uvm_phase phase);
        axi_seq_item req;
        reset_outputs();
        wait (vif.aresetn === 1'b1);
        @(posedge vif.aclk);

        forever begin
            seq_item_port.get_next_item(req);
            if (!vif.aresetn) begin
                reset_outputs();
                wait (vif.aresetn === 1'b1);
                @(posedge vif.aclk);
            end
            if (req.op == AXI_OP_WR) begin
                drive_write(req);
            end else begin
                drive_read(req);
            end
            seq_item_port.item_done();
        end
    endtask

endclass : axi_master_driver

//------------------------------------------------------------------------------
// Reusable Passive AXI4-Lite Monitor (works on S0, S1, M0, or M1 ports)
//------------------------------------------------------------------------------
class axi_monitor extends uvm_monitor;
    `uvm_component_utils(axi_monitor)

    virtual axi4_lite_if vif;
    uvm_analysis_port #(axi_seq_item) ap;
    bit master_id     = 1'b0;
    bit is_slave_side = 1'b0;

    // Pending queues to pair AW/W (in any arrival order) with B, and AR with R
    bit [31:0] aw_addr_q[$];
    bit [2:0]  aw_prot_q[$];
    bit [31:0] w_data_q[$];
    bit [3:0]  w_strb_q[$];
    bit [31:0] ar_addr_q[$];
    bit [2:0]  ar_prot_q[$];

    function new(string name = "axi_monitor", uvm_component parent = null);
        super.new(name, parent);
        ap = new("ap", this);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db #(virtual axi4_lite_if)::get(this, "", "vif", vif)) begin
            `uvm_fatal("NOVIF", $sformatf("axi_monitor(%s): missing vif", get_full_name()))
        end
        void'(uvm_config_db #(bit)::get(this, "", "master_id", master_id));
        void'(uvm_config_db #(bit)::get(this, "", "is_slave_side", is_slave_side));
    endfunction

    task run_phase(uvm_phase phase);
        int unsigned b_stall_cnt = 0;
        int unsigned r_stall_cnt = 0;

        forever begin
            @(posedge vif.aclk);
            if (!vif.aresetn) begin
                aw_addr_q.delete();
                aw_prot_q.delete();
                w_data_q.delete();
                w_strb_q.delete();
                ar_addr_q.delete();
                ar_prot_q.delete();
                b_stall_cnt = 0;
                r_stall_cnt = 0;
            end else begin
                if (vif.awvalid && vif.awready) begin
                    aw_addr_q.push_back(vif.awaddr);
                    aw_prot_q.push_back(vif.awprot);
                end
                if (vif.wvalid && vif.wready) begin
                    w_data_q.push_back(vif.wdata);
                    w_strb_q.push_back(vif.wstrb);
                end
                if (vif.arvalid && vif.arready) begin
                    ar_addr_q.push_back(vif.araddr);
                    ar_prot_q.push_back(vif.arprot);
                end

                // Track B-channel backpressure stall cycles
                if (vif.bvalid && !vif.bready) begin
                    b_stall_cnt++;
                end else if (vif.bvalid && vif.bready) begin
                    axi_seq_item tr = axi_seq_item::type_id::create("wr_tr");
                    tr.op                = AXI_OP_WR;
                    tr.master_id         = master_id;
                    tr.is_slave_side     = is_slave_side;
                    tr.addr              = (aw_addr_q.size() > 0) ? aw_addr_q.pop_front() : 32'h0;
                    tr.prot              = (aw_prot_q.size() > 0) ? aw_prot_q.pop_front() : 3'h0;
                    tr.wdata             = (w_data_q.size()  > 0) ? w_data_q.pop_front()  : 32'h0;
                    tr.wstrb             = (w_strb_q.size()  > 0) ? w_strb_q.pop_front()  : 4'h0;
                    tr.resp              = axi_resp_e'(vif.bresp);
                    tr.target_slave      = axi_seq_item::decode_target(tr.addr);
                    tr.resp_stall_cycles = b_stall_cnt;
                    b_stall_cnt          = 0;
                    ap.write(tr);
                end else begin
                    b_stall_cnt = 0;
                end

                // Track R-channel backpressure stall cycles
                if (vif.rvalid && !vif.rready) begin
                    r_stall_cnt++;
                end else if (vif.rvalid && vif.rready) begin
                    axi_seq_item tr = axi_seq_item::type_id::create("rd_tr");
                    tr.op                = AXI_OP_RD;
                    tr.master_id         = master_id;
                    tr.is_slave_side     = is_slave_side;
                    tr.addr              = (ar_addr_q.size() > 0) ? ar_addr_q.pop_front() : 32'h0;
                    tr.prot              = (ar_prot_q.size() > 0) ? ar_prot_q.pop_front() : 3'h0;
                    tr.rdata             = vif.rdata;
                    tr.resp              = axi_resp_e'(vif.rresp);
                    tr.target_slave      = axi_seq_item::decode_target(tr.addr);
                    tr.resp_stall_cycles = r_stall_cnt;
                    r_stall_cnt          = 0;
                    ap.write(tr);
                end else begin
                    r_stall_cnt = 0;
                end
            end
        end
    endtask

endclass : axi_monitor

//------------------------------------------------------------------------------
// AXI4-Lite Master Agent
//------------------------------------------------------------------------------
class axi_master_agent extends uvm_agent;
    `uvm_component_utils(axi_master_agent)

    uvm_sequencer #(axi_seq_item) sqr;
    axi_master_driver             drv;
    axi_monitor                   mon;
    uvm_analysis_port #(axi_seq_item) ap;

    function new(string name = "axi_master_agent", uvm_component parent = null);
        super.new(name, parent);
        ap = new("ap", this);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        mon = axi_monitor::type_id::create("mon", this);
        if (get_is_active() == UVM_ACTIVE) begin
            sqr = uvm_sequencer #(axi_seq_item)::type_id::create("sqr", this);
            drv = axi_master_driver::type_id::create("drv", this);
        end
    endfunction

    function void connect_phase(uvm_phase phase);
        super.connect_phase(phase);
        mon.ap.connect(ap);
        if (get_is_active() == UVM_ACTIVE) begin
            drv.seq_item_port.connect(sqr.seq_item_export);
        end
    endfunction

endclass : axi_master_agent
