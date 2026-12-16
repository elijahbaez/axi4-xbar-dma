//==============================================================================
// File: axis_source_agent.sv
// Description: Active AXI4-Stream packet driver with randomized TVALID bubbles
//              + Monitor (operates in 66.67 MHz s_axis_aclk domain).
//==============================================================================

class axis_source_driver extends uvm_driver #(axis_seq_item);
    `uvm_component_utils(axis_source_driver)

    virtual axi4_stream_if vif;

    function new(string name = "axis_source_driver", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db #(virtual axi4_stream_if)::get(this, "", "vif", vif)) begin
            `uvm_fatal("NOVIF", $sformatf("axis_source_driver(%s): missing vif", get_full_name()))
        end
    endfunction

    task automatic reset_outputs();
        vif.tdata  <= '0;
        vif.tkeep  <= '0;
        vif.tlast  <= 1'b0;
        vif.tvalid <= 1'b0;
    endtask

    task run_phase(uvm_phase phase);
        axis_seq_item req;
        reset_outputs();
        wait (vif.aresetn === 1'b1);
        @(posedge vif.aclk);

        forever begin
            seq_item_port.get_next_item(req);
            repeat (req.bubble_cycles) @(posedge vif.aclk);
            vif.tdata  <= req.tdata;
            vif.tkeep  <= req.tkeep;
            vif.tlast  <= req.tlast;
            vif.tvalid <= 1'b1;
            do @(posedge vif.aclk); while (!vif.tready);
            vif.tvalid <= 1'b0;
            vif.tlast  <= 1'b0;
            seq_item_port.item_done();
        end
    endtask

endclass : axis_source_driver

class axis_monitor extends uvm_monitor;
    `uvm_component_utils(axis_monitor)

    virtual axi4_stream_if vif;
    uvm_analysis_port #(axis_seq_item) ap;

    function new(string name = "axis_monitor", uvm_component parent = null);
        super.new(name, parent);
        ap = new("ap", this);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db #(virtual axi4_stream_if)::get(this, "", "vif", vif)) begin
            `uvm_fatal("NOVIF", $sformatf("axis_monitor(%s): missing vif", get_full_name()))
        end
    endfunction

    task run_phase(uvm_phase phase);
        forever begin
            @(posedge vif.aclk);
            if (vif.aresetn && vif.tvalid && vif.tready) begin
                axis_seq_item tr = axis_seq_item::type_id::create("axis_tr");
                tr.tdata = vif.tdata;
                tr.tkeep = vif.tkeep;
                tr.tlast = vif.tlast;
                ap.write(tr);
            end
        end
    endtask

endclass : axis_monitor

class axis_source_agent extends uvm_agent;
    `uvm_component_utils(axis_source_agent)

    uvm_sequencer #(axis_seq_item)     sqr;
    axis_source_driver                 drv;
    axis_monitor                       mon;
    uvm_analysis_port #(axis_seq_item) ap;

    function new(string name = "axis_source_agent", uvm_component parent = null);
        super.new(name, parent);
        ap = new("ap", this);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        mon = axis_monitor::type_id::create("mon", this);
        if (get_is_active() == UVM_ACTIVE) begin
            sqr = uvm_sequencer #(axis_seq_item)::type_id::create("sqr", this);
            drv = axis_source_driver::type_id::create("drv", this);
        end
    endfunction

    function void connect_phase(uvm_phase phase);
        super.connect_phase(phase);
        mon.ap.connect(ap);
        if (get_is_active() == UVM_ACTIVE) begin
            drv.seq_item_port.connect(sqr.seq_item_export);
        end
    endfunction

endclass : axis_source_agent
