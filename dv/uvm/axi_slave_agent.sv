//==============================================================================
// File: axi_slave_agent.sv
// Description: Reactive AXI4-Lite Slave Responder with randomized ready
//              delays, randomized response delays, backing memory, and
//              probabilistic or address-matched SLVERR injection.
//==============================================================================

class axi_slave_responder extends uvm_component;
    `uvm_component_utils(axi_slave_responder)

    virtual axi4_lite_if vif;
    axi_slave_cfg        cfg;
    bit [31:0]           mem[bit [31:0]];

    function new(string name = "axi_slave_responder", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db #(virtual axi4_lite_if)::get(this, "", "vif", vif)) begin
            `uvm_fatal("NOVIF", $sformatf("axi_slave_responder(%s): missing vif", get_full_name()))
        end
        if (!uvm_config_db #(axi_slave_cfg)::get(this, "", "cfg", cfg)) begin
            cfg = axi_slave_cfg::type_id::create("cfg");
        end
    endfunction

    function void reset_outputs();
        vif.awready <= 1'b0;
        vif.wready  <= 1'b0;
        vif.bresp   <= 2'b00;
        vif.bvalid  <= 1'b0;
        vif.arready <= 1'b0;
        vif.rdata   <= '0;
        vif.rresp   <= 2'b00;
        vif.rvalid  <= 1'b0;
    endfunction

    function bit should_slverr(bit [31:0] addr);
        if (cfg.slverr_addr_en && (addr >= cfg.slverr_addr_lo) && (addr <= cfg.slverr_addr_hi)) begin
            return 1'b1;
        end
        if (cfg.slverr_pct > 0) begin
            return ($urandom_range(0, 99) < cfg.slverr_pct);
        end
        return 1'b0;
    endfunction

    task automatic write_channel_proc();
        bit [31:0] aw_addr;
        bit [31:0] w_data;
        bit [3:0]  w_strb;
        bit        aw_got, w_got;
        int        dly;
        bit [31:0] cur_word;

        forever begin
            aw_got = 1'b0;
            w_got  = 1'b0;

            // Accept AW and W independently with randomized ready delays
            fork
                begin
                    dly = $urandom_range(cfg.min_ready_delay, cfg.max_ready_delay);
                    repeat (dly) @(posedge vif.aclk);
                    vif.awready <= 1'b1;
                    do @(posedge vif.aclk); while (!vif.awvalid);
                    aw_addr = vif.awaddr;
                    aw_got  = 1'b1;
                    vif.awready <= 1'b0;
                end
                begin
                    dly = $urandom_range(cfg.min_ready_delay, cfg.max_ready_delay);
                    repeat (dly) @(posedge vif.aclk);
                    vif.wready <= 1'b1;
                    do @(posedge vif.aclk); while (!vif.wvalid);
                    w_data = vif.wdata;
                    w_strb = vif.wstrb;
                    w_got  = 1'b1;
                    vif.wready <= 1'b0;
                end
            join

            // Randomized response latency
            dly = $urandom_range(cfg.min_resp_delay, cfg.max_resp_delay);
            repeat (dly) @(posedge vif.aclk);

            if (should_slverr(aw_addr)) begin
                vif.bresp <= 2'b10; // SLVERR
            end else begin
                cur_word = mem.exists({aw_addr[31:2], 2'b00}) ? mem[{aw_addr[31:2], 2'b00}] : 32'h0;
                for (int b = 0; b < 4; b++) begin
                    if (w_strb[b]) cur_word[b*8 +: 8] = w_data[b*8 +: 8];
                end
                mem[{aw_addr[31:2], 2'b00}] = cur_word;
                vif.bresp <= 2'b00; // OKAY
            end

            vif.bvalid <= 1'b1;
            do @(posedge vif.aclk); while (!vif.bready);
            vif.bvalid <= 1'b0;
        end
    endtask

    task automatic read_channel_proc();
        bit [31:0] ar_addr;
        int        dly;

        forever begin
            dly = $urandom_range(cfg.min_ready_delay, cfg.max_ready_delay);
            repeat (dly) @(posedge vif.aclk);
            vif.arready <= 1'b1;
            do @(posedge vif.aclk); while (!vif.arvalid);
            ar_addr = vif.araddr;
            vif.arready <= 1'b0;

            dly = $urandom_range(cfg.min_resp_delay, cfg.max_resp_delay);
            repeat (dly) @(posedge vif.aclk);

            if (should_slverr(ar_addr)) begin
                vif.rdata <= 32'hBAD0_E440;
                vif.rresp <= 2'b10; // SLVERR
            end else begin
                vif.rdata <= mem.exists({ar_addr[31:2], 2'b00}) ? mem[{ar_addr[31:2], 2'b00}] : (ar_addr ^ 32'hA5A5_5A5A);
                vif.rresp <= 2'b00; // OKAY
            end

            vif.rvalid <= 1'b1;
            do @(posedge vif.aclk); while (!vif.rready);
            vif.rvalid <= 1'b0;
        end
    endtask

    task run_phase(uvm_phase phase);
        reset_outputs();
        forever begin
            wait (vif.aresetn === 1'b1);
            @(posedge vif.aclk);
            fork
                write_channel_proc();
                read_channel_proc();
                begin
                    wait (vif.aresetn === 1'b0);
                end
            join_any
            disable fork;
            reset_outputs();
        end
    endtask

endclass : axi_slave_responder

//------------------------------------------------------------------------------
// AXI4-Lite Slave Agent (Reactive Responder + Monitor)
//------------------------------------------------------------------------------
class axi_slave_agent extends uvm_agent;
    `uvm_component_utils(axi_slave_agent)

    axi_slave_responder               rsp;
    axi_monitor                       mon;
    uvm_analysis_port #(axi_seq_item) ap;

    function new(string name = "axi_slave_agent", uvm_component parent = null);
        super.new(name, parent);
        ap = new("ap", this);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        mon = axi_monitor::type_id::create("mon", this);
        if (get_is_active() == UVM_ACTIVE) begin
            rsp = axi_slave_responder::type_id::create("rsp", this);
        end
    endfunction

    function void connect_phase(uvm_phase phase);
        super.connect_phase(phase);
        mon.ap.connect(ap);
    endfunction

endclass : axi_slave_agent
