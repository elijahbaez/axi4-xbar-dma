//==============================================================================
// File: axi_seq_item.sv
// Description: Constrained-random AXI4-Lite & AXI4-Stream UVM sequence items,
//              plus shared configuration/enums for the verification environment.
//==============================================================================

typedef enum bit [1:0] {
    AXI_TGT_M0     = 2'd0,
    AXI_TGT_M1     = 2'd1,
    AXI_TGT_DECERR = 2'd2
} axi_target_e;

typedef enum bit {
    AXI_OP_RD = 1'b0,
    AXI_OP_WR = 1'b1
} axi_op_e;

typedef enum bit [1:0] {
    AXI_RESP_OKAY   = 2'b00,
    AXI_RESP_EXOKAY = 2'b01,
    AXI_RESP_SLVERR = 2'b10,
    AXI_RESP_DECERR = 2'b11
} axi_resp_e;

//------------------------------------------------------------------------------
// AXI4-Lite Transaction Item
//------------------------------------------------------------------------------
class axi_seq_item extends uvm_sequence_item;

    rand bit [31:0]   addr;
    rand bit [2:0]    prot;
    rand bit [31:0]   wdata;
    rand bit [3:0]    wstrb;
    rand axi_op_e     op;
    rand axi_target_e target_slave;
    rand int unsigned resp_ready_delay; // 0..15 wait cycles on BREADY / RREADY
    rand int          aw_w_skew;        // <0: W before AW, 0: same cycle, >0: AW before W

    // Response / observed fields (populated by driver/monitor)
    bit [31:0]   rdata;
    axi_resp_e   resp;
    bit          master_id;             // 0 = S0, 1 = S1
    int unsigned resp_stall_cycles;     // Observed cycles *VALID && !*READY
    bit          is_slave_side;

    constraint c_default_prot  { prot == 3'b000; }
    constraint c_default_wstrb { wstrb inside {4'hF, 4'h3, 4'hC, 4'h1, 4'h2, 4'h4, 4'h8}; }
    constraint c_word_aligned  { addr[1:0] == 2'b00; }
    constraint c_ready_delay   { resp_ready_delay inside {[0:15]}; }
    constraint c_aw_w_skew     { aw_w_skew inside {[-2:2]}; }

    constraint c_target_addr {
        if (target_slave == AXI_TGT_M0) {
            addr inside {[32'h0000_0000 : 32'h0000_FFFC]};
        } else if (target_slave == AXI_TGT_M1) {
            addr inside {[32'h4000_0000 : 32'h4000_0FFC]};
        } else {
            !(addr inside {[32'h0000_0000 : 32'h0000_FFFF]});
            !(addr inside {[32'h4000_0000 : 32'h4000_0FFF]});
        }
    }

    `uvm_object_utils_begin(axi_seq_item)
        `uvm_field_int(addr,              UVM_ALL_ON | UVM_HEX)
        `uvm_field_int(prot,              UVM_ALL_ON)
        `uvm_field_int(wdata,             UVM_ALL_ON | UVM_HEX)
        `uvm_field_int(wstrb,             UVM_ALL_ON | UVM_HEX)
        `uvm_field_enum(axi_op_e,     op,           UVM_ALL_ON)
        `uvm_field_enum(axi_target_e, target_slave, UVM_ALL_ON)
        `uvm_field_int(resp_ready_delay,  UVM_ALL_ON | UVM_DEC)
        `uvm_field_int(aw_w_skew,         UVM_ALL_ON | UVM_DEC)
        `uvm_field_int(rdata,             UVM_ALL_ON | UVM_HEX)
        `uvm_field_enum(axi_resp_e,   resp,         UVM_ALL_ON)
        `uvm_field_int(master_id,         UVM_ALL_ON)
        `uvm_field_int(resp_stall_cycles, UVM_ALL_ON | UVM_DEC)
        `uvm_field_int(is_slave_side,     UVM_ALL_ON)
    `uvm_object_utils_end

    function new(string name = "axi_seq_item");
        super.new(name);
    endfunction

    static function axi_target_e decode_target(bit [31:0] a);
        if ((a & 32'hFFFF_0000) == 32'h0000_0000) return AXI_TGT_M0;
        if ((a & 32'hFFFF_F000) == 32'h4000_0000) return AXI_TGT_M1;
        return AXI_TGT_DECERR;
    endfunction

    function string convert2string();
        return $sformatf("M%0d %s tgt=%s addr=0x%08h wdata=0x%08h rdata=0x%08h resp=%s stall=%0d",
                         master_id, op.name(), target_slave.name(), addr, wdata, rdata,
                         resp.name(), resp_stall_cycles);
    endfunction

endclass : axi_seq_item

//------------------------------------------------------------------------------
// AXI4-Stream Beat Item
//------------------------------------------------------------------------------
class axis_seq_item extends uvm_sequence_item;

    rand bit [31:0]   tdata;
    rand bit [3:0]    tkeep;
    rand bit          tlast;
    rand int unsigned bubble_cycles; // Idle cycles before driving TVALID

    constraint c_keep   { tkeep == 4'hF; }
    constraint c_bubble { bubble_cycles inside {[0:4]}; }

    `uvm_object_utils_begin(axis_seq_item)
        `uvm_field_int(tdata,         UVM_ALL_ON | UVM_HEX)
        `uvm_field_int(tkeep,         UVM_ALL_ON | UVM_HEX)
        `uvm_field_int(tlast,         UVM_ALL_ON)
        `uvm_field_int(bubble_cycles, UVM_ALL_ON | UVM_DEC)
    `uvm_object_utils_end

    function new(string name = "axis_seq_item");
        super.new(name);
    endfunction

endclass : axis_seq_item

//------------------------------------------------------------------------------
// Reactive AXI4-Lite Slave Configuration
//------------------------------------------------------------------------------
class axi_slave_cfg extends uvm_object;

    int unsigned min_ready_delay = 0;
    int unsigned max_ready_delay = 3;
    int unsigned min_resp_delay  = 0;
    int unsigned max_resp_delay  = 3;
    int unsigned slverr_pct      = 0;

    // Optional deterministic SLVERR injection match
    bit          slverr_addr_en   = 1'b0;
    bit [31:0]   slverr_addr_lo   = 32'h0;
    bit [31:0]   slverr_addr_hi   = 32'h0;

    `uvm_object_utils(axi_slave_cfg)

    function new(string name = "axi_slave_cfg");
        super.new(name);
    endfunction

endclass : axi_slave_cfg

//------------------------------------------------------------------------------
// Environment Control Interface Wrapper (for TB mode mux, arb_mode, IRQ)
//------------------------------------------------------------------------------
class tb_ctrl_proxy extends uvm_object;
    `uvm_object_utils(tb_ctrl_proxy)

    function new(string name = "tb_ctrl_proxy");
        super.new(name);
    endfunction
endclass : tb_ctrl_proxy
