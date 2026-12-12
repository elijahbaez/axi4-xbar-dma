//==============================================================================
// File: axi4_lite_sva.sv
// Description: Reusable AMBA AXI4-Lite protocol assertion module.
//              Bindable to any master or slave port (S0, S1, M0, M1).
//              Supports both concurrent SVA (Vivado xsim / Verilator) and
//              immediate formal assertions (`ifdef FORMAL for Yosys/SBY).
//==============================================================================
`timescale 1ns/1ps

module axi4_lite_sva #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32,
    parameter     PORT_NAME  = "AXI4L"
) (
    input logic                    aclk,
    input logic                    aresetn,

    input logic [ADDR_WIDTH-1:0]   awaddr,
    input logic [2:0]              awprot,
    input logic                    awvalid,
    input logic                    awready,

    input logic [DATA_WIDTH-1:0]   wdata,
    input logic [DATA_WIDTH/8-1:0] wstrb,
    input logic                    wvalid,
    input logic                    wready,

    input logic [1:0]              bresp,
    input logic                    bvalid,
    input logic                    bready,

    input logic [ADDR_WIDTH-1:0]   araddr,
    input logic [2:0]              arprot,
    input logic                    arvalid,
    input logic                    arready,

    input logic [DATA_WIDTH-1:0]   rdata,
    input logic [1:0]              rresp,
    input logic                    rvalid,
    input logic                    rready
);

`ifdef FORMAL
    //--------------------------------------------------------------------------
    // Formal-friendly immediate assertions (Yosys 0.72 / SymbiYosys)
    //--------------------------------------------------------------------------
    logic f_past_valid;
    initial f_past_valid = 1'b0;

    always @(posedge aclk) begin
        f_past_valid <= 1'b1;
        if (!aresetn) begin
            f_past_valid <= 1'b0;
        end else if (f_past_valid) begin
            // Write Address stability
            if ($past(awvalid) && !$past(awready)) begin
                assert(awvalid);
                assert(awaddr == $past(awaddr));
                assert(awprot == $past(awprot));
            end
            // Write Data stability
            if ($past(wvalid) && !$past(wready)) begin
                assert(wvalid);
                assert(wdata == $past(wdata));
                assert(wstrb == $past(wstrb));
            end
            // Write Response stability
            if ($past(bvalid) && !$past(bready)) begin
                assert(bvalid);
                assert(bresp == $past(bresp));
            end
            // Read Address stability
            if ($past(arvalid) && !$past(arready)) begin
                assert(arvalid);
                assert(araddr == $past(araddr));
                assert(arprot == $past(arprot));
            end
            // Read Data stability
            if ($past(rvalid) && !$past(rready)) begin
                assert(rvalid);
                assert(rdata == $past(rdata));
                assert(rresp == $past(rresp));
            end
        end
    end

`else
    //--------------------------------------------------------------------------
    // Concurrent SVA for Simulation (Vivado xsim / Verilator)
    //--------------------------------------------------------------------------

    // 1. Write Address Channel Stability
    property p_awvalid_stable;
        @(posedge aclk) disable iff (!aresetn)
        (awvalid && !awready) |=> awvalid;
    endproperty
    AST_AWVALID_STABLE: assert property (p_awvalid_stable)
        else $error("[AXI4L_SVA:%s] AST_AWVALID_STABLE violated", PORT_NAME);

    property p_awaddr_stable;
        @(posedge aclk) disable iff (!aresetn)
        (awvalid && !awready) |=> ($stable(awaddr) && $stable(awprot));
    endproperty
    AST_AWADDR_STABLE: assert property (p_awaddr_stable)
        else $error("[AXI4L_SVA:%s] AST_AWADDR_STABLE violated", PORT_NAME);

    // 2. Write Data Channel Stability
    property p_wvalid_stable;
        @(posedge aclk) disable iff (!aresetn)
        (wvalid && !wready) |=> wvalid;
    endproperty
    AST_WVALID_STABLE: assert property (p_wvalid_stable)
        else $error("[AXI4L_SVA:%s] AST_WVALID_STABLE violated", PORT_NAME);

    property p_wdata_stable;
        @(posedge aclk) disable iff (!aresetn)
        (wvalid && !wready) |=> ($stable(wdata) && $stable(wstrb));
    endproperty
    AST_WDATA_STABLE: assert property (p_wdata_stable)
        else $error("[AXI4L_SVA:%s] AST_WDATA_STABLE violated", PORT_NAME);

    // 3. Write Response Channel Stability
    property p_bvalid_stable;
        @(posedge aclk) disable iff (!aresetn)
        (bvalid && !bready) |=> bvalid;
    endproperty
    AST_BVALID_STABLE: assert property (p_bvalid_stable)
        else $error("[AXI4L_SVA:%s] AST_BVALID_STABLE violated", PORT_NAME);

    property p_bresp_stable;
        @(posedge aclk) disable iff (!aresetn)
        (bvalid && !bready) |=> $stable(bresp);
    endproperty
    AST_BRESP_STABLE: assert property (p_bresp_stable)
        else $error("[AXI4L_SVA:%s] AST_BRESP_STABLE violated", PORT_NAME);

    // 4. Read Address Channel Stability
    property p_arvalid_stable;
        @(posedge aclk) disable iff (!aresetn)
        (arvalid && !arready) |=> arvalid;
    endproperty
    AST_ARVALID_STABLE: assert property (p_arvalid_stable)
        else $error("[AXI4L_SVA:%s] AST_ARVALID_STABLE violated", PORT_NAME);

    property p_araddr_stable;
        @(posedge aclk) disable iff (!aresetn)
        (arvalid && !arready) |=> ($stable(araddr) && $stable(arprot));
    endproperty
    AST_ARADDR_STABLE: assert property (p_araddr_stable)
        else $error("[AXI4L_SVA:%s] AST_ARADDR_STABLE violated", PORT_NAME);

    // 5. Read Data Channel Stability
    property p_rvalid_stable;
        @(posedge aclk) disable iff (!aresetn)
        (rvalid && !rready) |=> rvalid;
    endproperty
    AST_RVALID_STABLE: assert property (p_rvalid_stable)
        else $error("[AXI4L_SVA:%s] AST_RVALID_STABLE violated", PORT_NAME);

    property p_rdata_stable;
        @(posedge aclk) disable iff (!aresetn)
        (rvalid && !rready) |=> ($stable(rdata) && $stable(rresp));
    endproperty
    AST_RDATA_STABLE: assert property (p_rdata_stable)
        else $error("[AXI4L_SVA:%s] AST_RDATA_STABLE violated", PORT_NAME);

    // 6. No X/Z on VALID or Associated Payload When VALID == 1
    property p_no_x_valid_ctrl;
        @(posedge aclk) disable iff (!aresetn)
        !$isunknown({awvalid, wvalid, bvalid, arvalid, rvalid});
    endproperty
    AST_NO_X_ON_VALID_CTRL: assert property (p_no_x_valid_ctrl)
        else $error("[AXI4L_SVA:%s] AST_NO_X_ON_VALID_CTRL violated", PORT_NAME);

    property p_no_x_aw;
        @(posedge aclk) disable iff (!aresetn)
        awvalid |-> !$isunknown({awaddr, awprot, awready});
    endproperty
    AST_NO_X_ON_AW_VALID: assert property (p_no_x_aw)
        else $error("[AXI4L_SVA:%s] AST_NO_X_ON_AW_VALID violated", PORT_NAME);

    property p_no_x_w;
        @(posedge aclk) disable iff (!aresetn)
        wvalid |-> !$isunknown({wdata, wstrb, wready});
    endproperty
    AST_NO_X_ON_W_VALID: assert property (p_no_x_w)
        else $error("[AXI4L_SVA:%s] AST_NO_X_ON_W_VALID violated", PORT_NAME);

    property p_no_x_b;
        @(posedge aclk) disable iff (!aresetn)
        bvalid |-> !$isunknown({bresp, bready});
    endproperty
    AST_NO_X_ON_B_VALID: assert property (p_no_x_b)
        else $error("[AXI4L_SVA:%s] AST_NO_X_ON_B_VALID violated", PORT_NAME);

    property p_no_x_ar;
        @(posedge aclk) disable iff (!aresetn)
        arvalid |-> !$isunknown({araddr, arprot, arready});
    endproperty
    AST_NO_X_ON_AR_VALID: assert property (p_no_x_ar)
        else $error("[AXI4L_SVA:%s] AST_NO_X_ON_AR_VALID violated", PORT_NAME);

    property p_no_x_r;
        @(posedge aclk) disable iff (!aresetn)
        rvalid |-> !$isunknown({rdata, rresp, rready});
    endproperty
    AST_NO_X_ON_R_VALID: assert property (p_no_x_r)
        else $error("[AXI4L_SVA:%s] AST_NO_X_ON_R_VALID violated", PORT_NAME);

    // 7. Reset check: all *VALID must be low during reset (after first edge)
    property p_reset_valid_low;
        @(posedge aclk)
        (!aresetn && $past(!aresetn)) |-> (!awvalid && !wvalid && !bvalid && !arvalid && !rvalid);
    endproperty
    AST_RESET_VALID_LOW: assert property (p_reset_valid_low)
        else $error("[AXI4L_SVA:%s] AST_RESET_VALID_LOW violated", PORT_NAME);

`endif

endmodule : axi4_lite_sva
