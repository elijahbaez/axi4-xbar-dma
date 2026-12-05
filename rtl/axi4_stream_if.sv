//==============================================================================
// File: axi4_stream_if.sv
// Description: Parameterized AMBA AXI4-Stream SystemVerilog Interface with
//              master, slave, and monitor modports.
//==============================================================================
`timescale 1ns/1ps

interface axi4_stream_if #(
    parameter int TDATA_WIDTH = 32
) (
    input logic aclk,
    input logic aresetn
);
    localparam int TKEEP_WIDTH = TDATA_WIDTH / 8;

    logic [TDATA_WIDTH-1:0] tdata;
    logic [TKEEP_WIDTH-1:0] tkeep;
    logic                   tvalid;
    logic                   tready;
    logic                   tlast;

    modport master (
        input  aclk, aresetn,
        output tdata, tkeep, tvalid, tlast,
        input  tready
    );

    modport slave (
        input  aclk, aresetn,
        input  tdata, tkeep, tvalid, tlast,
        output tready
    );

    modport monitor (
        input aclk, aresetn,
        input tdata, tkeep, tvalid, tready, tlast
    );

endinterface : axi4_stream_if
