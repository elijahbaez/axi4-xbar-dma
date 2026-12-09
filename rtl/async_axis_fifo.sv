//==============================================================================
// File: async_axis_fifo.sv
// Description: Dual-clock asynchronous AXI4-Stream FIFO using binary + Gray
//              code pointers with explicit ASYNC_REG 2-FF CDC synchronizers.
//              Default depth = 16 (ADDR_WIDTH = 4, pointer width = 5).
//==============================================================================
`timescale 1ns/1ps

module async_axis_fifo #(
    parameter int DATA_WIDTH = 32,
    parameter int ADDR_WIDTH = 4
) (
    // Write / Slave AXI4-Stream domain (e.g., 66.67 MHz)
    input  logic                    s_axis_aclk,
    input  logic                    s_axis_aresetn,
    input  logic [DATA_WIDTH-1:0]   s_axis_tdata,
    input  logic [DATA_WIDTH/8-1:0] s_axis_tkeep,
    input  logic                    s_axis_tlast,
    input  logic                    s_axis_tvalid,
    output logic                    s_axis_tready,

    // Read / Master AXI4-Stream domain (e.g., 100.00 MHz)
    input  logic                    m_axis_aclk,
    input  logic                    m_axis_aresetn,
    output logic [DATA_WIDTH-1:0]   m_axis_tdata,
    output logic [DATA_WIDTH/8-1:0] m_axis_tkeep,
    output logic                    m_axis_tlast,
    output logic                    m_axis_tvalid,
    input  logic                    m_axis_tready,

    // Domain-local status flags
    output logic                    s_fifo_full,
    output logic                    m_fifo_empty
);
    localparam int KEEP_WIDTH  = DATA_WIDTH / 8;
    localparam int DEPTH       = 1 << ADDR_WIDTH;
    localparam int PTR_WIDTH   = ADDR_WIDTH + 1;
    localparam int ENTRY_WIDTH = DATA_WIDTH + KEEP_WIDTH + 1;

    // Storage array (inferred as distributed LUTRAM for depth 16 on Artix-7)
    (* ram_style = "distributed" *) logic [ENTRY_WIDTH-1:0] mem [0:DEPTH-1];

    // Write-domain pointers
    logic [PTR_WIDTH-1:0] wr_ptr_bin_q,  wr_ptr_bin_next;
    logic [PTR_WIDTH-1:0] wr_ptr_gray_q, wr_ptr_gray_next;
    logic                 full_q,        full_next;

    // Read-domain pointers
    logic [PTR_WIDTH-1:0] rd_ptr_bin_q,  rd_ptr_bin_next;
    logic [PTR_WIDTH-1:0] rd_ptr_gray_q, rd_ptr_gray_next;
    logic                 empty_q,       empty_next;

    // Explicit 2-FF Gray-code synchronizers (marked ASYNC_REG for Vivado CDC)
    (* ASYNC_REG = "TRUE" *) logic [PTR_WIDTH-1:0] rd_ptr_gray_sync1_q, rd_ptr_gray_sync2_q;
    (* ASYNC_REG = "TRUE" *) logic [PTR_WIDTH-1:0] wr_ptr_gray_sync1_q, wr_ptr_gray_sync2_q;

    // Binary-to-Gray helper
    function automatic logic [PTR_WIDTH-1:0] bin2gray(input logic [PTR_WIDTH-1:0] b);
        bin2gray = (b >> 1) ^ b;
    endfunction

    // Handshake qualifiers
    logic wr_en;
    logic rd_en;

    assign s_fifo_full   = full_q;
    assign s_axis_tready = !full_q;
    assign wr_en         = s_axis_tvalid && !full_q;

    assign m_fifo_empty  = empty_q;
    assign m_axis_tvalid = !empty_q;
    assign rd_en         = !empty_q && m_axis_tready;

    //--------------------------------------------------------------------------
    // Write Clock Domain
    //--------------------------------------------------------------------------
    assign wr_ptr_bin_next  = wr_ptr_bin_q + {{(PTR_WIDTH-1){1'b0}}, wr_en};
    assign wr_ptr_gray_next = bin2gray(wr_ptr_bin_next);

    // Full when upper two Gray bits are inverted and remaining bits match
    assign full_next = (wr_ptr_gray_next == {
                            ~rd_ptr_gray_sync2_q[PTR_WIDTH-1:PTR_WIDTH-2],
                             rd_ptr_gray_sync2_q[PTR_WIDTH-3:0]
                       });

    always_ff @(posedge s_axis_aclk or negedge s_axis_aresetn) begin
        if (!s_axis_aresetn) begin
            wr_ptr_bin_q  <= '0;
            wr_ptr_gray_q <= '0;
            full_q        <= 1'b0;
        end else begin
            wr_ptr_bin_q  <= wr_ptr_bin_next;
            wr_ptr_gray_q <= wr_ptr_gray_next;
            full_q        <= full_next;
        end
    end

    // Memory write port (synchronous to s_axis_aclk)
    always_ff @(posedge s_axis_aclk) begin
        if (wr_en) begin
            mem[wr_ptr_bin_q[ADDR_WIDTH-1:0]] <= {s_axis_tlast, s_axis_tkeep, s_axis_tdata};
        end
    end

    // Synchronize read Gray pointer into write clock domain
    always_ff @(posedge s_axis_aclk or negedge s_axis_aresetn) begin
        if (!s_axis_aresetn) begin
            rd_ptr_gray_sync1_q <= '0;
            rd_ptr_gray_sync2_q <= '0;
        end else begin
            rd_ptr_gray_sync1_q <= rd_ptr_gray_q;
            rd_ptr_gray_sync2_q <= rd_ptr_gray_sync1_q;
        end
    end

    //--------------------------------------------------------------------------
    // Read Clock Domain
    //--------------------------------------------------------------------------
    assign rd_ptr_bin_next  = rd_ptr_bin_q + {{(PTR_WIDTH-1){1'b0}}, rd_en};
    assign rd_ptr_gray_next = bin2gray(rd_ptr_bin_next);
    assign empty_next       = (empty_q || rd_en) ? (rd_ptr_gray_next == wr_ptr_gray_sync2_q) : 1'b0;

    always_ff @(posedge m_axis_aclk or negedge m_axis_aresetn) begin
        if (!m_axis_aresetn) begin
            rd_ptr_bin_q  <= '0;
            rd_ptr_gray_q <= '0;
            empty_q       <= 1'b1;
        end else begin
            rd_ptr_bin_q  <= rd_ptr_bin_next;
            rd_ptr_gray_q <= rd_ptr_gray_next;
            empty_q       <= empty_next;
        end
    end

    // FWFT-style read output: mem[rd_ptr_bin_q] remains stable while !empty_q
    // and only advances on m_axis_tvalid && m_axis_tready.
    logic [ENTRY_WIDTH-1:0] rd_entry;
    assign rd_entry     = mem[rd_ptr_bin_q[ADDR_WIDTH-1:0]];
    assign m_axis_tdata = rd_entry[DATA_WIDTH-1:0];
    assign m_axis_tkeep = rd_entry[DATA_WIDTH + KEEP_WIDTH - 1 : DATA_WIDTH];
    assign m_axis_tlast = rd_entry[ENTRY_WIDTH-1];

    // Synchronize write Gray pointer into read clock domain
    always_ff @(posedge m_axis_aclk or negedge m_axis_aresetn) begin
        if (!m_axis_aresetn) begin
            wr_ptr_gray_sync1_q <= '0;
            wr_ptr_gray_sync2_q <= '0;
        end else begin
            wr_ptr_gray_sync1_q <= wr_ptr_gray_q;
            wr_ptr_gray_sync2_q <= wr_ptr_gray_sync1_q;
        end
    end

`ifdef FORMAL
    //--------------------------------------------------------------------------
    // Direct SVA & global-clock CDC proof inside module (Yosys does not
    // resolve hierarchical dot-refs into submodules).
    //--------------------------------------------------------------------------
    async_fifo_sva #(
        .DATA_WIDTH (DATA_WIDTH),
        .ADDR_WIDTH (ADDR_WIDTH)
    ) u_formal_fifo_sva (
        .s_axis_aclk    (s_axis_aclk),
        .s_axis_aresetn (s_axis_aresetn),
        .s_axis_tvalid  (s_axis_tvalid),
        .s_axis_tready  (s_axis_tready),
        .s_fifo_full    (s_fifo_full),
        .wr_ptr_bin_q   (wr_ptr_bin_q),
        .wr_ptr_gray_q  (wr_ptr_gray_q),

        .m_axis_aclk    (m_axis_aclk),
        .m_axis_aresetn (m_axis_aresetn),
        .m_axis_tdata   (m_axis_tdata),
        .m_axis_tkeep   (m_axis_tkeep),
        .m_axis_tlast   (m_axis_tlast),
        .m_axis_tvalid  (m_axis_tvalid),
        .m_axis_tready  (m_axis_tready),
        .m_fifo_empty   (m_fifo_empty),
        .rd_ptr_bin_q   (rd_ptr_bin_q),
        .rd_ptr_gray_q  (rd_ptr_gray_q)
    );

    (* anyconst *) logic [PTR_WIDTH-1:0] f_track_idx;
    logic [DATA_WIDTH-1:0] f_track_data;
    logic [KEEP_WIDTH-1:0] f_track_keep;
    logic                  f_track_last;
    logic                  f_track_written;
    logic                  f_track_checked;
    logic [PTR_WIDTH-1:0]  f_occ;

    initial begin
        f_track_written = 1'b0;
        f_track_checked = 1'b0;
    end

    assign f_occ = wr_ptr_bin_q - rd_ptr_bin_q;

`ifndef FORMAL_INDUCT
    // Sample tracked write word on exact write clock edge
    always_ff @(posedge s_axis_aclk or negedge s_axis_aresetn) begin
        if (!s_axis_aresetn) begin
            f_track_data    <= '0;
            f_track_keep    <= '0;
            f_track_last    <= 1'b0;
            f_track_written <= 1'b0;
        end else if (wr_en && (wr_ptr_bin_q == f_track_idx)) begin
            f_track_data    <= s_axis_tdata;
            f_track_keep    <= s_axis_tkeep;
            f_track_last    <= s_axis_tlast;
            f_track_written <= 1'b1;
        end
    end

    // Check tracked read word on exact read clock edge
    always_ff @(posedge m_axis_aclk or negedge m_axis_aresetn) begin
        if (!m_axis_aresetn) begin
            f_track_checked <= 1'b0;
        end else if (rd_en && (rd_ptr_bin_q == f_track_idx) && f_track_written && !f_track_checked) begin
            assert(m_axis_tdata == f_track_data);
            assert(m_axis_tkeep == f_track_keep);
            assert(m_axis_tlast == f_track_last);
            f_track_checked <= 1'b1;
        end
    end
`endif

    always @($global_clock) begin
        if (s_axis_aresetn && m_axis_aresetn) begin
`ifndef FORMAL_INDUCT
            // Global occupancy check (no overflow / no underflow)
            assert(f_occ <= DEPTH[PTR_WIDTH-1:0]);
`endif
            // Cover key CDC corner cases
            cover(s_fifo_full);
            cover(s_fifo_full && !m_fifo_empty);
            cover(wr_ptr_bin_q >= DEPTH[PTR_WIDTH-1:0]);
            cover(m_axis_tvalid && m_axis_tready && m_axis_tlast);
            cover(f_track_checked);
        end
    end
`endif

endmodule : async_axis_fifo
