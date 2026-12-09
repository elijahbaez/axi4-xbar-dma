//==============================================================================
// File: bram_axi_slave.sv
// Description: Synthesizable AMBA AXI4-Lite BRAM Slave Controller with
//              independent Read/Write paths, byte-enable writes, and
//              configurable wait-state latency.
//              Default MEM_WORDS = 16384 (64 KB: 0x0000_0000 .. 0x0000_FFFF).
//==============================================================================
`timescale 1ns/1ps

module bram_axi_slave #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32,
    parameter int MEM_WORDS  = 16384
) (
    input  logic                    aclk,
    input  logic                    aresetn,
    input  logic [3:0]              wait_cycles,

    // AXI4-Lite Slave Interface
    input  logic [ADDR_WIDTH-1:0]   s_axil_awaddr,
    input  logic [2:0]              s_axil_awprot,
    input  logic                    s_axil_awvalid,
    output logic                    s_axil_awready,
    input  logic [DATA_WIDTH-1:0]   s_axil_wdata,
    input  logic [DATA_WIDTH/8-1:0] s_axil_wstrb,
    input  logic                    s_axil_wvalid,
    output logic                    s_axil_wready,
    output logic [1:0]              s_axil_bresp,
    output logic                    s_axil_bvalid,
    input  logic                    s_axil_bready,
    input  logic [ADDR_WIDTH-1:0]   s_axil_araddr,
    input  logic [2:0]              s_axil_arprot,
    input  logic                    s_axil_arvalid,
    output logic                    s_axil_arready,
    output logic [DATA_WIDTH-1:0]   s_axil_rdata,
    output logic [1:0]              s_axil_rresp,
    output logic                    s_axil_rvalid,
    input  logic                    s_axil_rready
);
    localparam int STRB_WIDTH = DATA_WIDTH / 8;
    localparam int BYTE_LSB   = $clog2(STRB_WIDTH);
    localparam int MEM_AW     = $clog2(MEM_WORDS);
    localparam logic [1:0] RESP_OKAY   = 2'b00;
    localparam logic [1:0] RESP_SLVERR = 2'b10;

    // Synthesizable BRAM storage (infers RAMB36E1 on Artix-7)
    (* ram_style = "block" *) logic [DATA_WIDTH-1:0] mem [0:MEM_WORDS-1];

    // Write path state
    logic                    aw_valid_q;
    logic [ADDR_WIDTH-1:0]   aw_addr_q;
    logic                    w_valid_q;
    logic [DATA_WIDTH-1:0]   w_data_q;
    logic [STRB_WIDTH-1:0]   w_strb_q;
    logic [3:0]              w_wait_cnt_q;
    logic                    w_wait_active_q;
    logic                    b_valid_q;
    logic [1:0]              b_resp_q;

    // Read path state
    logic                    ar_valid_q;
    logic [ADDR_WIDTH-1:0]   ar_addr_q;
    logic [3:0]              r_wait_cnt_q;
    logic                    r_wait_active_q;
    logic                    r_valid_q;
    logic [DATA_WIDTH-1:0]   r_data_q;
    logic [1:0]              r_resp_q;

    // Unused sideband/byte-offset bits lint suppression
    logic _unused_bits;
    assign _unused_bits = ^{s_axil_awprot, s_axil_arprot,
                            aw_addr_q[BYTE_LSB-1:0], ar_addr_q[BYTE_LSB-1:0]};

    // Ready/Valid outputs (purely registered)
    assign s_axil_awready = !aw_valid_q && !b_valid_q;
    assign s_axil_wready  = !w_valid_q  && !b_valid_q;
    assign s_axil_bvalid  = b_valid_q;
    assign s_axil_bresp   = b_resp_q;

    assign s_axil_arready = !ar_valid_q && !r_valid_q;
    assign s_axil_rvalid  = r_valid_q;
    assign s_axil_rdata   = r_data_q;
    assign s_axil_rresp   = r_resp_q;

    // Address bounds check
    logic [ADDR_WIDTH-BYTE_LSB-1:0] wr_word_idx_full;
    logic [ADDR_WIDTH-BYTE_LSB-1:0] rd_word_idx_full;
    logic                           wr_in_range;
    logic                           rd_in_range;
    logic [MEM_AW-1:0]              wr_word_addr;
    logic [MEM_AW-1:0]              rd_word_addr;

    assign wr_word_idx_full = aw_addr_q[ADDR_WIDTH-1:BYTE_LSB];
    assign rd_word_idx_full = ar_addr_q[ADDR_WIDTH-1:BYTE_LSB];
    assign wr_in_range      = (wr_word_idx_full < MEM_WORDS[ADDR_WIDTH-BYTE_LSB-1:0]);
    assign rd_in_range      = (rd_word_idx_full < MEM_WORDS[ADDR_WIDTH-BYTE_LSB-1:0]);
    assign wr_word_addr     = wr_word_idx_full[MEM_AW-1:0];
    assign rd_word_addr     = rd_word_idx_full[MEM_AW-1:0];

    logic wr_fire;
    logic rd_fire;
    assign wr_fire = aw_valid_q && w_valid_q && !b_valid_q &&
                     ((w_wait_active_q && (w_wait_cnt_q == 4'd0)) ||
                      (!w_wait_active_q && (wait_cycles == 4'd0)));
    assign rd_fire = ar_valid_q && !r_valid_q &&
                     ((r_wait_active_q && (r_wait_cnt_q == 4'd0)) ||
                      (!r_wait_active_q && (wait_cycles == 4'd0)));

    // BRAM array access (no async reset for block RAM inference)
    logic [DATA_WIDTH-1:0] rd_mem_data;
    always_ff @(posedge aclk) begin
        if (wr_fire && wr_in_range) begin
            for (int b = 0; b < STRB_WIDTH; b++) begin
                if (w_strb_q[b]) begin
                    mem[wr_word_addr][b*8 +: 8] <= w_data_q[b*8 +: 8];
                end
            end
        end
        if (rd_fire && rd_in_range) begin
            rd_mem_data <= mem[rd_word_addr];
        end else if (rd_fire) begin
            rd_mem_data <= '0;
        end
    end

    // Write Control FSM
    always_ff @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin
            aw_valid_q      <= 1'b0;
            aw_addr_q       <= '0;
            w_valid_q       <= 1'b0;
            w_data_q        <= '0;
            w_strb_q        <= '0;
            w_wait_cnt_q    <= 4'd0;
            w_wait_active_q <= 1'b0;
            b_valid_q       <= 1'b0;
            b_resp_q        <= RESP_OKAY;
        end else begin
            if (s_axil_awvalid && s_axil_awready) begin
                aw_valid_q <= 1'b1;
                aw_addr_q  <= s_axil_awaddr;
            end
            if (s_axil_wvalid && s_axil_wready) begin
                w_valid_q <= 1'b1;
                w_data_q  <= s_axil_wdata;
                w_strb_q  <= s_axil_wstrb;
            end

            if (b_valid_q && s_axil_bready) begin
                b_valid_q <= 1'b0;
            end else if (wr_fire) begin
                aw_valid_q      <= 1'b0;
                w_valid_q       <= 1'b0;
                w_wait_active_q <= 1'b0;
                w_wait_cnt_q    <= 4'd0;
                b_valid_q       <= 1'b1;
                b_resp_q        <= wr_in_range ? RESP_OKAY : RESP_SLVERR;
            end else if (aw_valid_q && w_valid_q && !b_valid_q) begin
                if (!w_wait_active_q) begin
                    w_wait_active_q <= 1'b1;
                    w_wait_cnt_q    <= wait_cycles - 4'd1;
                end else if (w_wait_cnt_q != 4'd0) begin
                    w_wait_cnt_q <= w_wait_cnt_q - 4'd1;
                end
            end
        end
    end

    // Read Control FSM (1-cycle BRAM read latency aligned to r_valid_q)
    logic rd_data_pending_q;
    logic rd_resp_pending_q;

    always_ff @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin
            ar_valid_q        <= 1'b0;
            ar_addr_q         <= '0;
            r_wait_cnt_q      <= 4'd0;
            r_wait_active_q   <= 1'b0;
            rd_data_pending_q <= 1'b0;
            rd_resp_pending_q <= 1'b0;
            r_valid_q         <= 1'b0;
            r_data_q          <= '0;
            r_resp_q          <= RESP_OKAY;
        end else begin
            if (s_axil_arvalid && s_axil_arready) begin
                ar_valid_q <= 1'b1;
                ar_addr_q  <= s_axil_araddr;
            end

            if (r_valid_q && s_axil_rready) begin
                r_valid_q <= 1'b0;
            end else if (rd_data_pending_q) begin
                rd_data_pending_q <= 1'b0;
                r_valid_q         <= 1'b1;
                r_data_q          <= rd_mem_data;
                r_resp_q          <= rd_resp_pending_q ? RESP_OKAY : RESP_SLVERR;
            end else if (rd_fire) begin
                ar_valid_q        <= 1'b0;
                r_wait_active_q   <= 1'b0;
                r_wait_cnt_q      <= 4'd0;
                rd_data_pending_q <= 1'b1;
                rd_resp_pending_q <= rd_in_range;
            end else if (ar_valid_q && !r_valid_q && !rd_data_pending_q) begin
                if (!r_wait_active_q) begin
                    r_wait_active_q <= 1'b1;
                    r_wait_cnt_q    <= wait_cycles - 4'd1;
                end else if (r_wait_cnt_q != 4'd0) begin
                    r_wait_cnt_q <= r_wait_cnt_q - 4'd1;
                end
            end
        end
    end

endmodule : bram_axi_slave
