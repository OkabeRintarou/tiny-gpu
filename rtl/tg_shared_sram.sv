// tiny-gpu v0.1 synchronous byte-strobed shared SRAM (SHARED_BYTES/4 x 32-bit).
// IEEE 1800-2012 3-tool subset (Verilator 5.020 / Icarus 12 / Yosys 0.33).

module tg_shared_sram #(
    parameter int unsigned SHARED_BYTES = 32768,
    parameter int unsigned ADDR_W = 13  // $clog2(SHARED_BYTES / 4)
) (
    input  logic              clk,
    input  logic              we_i,
    input  logic [3:0]        wstrb_i,
    input  logic [ADDR_W-1:0] addr_i,
    input  logic [31:0]       wdata_i,
    output logic [31:0]       rdata_o
);

    localparam int unsigned DEPTH = SHARED_BYTES / 4;

    logic [7:0] mem_b0 [0:DEPTH-1];
    logic [7:0] mem_b1 [0:DEPTH-1];
    logic [7:0] mem_b2 [0:DEPTH-1];
    logic [7:0] mem_b3 [0:DEPTH-1];

    logic [7:0] r0_q;
    logic [7:0] r1_q;
    logic [7:0] r2_q;
    logic [7:0] r3_q;

    always_ff @(posedge clk) begin
        if (we_i) begin
            if (wstrb_i[0]) mem_b0[addr_i] <= wdata_i[7:0];
            if (wstrb_i[1]) mem_b1[addr_i] <= wdata_i[15:8];
            if (wstrb_i[2]) mem_b2[addr_i] <= wdata_i[23:16];
            if (wstrb_i[3]) mem_b3[addr_i] <= wdata_i[31:24];
        end
        r0_q <= mem_b0[addr_i];
        r1_q <= mem_b1[addr_i];
        r2_q <= mem_b2[addr_i];
        r3_q <= mem_b3[addr_i];
    end

    assign rdata_o = {r3_q, r2_q, r1_q, r0_q};

endmodule
