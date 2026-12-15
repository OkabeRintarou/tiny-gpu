// tiny-gpu v0.1 synchronous single-port banked register file (P * W * 32 words).
// IEEE 1800-2012 3-tool subset (Verilator 5.020 / Icarus 12 / Yosys 0.33).

module tg_regfile #(
    parameter int unsigned P = 4,
    parameter int unsigned W = 8,
    parameter int unsigned ADDR_W = 10  // $clog2(P * W * 32)
) (
    input  logic              clk,
    input  logic              we_i,
    input  logic [ADDR_W-1:0] addr_i,
    input  logic [31:0]       wdata_i,
    output logic [31:0]       rdata_o
);

    localparam int unsigned DEPTH = P * W * 32;

    logic [31:0] mem [0:DEPTH-1];

    always_ff @(posedge clk) begin
        if (we_i) begin
            mem[addr_i] <= wdata_i;
        end
        rdata_o <= mem[addr_i];
    end

endmodule
