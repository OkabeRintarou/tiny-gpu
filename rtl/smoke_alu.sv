// tiny-gpu v0.1 M0 smoke DUT: vectorized 32-bit SIMT integer ALU
// Strictly obeys the IEEE 1800-2012 synthesizable subset in docs/architecture.md Section 5:
//   - Plain module, value parameters/localparams, explicitly sized scalar/flat vector ports
//   - Flattened lanes as [W*32-1:0] with indexed +: 32 slices
//   - Continuous assignments, always_comb, always_ff, bounded loops, case with default
//   - Function assigns result to function name (no return statement, no type casts)
//   - No interfaces, no package imports, no assignment patterns ('{...}), no inside

module smoke_alu #(
    parameter int unsigned W = 8
) (
    input  logic              clk,
    input  logic              rst_n,
    input  logic              valid_i,
    input  logic [W-1:0]      mask_i,
    input  logic [2:0]        op_i,
    input  logic [W*32-1:0]   src_a_i,
    input  logic [W*32-1:0]   src_b_i,
    output logic              valid_o,
    output logic [W-1:0]      mask_o,
    output logic [W*32-1:0]   res_o
);

    localparam logic [2:0] OP_ADD = 3'd0;
    localparam logic [2:0] OP_SUB = 3'd1;
    localparam logic [2:0] OP_AND = 3'd2;
    localparam logic [2:0] OP_OR  = 3'd3;
    localparam logic [2:0] OP_XOR = 3'd4;
    localparam logic [2:0] OP_SLL = 3'd5;
    localparam logic [2:0] OP_SRL = 3'd6;
    localparam logic [2:0] OP_SRA = 3'd7;

    function automatic logic [31:0] lane_alu(
        input logic [2:0]  op,
        input logic [31:0] a,
        input logic [31:0] b
    );
        logic [4:0] shamt;
        begin
            shamt = b[4:0];
            case (op)
                OP_ADD:  lane_alu = a + b;
                OP_SUB:  lane_alu = a - b;
                OP_AND:  lane_alu = a & b;
                OP_OR:   lane_alu = a | b;
                OP_XOR:  lane_alu = a ^ b;
                OP_SLL:  lane_alu = a << shamt;
                OP_SRL:  lane_alu = a >> shamt;
                OP_SRA:  lane_alu = $unsigned($signed(a) >>> shamt);
                default: lane_alu = 32'd0;
            endcase
        end
    endfunction

    logic [W*32-1:0] next_res;

    always_comb begin
        next_res = '0;
        for (int unsigned i = 0; i < W; i = i + 1) begin
            if (mask_i[i]) begin
                next_res[i*32 +: 32] = lane_alu(
                    op_i,
                    src_a_i[i*32 +: 32],
                    src_b_i[i*32 +: 32]
                );
            end else begin
                next_res[i*32 +: 32] = 32'd0;
            end
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            valid_o <= 1'b0;
            mask_o  <= '0;
            res_o   <= '0;
        end else begin
            valid_o <= valid_i;
            if (valid_i) begin
                mask_o <= mask_i;
                res_o  <= next_res;
            end
        end
    end

endmodule
