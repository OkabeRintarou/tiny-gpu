// tiny-gpu v0.1 combinational RV32I + RV32M integer ALU (1 lane).
// IEEE 1800-2012 3-tool subset (Verilator 5.020 / Icarus 12 / Yosys 0.33).

module tg_int_alu (
    input  logic [6:0]  opcode_i,
    input  logic [2:0]  funct3_i,
    input  logic [6:0]  funct7_i,
    input  logic [31:0] pc_i,
    input  logic [31:0] rs1_i,
    input  logic [31:0] rs2_i,
    input  logic [31:0] imm_i,
    output logic [31:0] res_o,
    output logic        branch_taken_o
);

    logic [4:0]  shamt_imm;
    logic [4:0]  shamt_reg;
    logic [63:0] mul_uu;
    logic [31:0] mulh_ss;
    logic [31:0] mulh_su;
    logic [31:0] mul_corr_a;
    logic [31:0] mul_corr_b;

    always_comb begin
        shamt_imm = imm_i[4:0];
        shamt_reg = rs2_i[4:0];

        // Single 32x32 unsigned multiplier with exact sign correction for MULH / MULHSU:
        // signed(a) = a - a[31]*2^32, signed(b) = b - b[31]*2^32
        mul_uu     = {32'd0, rs1_i} * {32'd0, rs2_i};
        mul_corr_a = rs1_i[31] ? rs2_i : 32'd0;
        mul_corr_b = rs2_i[31] ? rs1_i : 32'd0;
        mulh_su    = mul_uu[63:32] - mul_corr_a;
        mulh_ss    = mulh_su - mul_corr_b;

        res_o = 32'd0;
        branch_taken_o = 1'b0;

        case (opcode_i)
            7'h37: begin // LUI
                res_o = imm_i;
            end
            7'h17: begin // AUIPC
                res_o = pc_i + imm_i;
            end
            7'h6F, 7'h67: begin // JAL, JALR
                res_o = pc_i + 32'd4;
            end
            7'h63: begin // BRANCH
                case (funct3_i)
                    3'd0: branch_taken_o = (rs1_i == rs2_i);
                    3'd1: branch_taken_o = (rs1_i != rs2_i);
                    3'd4: branch_taken_o = ($signed(rs1_i) < $signed(rs2_i));
                    3'd5: branch_taken_o = ($signed(rs1_i) >= $signed(rs2_i));
                    3'd6: branch_taken_o = (rs1_i < rs2_i);
                    3'd7: branch_taken_o = (rs1_i >= rs2_i);
                    default: branch_taken_o = 1'b0;
                endcase
            end
            7'h13: begin // OP-IMM
                case (funct3_i)
                    3'd0: res_o = rs1_i + imm_i;
                    3'd1: res_o = rs1_i << shamt_imm;
                    3'd2: res_o = ($signed(rs1_i) < $signed(imm_i)) ? 32'd1 : 32'd0;
                    3'd3: res_o = (rs1_i < imm_i) ? 32'd1 : 32'd0;
                    3'd4: res_o = rs1_i ^ imm_i;
                    3'd5: begin
                        if (funct7_i == 7'h20) begin
                            res_o = $unsigned($signed(rs1_i) >>> shamt_imm);
                        end else begin
                            res_o = rs1_i >> shamt_imm;
                        end
                    end
                    3'd6: res_o = rs1_i | imm_i;
                    3'd7: res_o = rs1_i & imm_i;
                    default: res_o = 32'd0;
                endcase
            end
            7'h33: begin // OP (RV32I + RV32M)
                if (funct7_i == 7'h01) begin
                    case (funct3_i)
                        3'd0: res_o = mul_uu[31:0];   // MUL
                        3'd1: res_o = mulh_ss;        // MULH
                        3'd2: res_o = mulh_su;        // MULHSU
                        3'd3: res_o = mul_uu[63:32];  // MULHU
                        default: res_o = 32'd0;       // DIV/REM handled in tg_int_div
                    endcase
                end else begin
                    case (funct3_i)
                        3'd0: res_o = (funct7_i == 7'h20) ? (rs1_i - rs2_i) : (rs1_i + rs2_i);
                        3'd1: res_o = rs1_i << shamt_reg;
                        3'd2: res_o = ($signed(rs1_i) < $signed(rs2_i)) ? 32'd1 : 32'd0;
                        3'd3: res_o = (rs1_i < rs2_i) ? 32'd1 : 32'd0;
                        3'd4: res_o = rs1_i ^ rs2_i;
                        3'd5: begin
                            if (funct7_i == 7'h20) begin
                                res_o = $unsigned($signed(rs1_i) >>> shamt_reg);
                            end else begin
                                res_o = rs1_i >> shamt_reg;
                            end
                        end
                        3'd6: res_o = rs1_i | rs2_i;
                        3'd7: res_o = rs1_i & rs2_i;
                        default: res_o = 32'd0;
                    endcase
                end
            end
            default: begin
                res_o = 32'd0;
            end
        endcase
    end

endmodule
