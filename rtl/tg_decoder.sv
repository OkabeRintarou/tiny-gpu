// tiny-gpu v0.1 RV32IM_Zicsr + custom-0 instruction decoder.
// IEEE 1800-2012 3-tool subset (Verilator 5.020 / Icarus 12 / Yosys 0.33).

module tg_decoder (
    input  logic [31:0] insn_i,
    output logic [6:0]  opcode_o,
    output logic [4:0]  rd_o,
    output logic [2:0]  funct3_o,
    output logic [4:0]  rs1_o,
    output logic [4:0]  rs2_o,
    output logic [6:0]  funct7_o,
    output logic [11:0] csr_num_o,
    output logic [31:0] imm_o,
    output logic        writes_rd_o,
    output logic        is_div_o,
    output logic        is_load_o,
    output logic        is_store_o,
    output logic        is_branch_o,
    output logic        is_jal_o,
    output logic        is_jalr_o,
    output logic        is_fence_o,
    output logic        is_csr_o,
    output logic        is_custom0_o,
    output logic        is_tg_exit_o,
    output logic        is_tg_split_o,
    output logic        is_tg_join_o,
    output logic        is_tg_bar_o,
    output logic        is_tg_ballot_o,
    output logic        is_tg_shfl_o,
    output logic        is_tg_lds_o,
    output logic        is_tg_sts_o,
    output logic        is_tg_addw_o,
    output logic        is_tg_swapw_o,
    output logic        illegal_o
);

    logic [31:0] imm_i_val;
    logic [31:0] imm_s_val;
    logic [31:0] imm_b_val;
    logic [31:0] imm_u_val;
    logic [31:0] imm_j_val;

    always_comb begin
        opcode_o  = insn_i[6:0];
        rd_o      = insn_i[11:7];
        funct3_o  = insn_i[14:12];
        rs1_o     = insn_i[19:15];
        rs2_o     = insn_i[24:20];
        funct7_o  = insn_i[31:25];
        csr_num_o = insn_i[31:20];

        imm_i_val = {{20{insn_i[31]}}, insn_i[31:20]};
        imm_s_val = {{20{insn_i[31]}}, insn_i[31:25], insn_i[11:7]};
        imm_b_val = {{19{insn_i[31]}}, insn_i[31], insn_i[7], insn_i[30:25], insn_i[11:8], 1'b0};
        imm_u_val = {insn_i[31:12], 12'd0};
        imm_j_val = {{11{insn_i[31]}}, insn_i[31], insn_i[19:12], insn_i[20], insn_i[30:21], 1'b0};

        imm_o          = 32'd0;
        writes_rd_o    = 1'b0;
        is_div_o       = 1'b0;
        is_load_o      = 1'b0;
        is_store_o     = 1'b0;
        is_branch_o    = 1'b0;
        is_jal_o       = 1'b0;
        is_jalr_o      = 1'b0;
        is_fence_o     = 1'b0;
        is_csr_o       = 1'b0;
        is_custom0_o   = 1'b0;
        is_tg_exit_o   = 1'b0;
        is_tg_split_o  = 1'b0;
        is_tg_join_o   = 1'b0;
        is_tg_bar_o    = 1'b0;
        is_tg_ballot_o = 1'b0;
        is_tg_shfl_o   = 1'b0;
        is_tg_lds_o    = 1'b0;
        is_tg_sts_o    = 1'b0;
        is_tg_addw_o   = 1'b0;
        is_tg_swapw_o  = 1'b0;
        illegal_o      = 1'b0;

        case (opcode_o)
            7'h37, 7'h17: begin // LUI, AUIPC
                imm_o       = imm_u_val;
                writes_rd_o = 1'b1;
            end
            7'h6F: begin // JAL
                imm_o       = imm_j_val;
                writes_rd_o = 1'b1;
                is_jal_o    = 1'b1;
            end
            7'h67: begin // JALR
                imm_o       = imm_i_val;
                writes_rd_o = 1'b1;
                is_jalr_o   = 1'b1;
                if (funct3_o != 3'd0) begin
                    illegal_o = 1'b1;
                end
            end
            7'h63: begin // BRANCH
                imm_o       = imm_b_val;
                is_branch_o = 1'b1;
                if (funct3_o == 3'd2 || funct3_o == 3'd3) begin
                    illegal_o = 1'b1;
                end
            end
            7'h03: begin // LOAD
                imm_o       = imm_i_val;
                writes_rd_o = 1'b1;
                is_load_o   = 1'b1;
                if (funct3_o == 3'd3 || funct3_o == 3'd6 || funct3_o == 3'd7) begin
                    illegal_o = 1'b1;
                end
            end
            7'h23: begin // STORE
                imm_o      = imm_s_val;
                is_store_o = 1'b1;
                if (funct3_o != 3'd0 && funct3_o != 3'd1 && funct3_o != 3'd2) begin
                    illegal_o = 1'b1;
                end
            end
            7'h13: begin // OP-IMM
                imm_o       = imm_i_val;
                writes_rd_o = 1'b1;
                if (funct3_o == 3'd1 && funct7_o != 7'h00) begin
                    illegal_o = 1'b1;
                end
                if (funct3_o == 3'd5 && funct7_o != 7'h00 && funct7_o != 7'h20) begin
                    illegal_o = 1'b1;
                end
            end
            7'h33: begin // OP (RV32I + RV32M)
                writes_rd_o = 1'b1;
                if (funct7_o == 7'h01) begin
                    if (funct3_o >= 3'd4) begin
                        is_div_o = 1'b1;
                    end
                end else if (funct7_o == 7'h20) begin
                    if (funct3_o != 3'd0 && funct3_o != 3'd5) begin
                        illegal_o = 1'b1;
                    end
                end else if (funct7_o != 7'h00) begin
                    illegal_o = 1'b1;
                end
            end
            7'h0F: begin // FENCE
                is_fence_o = 1'b1;
                if (funct3_o != 3'd0) begin
                    illegal_o = 1'b1;
                end
            end
            7'h73: begin // SYSTEM (read-only CSRRS with rs1=x0; ECALL/EBREAK/writes fault)
                if (funct3_o == 3'd2 && rs1_o == 5'd0 &&
                    csr_num_o >= 12'hCC0 && csr_num_o <= 12'hCD2) begin
                    is_csr_o    = 1'b1;
                    writes_rd_o = 1'b1;
                end else begin
                    illegal_o = 1'b1;
                end
            end
            7'h0B: begin // custom-0 SIMT & memory
                is_custom0_o = 1'b1;
                if (funct7_o == 7'h00) begin
                    case (funct3_o)
                        3'd0: begin // tg.exit 0,0,0
                            is_tg_exit_o = 1'b1;
                            if (rd_o != 5'd0 || rs1_o != 5'd0 || rs2_o != 5'd0) begin
                                illegal_o = 1'b1;
                            end
                        end
                        3'd1: begin // tg.split d,a,b
                            is_tg_split_o = 1'b1;
                            writes_rd_o   = 1'b1;
                        end
                        3'd2: begin // tg.join 0,0,0
                            is_tg_join_o = 1'b1;
                            if (rd_o != 5'd0 || rs1_o != 5'd0 || rs2_o != 5'd0) begin
                                illegal_o = 1'b1;
                            end
                        end
                        3'd3: begin // tg.bar 0,0,0
                            is_tg_bar_o = 1'b1;
                            if (rd_o != 5'd0 || rs1_o != 5'd0 || rs2_o != 5'd0) begin
                                illegal_o = 1'b1;
                            end
                        end
                        3'd4: begin // tg.ballot d,a,0
                            is_tg_ballot_o = 1'b1;
                            writes_rd_o    = 1'b1;
                            if (rs2_o != 5'd0) begin
                                illegal_o = 1'b1;
                            end
                        end
                        3'd5: begin // tg.shfl d,a,b
                            is_tg_shfl_o = 1'b1;
                            writes_rd_o  = 1'b1;
                        end
                        default: begin
                            illegal_o = 1'b1;
                        end
                    endcase
                end else if (funct7_o == 7'h01) begin
                    case (funct3_o)
                        3'd0: begin // tg.ld.s d,a,0
                            is_tg_lds_o = 1'b1;
                            writes_rd_o = 1'b1;
                            if (rs2_o != 5'd0) begin
                                illegal_o = 1'b1;
                            end
                        end
                        3'd1: begin // tg.st.s 0,a,b
                            is_tg_sts_o = 1'b1;
                            if (rd_o != 5'd0) begin
                                illegal_o = 1'b1;
                            end
                        end
                        default: begin
                            illegal_o = 1'b1;
                        end
                    endcase
                end else if (funct7_o == 7'h02) begin
                    case (funct3_o)
                        3'd0: begin // tg.add.w d,a,b
                            is_tg_addw_o = 1'b1;
                            writes_rd_o  = 1'b1;
                        end
                        3'd1: begin // tg.swap.w d,a,b
                            is_tg_swapw_o = 1'b1;
                            writes_rd_o   = 1'b1;
                        end
                        default: begin
                            illegal_o = 1'b1;
                        end
                    endcase
                end else begin
                    illegal_o = 1'b1;
                end
            end
            default: begin
                illegal_o = 1'b1;
            end
        endcase
    end

endmodule
