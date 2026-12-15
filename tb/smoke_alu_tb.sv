`timescale 1ns/1ps

module smoke_alu_tb;
    localparam int unsigned W = 8;

    logic              clk;
    logic              rst_n;
    logic              valid_i;
    logic [W-1:0]      mask_i;
    logic [2:0]        op_i;
    logic [W*32-1:0]   src_a_i;
    logic [W*32-1:0]   src_b_i;
    logic              valid_o;
    logic [W-1:0]      mask_o;
    logic [W*32-1:0]   res_o;

    smoke_alu #(
        .W(W)
    ) dut (
        .clk     (clk),
        .rst_n   (rst_n),
        .valid_i (valid_i),
        .mask_i  (mask_i),
        .op_i    (op_i),
        .src_a_i (src_a_i),
        .src_b_i (src_b_i),
        .valid_o (valid_o),
        .mask_o  (mask_o),
        .res_o   (res_o)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    function automatic logic [31:0] ref_alu(
        input logic [2:0]  op,
        input logic [31:0] a,
        input logic [31:0] b
    );
        logic [4:0] shamt;
        begin
            shamt = b[4:0];
            case (op)
                3'd0: ref_alu = a + b;
                3'd1: ref_alu = a - b;
                3'd2: ref_alu = a & b;
                3'd3: ref_alu = a | b;
                3'd4: ref_alu = a ^ b;
                3'd5: ref_alu = a << shamt;
                3'd6: ref_alu = a >> shamt;
                3'd7: ref_alu = $unsigned($signed(a) >>> shamt);
                default: ref_alu = 32'd0;
            endcase
        end
    endfunction

    int unsigned checks;
    int unsigned op_idx;
    int unsigned lane;
    logic [31:0] a_word;
    logic [31:0] b_word;
    logic [31:0] exp_word;
    logic [31:0] got_word;

    initial begin
        checks  = 0;
        rst_n   = 1'b0;
        valid_i = 1'b0;
        mask_i  = '0;
        op_i    = 3'd0;
        src_a_i = '0;
        src_b_i = '0;

        repeat (2) @(posedge clk);
        #1;
        if (valid_o !== 1'b0 || mask_o !== '0) begin
            $display("FAIL: reset outputs not zero");
            $fatal(1);
        end

        rst_n = 1'b1;

        for (op_idx = 0; op_idx < 8; op_idx = op_idx + 1) begin
            @(negedge clk);
            valid_i = 1'b1;
            op_i    = op_idx[2:0];
            mask_i  = (op_idx == 0) ? 8'hFF :
                      (op_idx == 1) ? 8'hA5 :
                      (op_idx == 2) ? 8'h5A : 8'hF3;
            for (lane = 0; lane < W; lane = lane + 1) begin
                a_word = 32'h8000_0010 + (op_idx * 32'h0101_0003) + (lane * 32'h1234_5671);
                b_word = 32'h0000_0003 + lane + op_idx;
                src_a_i[lane*32 +: 32] = a_word;
                src_b_i[lane*32 +: 32] = b_word;
            end

            @(posedge clk);
            #1;
            if (valid_o !== 1'b1 || mask_o !== mask_i) begin
                $display("FAIL: control mismatch at op=%0d", op_idx);
                $fatal(1);
            end
            for (lane = 0; lane < W; lane = lane + 1) begin
                a_word   = src_a_i[lane*32 +: 32];
                b_word   = src_b_i[lane*32 +: 32];
                exp_word = mask_i[lane] ? ref_alu(op_i, a_word, b_word) : 32'd0;
                got_word = res_o[lane*32 +: 32];
                if (got_word !== exp_word) begin
                    $display("FAIL: op=%0d lane=%0d exp=%08h got=%08h",
                             op_idx, lane, exp_word, got_word);
                    $fatal(1);
                end
                checks = checks + 1;
            end
        end

        @(negedge clk);
        valid_i = 1'b0;
        @(posedge clk);
        #1;
        if (valid_o !== 1'b0) begin
            $display("FAIL: valid_o did not clear on idle cycle");
            $fatal(1);
        end

        $display("[icarus] smoke_alu PASS (%0d lane checks)", checks);
        $finish;
    end
endmodule
