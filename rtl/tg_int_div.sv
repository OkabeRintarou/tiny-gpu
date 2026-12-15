// tiny-gpu v0.1 iterative 32-bit restoring RV32M divider (DIV/DIVU/REM/REMU).
// Implements exact RISC-V corner cases: divide-by-zero and INT_MIN / -1.
// IEEE 1800-2012 3-tool subset (Verilator 5.020 / Icarus 12 / Yosys 0.33).

module tg_int_div (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start_i,
    input  logic        is_signed_i,
    input  logic        is_rem_i,
    input  logic [31:0] dividend_i,
    input  logic [31:0] divisor_i,
    output logic        done_o,
    output logic [31:0] result_o
);

    localparam logic [1:0] ST_IDLE = 2'd0;
    localparam logic [1:0] ST_RUN  = 2'd1;
    localparam logic [1:0] ST_DONE = 2'd2;

    logic [1:0]  state_q;
    logic [5:0]  cnt_q;
    logic        is_rem_q;
    logic        neg_quot_q;
    logic        neg_rem_q;
    logic [31:0] divisor_q;
    logic [31:0] quot_q;
    logic [31:0] rem_q;
    logic [31:0] special_res_q;
    logic        use_special_q;

    logic [32:0] rem_shift;
    logic [32:0] rem_sub;
    logic [31:0] abs_a;
    logic [31:0] abs_b;
    logic [31:0] final_quot;
    logic [31:0] final_rem;

    always_comb begin
        abs_a = (is_signed_i && dividend_i[31]) ? (32'd0 - dividend_i) : dividend_i;
        abs_b = (is_signed_i && divisor_i[31])  ? (32'd0 - divisor_i)  : divisor_i;

        rem_shift = {rem_q, quot_q[31]};
        rem_sub   = rem_shift - {1'b0, divisor_q};

        final_quot = neg_quot_q ? (32'd0 - quot_q) : quot_q;
        final_rem  = neg_rem_q  ? (32'd0 - rem_q)  : rem_q;

        done_o = (state_q == ST_DONE);
        if (use_special_q) begin
            result_o = special_res_q;
        end else if (is_rem_q) begin
            result_o = final_rem;
        end else begin
            result_o = final_quot;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q       <= ST_IDLE;
            cnt_q         <= 6'd0;
            is_rem_q      <= 1'b0;
            neg_quot_q    <= 1'b0;
            neg_rem_q     <= 1'b0;
            divisor_q     <= 32'd0;
            quot_q        <= 32'd0;
            rem_q         <= 32'd0;
            special_res_q <= 32'd0;
            use_special_q <= 1'b0;
        end else begin
            case (state_q)
                ST_IDLE: begin
                    if (start_i) begin
                        is_rem_q <= is_rem_i;
                        if (divisor_i == 32'd0) begin
                            use_special_q <= 1'b1;
                            special_res_q <= is_rem_i ? dividend_i : 32'hFFFF_FFFF;
                            state_q       <= ST_DONE;
                        end else if (is_signed_i && dividend_i == 32'h8000_0000 &&
                                     divisor_i == 32'hFFFF_FFFF) begin
                            use_special_q <= 1'b1;
                            special_res_q <= is_rem_i ? 32'd0 : 32'h8000_0000;
                            state_q       <= ST_DONE;
                        end else begin
                            use_special_q <= 1'b0;
                            neg_quot_q    <= is_signed_i && (dividend_i[31] ^ divisor_i[31]);
                            neg_rem_q     <= is_signed_i && dividend_i[31];
                            divisor_q     <= abs_b;
                            quot_q        <= abs_a;
                            rem_q         <= 32'd0;
                            cnt_q         <= 6'd32;
                            state_q       <= ST_RUN;
                        end
                    end
                end

                ST_RUN: begin
                    if (!rem_sub[32]) begin
                        rem_q  <= rem_sub[31:0];
                        quot_q <= {quot_q[30:0], 1'b1};
                    end else begin
                        rem_q  <= rem_shift[31:0];
                        quot_q <= {quot_q[30:0], 1'b0};
                    end
                    if (cnt_q == 6'd1) begin
                        state_q <= ST_DONE;
                    end else begin
                        cnt_q <= cnt_q - 6'd1;
                    end
                end

                ST_DONE: begin
                    state_q <= ST_IDLE;
                end

                default: begin
                    state_q <= ST_IDLE;
                end
            endcase
        end
    end

endmodule
