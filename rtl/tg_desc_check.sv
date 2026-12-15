// tiny-gpu v0.1 combinational descriptor validator (LAUNCH op=1 and COPY op=2)
// per docs/architecture.md Section 3.
// Grid/block dimension bounds are checked without wide 64x64 combinational multipliers
// so synthesis stays compact and fast.
// IEEE 1800-2012 3-tool subset (Verilator 5.020 / Icarus 12 / Yosys 0.33).

module tg_desc_check #(
    parameter int unsigned P = 4,
    parameter int unsigned W = 8,
    parameter int unsigned SHARED_CAPACITY = 32768,
    parameter logic [31:0] FEATURES = 32'd0
) (
    input  logic [16*32-1:0] desc_i,
    output logic             is_launch_o,
    output logic             is_copy_o,
    output logic             valid_o,
    output logic [8:0]       block_threads_o
);

    localparam logic [32:0] K_IMAGE_BASE   = 33'h0_8000_0000;
    localparam logic [32:0] K_IMAGE_END_EX = 33'h0_8100_0000;
    localparam logic [32:0] K_ARG_BASE     = 33'h0_8100_4000;
    localparam logic [32:0] K_ARG_END_EX   = 33'h0_8200_0000;
    localparam logic [32:0] K_ARENA_BASE   = 33'h0_8300_0000;
    localparam logic [32:0] K_ARENA_END_EX = 33'h0_FFFF_FFC0;
    localparam int unsigned MAX_THREADS    = P * W;

    logic [31:0] w0, w1, w2, w3, w4, w5, w6, w7, w8, w9, w10, w11, w12, w13, w14, w15;
    logic        launch_rsvd_ok;
    logic        launch_entry_ok;
    logic        launch_args_ok;
    logic        launch_dims_ok;
    logic        launch_shared_ok;
    logic        launch_feat_ok;
    logic        copy_rsvd_ok;
    logic        copy_spans_ok;
    logic        b_small;
    logic [17:0] bxy18;
    logic [17:0] bxyz18;
    logic [32:0] arg_end;
    logic [32:0] dst_end;
    logic [32:0] src_end;

    always_comb begin
        w0  = desc_i[0*32  +: 32];
        w1  = desc_i[1*32  +: 32];
        w2  = desc_i[2*32  +: 32];
        w3  = desc_i[3*32  +: 32];
        w4  = desc_i[4*32  +: 32];
        w5  = desc_i[5*32  +: 32];
        w6  = desc_i[6*32  +: 32];
        w7  = desc_i[7*32  +: 32];
        w8  = desc_i[8*32  +: 32];
        w9  = desc_i[9*32  +: 32];
        w10 = desc_i[10*32 +: 32];
        w11 = desc_i[11*32 +: 32];
        w12 = desc_i[12*32 +: 32];
        w13 = desc_i[13*32 +: 32];
        w14 = desc_i[14*32 +: 32];
        w15 = desc_i[15*32 +: 32];

        is_launch_o = (w0 == 32'd1);
        is_copy_o   = (w0 == 32'd2);

        // LAUNCH validation
        launch_rsvd_ok  = (w12 == 32'd0) && (w13 == 32'd0) && (w14 == 32'd0) && (w15 == 32'd0);
        launch_entry_ok = (w1[1:0] == 2'b00) &&
                          ({1'b0, w1} >= K_IMAGE_BASE) &&
                          (({1'b0, w1} + 33'd4) <= K_IMAGE_END_EX);

        arg_end = {1'b0, w2} + {1'b0, w3};
        if (w2 == 32'd0 && w3 == 32'd0) begin
            launch_args_ok = 1'b1;
        end else begin
            launch_args_ok = (w3 != 32'd0) && (w2[3:0] == 4'd0) &&
                             ({1'b0, w2} >= K_ARG_BASE) && (arg_end <= K_ARG_END_EX);
        end

        // Block product <= P * W <= 256 (each dim <= MAX_THREADS fits in 9 bits)
        b_small = (w7 <= MAX_THREADS[31:0]) &&
                  (w8 <= MAX_THREADS[31:0]) &&
                  (w9 <= MAX_THREADS[31:0]);
        bxy18   = {9'd0, w7[8:0]} * {9'd0, w8[8:0]};
        bxyz18  = {9'd0, bxy18[8:0]} * {9'd0, w9[8:0]};
        block_threads_o = bxyz18[8:0];

        // Grid product overflow check is performed iteratively in tiny_gpu_top
        launch_dims_ok = (w4 != 32'd0) && (w5 != 32'd0) && (w6 != 32'd0) &&
                         (w7 != 32'd0) && (w8 != 32'd0) && (w9 != 32'd0) &&
                         b_small &&
                         (bxy18 <= MAX_THREADS[17:0]) &&
                         (bxyz18 <= MAX_THREADS[17:0]);

        launch_shared_ok = (w10[3:0] == 4'd0) && (w10 <= SHARED_CAPACITY[31:0]);
        launch_feat_ok   = ((w11 & ~FEATURES) == 32'd0);

        // COPY validation
        copy_rsvd_ok = (w4 == 32'd0) && (w5 == 32'd0) && (w6 == 32'd0) && (w7 == 32'd0) &&
                       (w8 == 32'd0) && (w9 == 32'd0) && (w10 == 32'd0) && (w11 == 32'd0) &&
                       (w12 == 32'd0) && (w13 == 32'd0) && (w14 == 32'd0) && (w15 == 32'd0);
        dst_end = {1'b0, w1} + {1'b0, w3};
        src_end = {1'b0, w2} + {1'b0, w3};
        copy_spans_ok = (w3 != 32'd0) &&
                        ({1'b0, w1} >= K_ARENA_BASE) && (dst_end <= K_ARENA_END_EX) &&
                        ({1'b0, w2} >= K_ARENA_BASE) && (src_end <= K_ARENA_END_EX) &&
                        ((dst_end <= {1'b0, w2}) || (src_end <= {1'b0, w1}));

        if (is_launch_o) begin
            valid_o = launch_rsvd_ok && launch_entry_ok && launch_args_ok &&
                      launch_dims_ok && launch_shared_ok && launch_feat_ok;
        end else if (is_copy_o) begin
            valid_o = copy_rsvd_ok && copy_spans_ok;
        end else begin
            valid_o = 1'b0;
        end
    end

endmodule
