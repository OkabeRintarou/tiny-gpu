// tiny-gpu v0.1 combinational SIMT warp scheduler & lane leader picker.
// Matches docs/architecture.md Section 2:
//   - Round-robin ready warps starting from warp_rr_cursor
//   - Per-warp rotating lane cursor: pick first runnable lane cyclically as leader
//   - Active mask A = all runnable lanes at leader's PC
// IEEE 1800-2012 3-tool subset (Verilator 5.020 / Icarus 12 / Yosys 0.33).

module tg_warp_sched #(
    parameter int unsigned P = 4,
    parameter int unsigned W = 8
) (
    input  logic [3:0]        block_warps_i,
    input  logic [3:0]        warp_rr_cursor_i,
    input  logic [P*W-1:0]    valid_mask_i,
    input  logic [P*W-1:0]    exited_mask_i,
    input  logic [P*W-1:0]    parked_mask_i,
    input  logic [P*4-1:0]    lane_cursor_i,
    input  logic [P*W*32-1:0] lane_pc_i,
    output logic              block_done_o,
    output logic              has_runnable_o,
    output logic [3:0]        sel_warp_o,
    output logic [3:0]        sel_leader_o,
    output logic [31:0]       sel_pc_o,
    output logic [W-1:0]      sel_active_mask_o,
    output logic [3:0]        next_warp_rr_cursor_o,
    output logic [3:0]        next_lane_cursor_o
);

    localparam int unsigned PW = (P <= 2) ? 1 : (P <= 4) ? 2 : (P <= 8) ? 3 : 4;
    localparam int unsigned LW = (W <= 8) ? 3 : 4;

    logic [P-1:0]    warp_live;
    logic [P-1:0]    warp_runnable;
    logic [P*W-1:0]  runnable_bits;
    logic [W-1:0]    sel_runnable;
    logic [3:0]      sel_lcur;
    logic [W*32-1:0] sel_warp_pcs;
    logic [W-1:0]    tmp_vm;
    logic [W-1:0]    tmp_em;
    logic [W-1:0]    tmp_pm;
    logic [W-1:0]    tmp_live;
    logic [W-1:0]    tmp_run;
    logic [4:0]      tmp_sum_w;
    logic [3:0]      tmp_idx_w;
    logic [4:0]      tmp_sum_l;
    logic [3:0]      tmp_idx_l;

    always_comb begin
        warp_live     = '0;
        warp_runnable = '0;
        runnable_bits = '0;
        tmp_vm        = '0;
        tmp_em        = '0;
        tmp_pm        = '0;
        tmp_live      = '0;
        tmp_run       = '0;
        tmp_sum_w     = 5'd0;
        tmp_idx_w     = 4'd0;
        tmp_sum_l     = 5'd0;
        tmp_idx_l     = 4'd0;

        for (int unsigned w = 0; w < P; w = w + 1) begin
            tmp_vm   = valid_mask_i[w*W +: W];
            tmp_em   = exited_mask_i[w*W +: W];
            tmp_pm   = parked_mask_i[w*W +: W];
            tmp_live = tmp_vm & ~tmp_em;
            tmp_run  = tmp_live & ~tmp_pm;
            if (w < {28'd0, block_warps_i}) begin
                warp_live[w]     = |tmp_live;
                warp_runnable[w] = |tmp_run;
                runnable_bits[w*W +: W] = tmp_run;
            end
        end

        block_done_o   = ~(|warp_live);
        has_runnable_o = |warp_runnable;

        // Deterministic priority from warp_rr_cursor_i using reverse scan
        sel_warp_o = 4'd0;
        for (int k = P - 1; k >= 0; k = k - 1) begin
            tmp_sum_w = {1'b0, warp_rr_cursor_i} + k[4:0];
            if (tmp_sum_w >= {1'b0, block_warps_i}) begin
                tmp_idx_w = tmp_sum_w[3:0] - block_warps_i;
            end else begin
                tmp_idx_w = tmp_sum_w[3:0];
            end
            if (k < {28'd0, block_warps_i}) begin
                if (warp_runnable[tmp_idx_w[PW-1:0]]) begin
                    sel_warp_o = tmp_idx_w;
                end
            end
        end

        if (block_warps_i == 4'd0) begin
            next_warp_rr_cursor_o = 4'd0;
        end else if (({1'b0, sel_warp_o} + 5'd1) >= {1'b0, block_warps_i}) begin
            next_warp_rr_cursor_o = 4'd0;
        end else begin
            next_warp_rr_cursor_o = sel_warp_o + 4'd1;
        end

        sel_runnable = '0;
        sel_lcur     = 4'd0;
        sel_warp_pcs = '0;
        for (int unsigned w = 0; w < P; w = w + 1) begin
            if (w[3:0] == sel_warp_o) begin
                sel_runnable = runnable_bits[w*W +: W];
                sel_lcur     = lane_cursor_i[w*4 +: 4];
                sel_warp_pcs = lane_pc_i[w*W*32 +: W*32];
            end
        end

        // Pick first runnable lane cyclically from sel_lcur (reverse scan)
        sel_leader_o = 4'd0;
        for (int k = W - 1; k >= 0; k = k - 1) begin
            tmp_sum_l = {1'b0, sel_lcur} + k[4:0];
            if (tmp_sum_l >= W[4:0]) begin
                tmp_idx_l = tmp_sum_l[3:0] - W[3:0];
            end else begin
                tmp_idx_l = tmp_sum_l[3:0];
            end
            if (sel_runnable[tmp_idx_l[LW-1:0]]) begin
                sel_leader_o = tmp_idx_l;
            end
        end

        if (({1'b0, sel_leader_o} + 5'd1) >= W[4:0]) begin
            next_lane_cursor_o = 4'd0;
        end else begin
            next_lane_cursor_o = sel_leader_o + 4'd1;
        end

        sel_pc_o = 32'd0;
        for (int unsigned i = 0; i < W; i = i + 1) begin
            if (i[3:0] == sel_leader_o) begin
                sel_pc_o = sel_warp_pcs[i*32 +: 32];
            end
        end

        sel_active_mask_o = '0;
        for (int unsigned i = 0; i < W; i = i + 1) begin
            if (sel_runnable[i] && (sel_warp_pcs[i*32 +: 32] == sel_pc_o)) begin
                sel_active_mask_o[i] = 1'b1;
            end
        end
    end

endmodule
