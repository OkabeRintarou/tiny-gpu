// tiny-gpu v0.1 1-core RV32IM_Zicsr + custom-0 SIMT GPU top-level RTL.
// Implements docs/architecture.md Sections 1, 2, 3, and 5:
//   - ABI v1 MMIO (0x00..0x2C: ABI/FEATURES/GEOM/SHCAP/HEAD/TAIL/STATUS/ERR/FAULT_*/RESET)
//   - 256-slot host->dispatcher ring (LAUNCH op=1, COPY op=2, full descriptor validation)
//   - Blocking ready/valid 32-bit global memory port with byte write strobes and stall backpressure
//   - Parameterized P (default 4), W (8 or 16), L (default 8), SHARED_CAPACITY (default 32 KiB)
//   - Exact SIMT scheduling: round-robin warps, rotating lane cursor, active mask A
//   - Full RV32IM + Zicsr (RO CSRs 0xCC0..0xCD2) + all 10 custom-0 (0x0B) instructions
//   - Synchronous per-retirement lockstep trace port (ret_*)
// IEEE 1800-2012 3-tool subset (Verilator 5.020 / Icarus 12 / Yosys 0.33).

module tiny_gpu_top #(
    parameter int unsigned P = 4,
    parameter int unsigned W = 8,
    parameter int unsigned L = 8,
    parameter int unsigned SHARED_CAPACITY = 32768
) (
    input  logic              clk,
    input  logic              rst_n,

    // Host MMIO interface (aligned u32 offsets 0x000..0xFFF)
    input  logic              mmio_wr_en_i,
    input  logic [11:0]       mmio_addr_i,
    input  logic [31:0]       mmio_wdata_i,
    output logic [31:0]       mmio_rdata_o,

    // Blocking ready/valid 32-bit global memory port (supports arbitrary stall backpressure)
    output logic              mem_req_valid_o,
    input  logic              mem_req_ready_i,
    output logic              mem_req_we_o,
    output logic [31:0]       mem_req_addr_o,
    output logic [31:0]       mem_req_wdata_o,
    output logic [3:0]        mem_req_wstrb_o,
    input  logic              mem_rsp_valid_i,
    input  logic [31:0]       mem_rsp_rdata_i,

    // Per-retirement lockstep trace port (pulsed for 1 cycle on each retired/faulted warp insn)
    output logic              ret_valid_o,
    output logic [31:0]       ret_block_o,
    output logic [3:0]        ret_warp_o,
    output logic [31:0]       ret_pc_o,
    output logic [31:0]       ret_insn_o,
    output logic [W-1:0]      ret_active_mask_o,
    output logic [W*32-1:0]   ret_next_pc_o,
    output logic [W-1:0]      ret_rd_we_o,
    output logic [4:0]        ret_rd_o,
    output logic [W*32-1:0]   ret_rd_val_o,
    output logic [W-1:0]      ret_mem_valid_o,
    output logic [1:0]        ret_mem_kind_o,     // 0=ld, 1=st, 2=add.w, 3=swap.w
    output logic [2:0]        ret_mem_size_o,
    output logic [W*32-1:0]   ret_mem_addr_o,
    output logic [W*32-1:0]   ret_mem_rval_o,
    output logic [W*32-1:0]   ret_mem_wval_o,
    output logic [3:0]        ret_fault_err_o,
    output logic [31:0]       ret_fault_thread_o
);

    // -------------------------------------------------------------------------
    // Local constants
    // -------------------------------------------------------------------------
    localparam int unsigned RF_ADDR_W   = (P * W <= 32) ? 10 :
                                          (P * W <= 64) ? 11 :
                                          (P * W <= 128) ? 12 : 13;
    localparam int unsigned SRAM_ADDR_W = (SHARED_CAPACITY <= 256)   ? 6  :
                                          (SHARED_CAPACITY <= 16384) ? 12 :
                                          (SHARED_CAPACITY <= 32768) ? 13 : 14;
    localparam int unsigned PW          = (P <= 2) ? 1 : (P <= 4) ? 2 : (P <= 8) ? 3 : 4;
    localparam int unsigned LW          = (W <= 8) ? 3 : 4;

    localparam logic [31:0] K_ABI_VERSION  = 32'd1;
    localparam logic [31:0] K_FEATURES     = 32'd0;
    localparam logic [31:0] K_EXIT_STUB    = 32'h8000_0000;
    localparam logic [31:0] K_RING_BASE    = 32'h8100_0000;
    localparam logic [31:0] K_STACK_BASE   = 32'h8200_0000;
    localparam logic [31:0] K_SHARED_BASE  = 32'h1000_0000;
    localparam logic [31:0] K_IMAGE_BASE   = 32'h8000_0000;
    localparam logic [31:0] K_IMAGE_LIMIT3 = 32'h80FF_FFFC;

    localparam logic [3:0] ERR_NONE = 4'd0;
    localparam logic [3:0] ERR_QDSC = 4'd1;
    localparam logic [3:0] ERR_ILL  = 4'd2;
    localparam logic [3:0] ERR_ADDR = 4'd3;
    localparam logic [3:0] ERR_COLL = 4'd4;

    // FSM states
    localparam logic [4:0] ST_IDLE         = 5'd0;
    localparam logic [4:0] ST_DESC_RD_REQ  = 5'd1;
    localparam logic [4:0] ST_DESC_RD_RSP  = 5'd2;
    localparam logic [4:0] ST_DESC_CHECK   = 5'd3;
    localparam logic [4:0] ST_COPY_RD_REQ  = 5'd4;
    localparam logic [4:0] ST_COPY_RD_RSP  = 5'd5;
    localparam logic [4:0] ST_COPY_WR_REQ  = 5'd6;
    localparam logic [4:0] ST_COPY_WR_RSP  = 5'd7;
    localparam logic [4:0] ST_BLK_INIT     = 5'd8;
    localparam logic [4:0] ST_RF_INIT      = 5'd9;
    localparam logic [4:0] ST_SCHED        = 5'd10;
    localparam logic [4:0] ST_FETCH_REQ    = 5'd11;
    localparam logic [4:0] ST_FETCH_RSP    = 5'd12;
    localparam logic [4:0] ST_DECODE_CHK   = 5'd13;
    localparam logic [4:0] ST_RF_RS1_REQ   = 5'd14;
    localparam logic [4:0] ST_RF_RS1_CAP   = 5'd15;
    localparam logic [4:0] ST_RF_RS2_REQ   = 5'd16;
    localparam logic [4:0] ST_RF_RS2_CAP   = 5'd17;
    localparam logic [4:0] ST_EXEC_LANE    = 5'd18;
    localparam logic [4:0] ST_DIV_WAIT     = 5'd19;
    localparam logic [4:0] ST_MEM_CHK      = 5'd20;
    localparam logic [4:0] ST_MEM_STEP     = 5'd21;
    localparam logic [4:0] ST_MEM_RD_REQ   = 5'd22;
    localparam logic [4:0] ST_MEM_RD_RSP   = 5'd23;
    localparam logic [4:0] ST_MEM_WR_REQ   = 5'd24;
    localparam logic [4:0] ST_MEM_WR_RSP   = 5'd25;
    localparam logic [4:0] ST_SRAM_RD_WAIT = 5'd26;
    localparam logic [4:0] ST_WB_RF        = 5'd27;
    localparam logic [4:0] ST_RETIRE       = 5'd28;
    localparam logic [4:0] ST_FAULT        = 5'd29;
    localparam logic [4:0] ST_GRID_MUL     = 5'd30;

    // -------------------------------------------------------------------------
    // MMIO & command queue registers
    // -------------------------------------------------------------------------
    logic [4:0]  state_q;
    logic [31:0] head_q;
    logic [31:0] tail_q;
    logic        busy_q;
    logic        faulted_q;
    logic [3:0]  error_q;
    logic [31:0] fault_pc_q;
    logic [31:0] fault_block_q;
    logic [31:0] fault_thread_q;

    // Descriptor buffer & command parameters
    logic [16*32-1:0] desc_q;
    logic [3:0]       desc_idx_q;
    logic             grid_mul_phase_q;

    logic [31:0] copy_dst_q;
    logic [31:0] copy_src_q;
    logic [31:0] copy_rem_q;
    logic [7:0]  copy_byte_q;

    logic [31:0] entry_pc_q;
    logic [31:0] args_ptr_q;
    logic [31:0] grid_x_q;
    logic [31:0] grid_y_q;
    logic [31:0] grid_z_q;
    logic [31:0] block_x_q;
    logic [31:0] block_y_q;
    logic [31:0] block_z_q;
    logic [31:0] shared_bytes_q;
    logic [31:0] total_blocks_q;
    logic [31:0] cur_block_q;
    logic [31:0] block_idx_x_q;
    logic [31:0] block_idx_y_q;
    logic [31:0] block_idx_z_q;
    logic [7:0]  block_threads_q;
    logic [3:0]  block_warps_q;

    // Per-block warp state (flattened vectors for 3-tool SV-2012 compliance)
    logic [3:0]        warp_rr_cursor_q;
    logic [P*W-1:0]    valid_mask_q;
    logic [P*W-1:0]    exited_mask_q;
    logic [P*W-1:0]    parked_mask_q;
    logic [P*4-1:0]    lane_cursor_q;
    logic [P*W*32-1:0] lane_pc_q;
    logic [P*W*8-1:0]  thread_x_q;
    logic [P*W*8-1:0]  thread_y_q;
    logic [P*W*8-1:0]  thread_z_q;

    // Join & barrier slots
    logic [P-1:0]      join_active_q;
    logic [P*32-1:0]   join_pc_q;
    logic [P*W-1:0]    join_arrived_q;
    logic              bar_active_q;
    logic [31:0]       bar_pc_q;
    logic [P*W-1:0]    bar_arrived_q;

    // Per-warp-instruction execution buffers
    logic [3:0]        cur_warp_q;
    logic [3:0]        cur_leader_q;
    logic [31:0]       cur_pc_q;
    logic [W-1:0]      cur_active_mask_q;
    logic [31:0]       cur_insn_q;
    logic [3:0]        lane_idx_q;
    logic [4:0]        rf_init_reg_q;
    logic [7:0]        rf_init_tid_q;
    logic [7:0]        init_tx_q;
    logic [7:0]        init_ty_q;
    logic [7:0]        init_tz_q;

    logic [W*32-1:0]   snap_rs1_q;
    logic [W*32-1:0]   snap_rs2_q;
    logic [W*32-1:0]   res_rd_q;
    logic [W-1:0]      res_rd_we_q;
    logic [W*32-1:0]   next_pc_buf_q;
    logic [W-1:0]      mem_valid_buf_q;
    logic [1:0]        mem_kind_buf_q;
    logic [2:0]        mem_size_buf_q;
    logic [W*32-1:0]   mem_addr_buf_q;
    logic [W*32-1:0]   mem_rval_buf_q;
    logic [W*32-1:0]   mem_wval_buf_q;
    logic [31:0]       cur_mem_addr_q;
    logic [31:0]       cur_mem_wval_q;
    logic              cur_mem_shared_q;

    // Synchronous retirement trace outputs
    logic              ret_valid_q;
    logic [31:0]       ret_block_q;
    logic [3:0]        ret_warp_q;
    logic [31:0]       ret_pc_q;
    logic [31:0]       ret_insn_q;
    logic [W-1:0]      ret_active_mask_q;
    logic [W*32-1:0]   ret_next_pc_q;
    logic [W-1:0]      ret_rd_we_q;
    logic [4:0]        ret_rd_q;
    logic [W*32-1:0]   ret_rd_val_q;
    logic [W-1:0]      ret_mem_valid_q;
    logic [1:0]        ret_mem_kind_q;
    logic [2:0]        ret_mem_size_q;
    logic [W*32-1:0]   ret_mem_addr_q;
    logic [W*32-1:0]   ret_mem_rval_q;
    logic [W*32-1:0]   ret_mem_wval_q;
    logic [3:0]        ret_fault_err_q;
    logic [31:0]       ret_fault_thread_q;

    // Submodule wires
    logic        desc_is_launch;
    logic        desc_is_copy;
    logic        desc_valid;
    logic [7:0]  desc_block_threads;

    logic        sched_block_done;
    logic        sched_has_runnable;
    logic [3:0]  sched_sel_warp;
    logic [3:0]  sched_sel_leader;
    logic [31:0] sched_sel_pc;
    logic [W-1:0] sched_sel_active_mask;
    logic [3:0]  sched_next_warp_rr;
    logic [3:0]  sched_next_lane_cur;

    logic [6:0]  dec_opcode;
    logic [4:0]  dec_rd;
    logic [2:0]  dec_funct3;
    logic [4:0]  dec_rs1;
    logic [4:0]  dec_rs2;
    logic [6:0]  dec_funct7;
    logic [11:0] dec_csr_num;
    logic [31:0] dec_imm;
    logic        dec_writes_rd;
    logic        dec_is_div;
    logic        dec_is_load;
    logic        dec_is_store;
    logic        dec_is_branch;
    logic        dec_is_jal;
    logic        dec_is_jalr;
    logic        dec_is_fence;
    logic        dec_is_csr;
    logic        dec_is_custom0;
    logic        dec_is_tg_exit;
    logic        dec_is_tg_split;
    logic        dec_is_tg_join;
    logic        dec_is_tg_bar;
    logic        dec_is_tg_ballot;
    logic        dec_is_tg_shfl;
    logic        dec_is_tg_lds;
    logic        dec_is_tg_sts;
    logic        dec_is_tg_addw;
    logic        dec_is_tg_swapw;
    logic        dec_illegal;

    logic [31:0] cur_rs1;
    logic [31:0] cur_rs2;
    logic [31:0] alu_res;
    logic        alu_branch_taken;

    logic        div_start;
    logic        div_done;
    logic [31:0] div_res;

    logic                 rf_we;
    logic [RF_ADDR_W-1:0] rf_addr;
    logic [31:0]          rf_wdata;
    logic [31:0]          rf_rdata;

    logic                   sram_we;
    logic [3:0]             sram_wstrb;
    logic [SRAM_ADDR_W-1:0] sram_addr;
    logic [31:0]            sram_wdata;
    logic [31:0]            sram_rdata;

    logic [31:0] ac_addr;
    logic [2:0]  ac_size;
    logic        ac_is_write;
    logic [7:0]  ac_tid;
    logic        ac_ok;
    logic        ac_is_shared;

    logic [31:0] csr_val;
    logic [7:0]  cur_tid;
    logic [7:0]  cur_tx;
    logic [7:0]  cur_ty;
    logic [7:0]  cur_tz;
    logic [W-1:0] cur_warp_valid;

    // -------------------------------------------------------------------------
    // Submodule instances
    // -------------------------------------------------------------------------
    tg_desc_check #(
        .P(P),
        .W(W),
        .SHARED_CAPACITY(SHARED_CAPACITY),
        .FEATURES(K_FEATURES)
    ) u_desc_check (
        .desc_i          (desc_q),
        .is_launch_o     (desc_is_launch),
        .is_copy_o       (desc_is_copy),
        .valid_o         (desc_valid),
        .block_threads_o (desc_block_threads)
    );

    tg_warp_sched #(
        .P(P),
        .W(W)
    ) u_warp_sched (
        .block_warps_i         (block_warps_q),
        .warp_rr_cursor_i      (warp_rr_cursor_q),
        .valid_mask_i          (valid_mask_q),
        .exited_mask_i         (exited_mask_q),
        .parked_mask_i         (parked_mask_q),
        .lane_cursor_i         (lane_cursor_q),
        .lane_pc_i             (lane_pc_q),
        .block_done_o          (sched_block_done),
        .has_runnable_o        (sched_has_runnable),
        .sel_warp_o            (sched_sel_warp),
        .sel_leader_o          (sched_sel_leader),
        .sel_pc_o              (sched_sel_pc),
        .sel_active_mask_o     (sched_sel_active_mask),
        .next_warp_rr_cursor_o (sched_next_warp_rr),
        .next_lane_cursor_o    (sched_next_lane_cur)
    );

    tg_decoder u_decoder (
        .insn_i         (cur_insn_q),
        .opcode_o       (dec_opcode),
        .rd_o           (dec_rd),
        .funct3_o       (dec_funct3),
        .rs1_o          (dec_rs1),
        .rs2_o          (dec_rs2),
        .funct7_o       (dec_funct7),
        .csr_num_o      (dec_csr_num),
        .imm_o          (dec_imm),
        .writes_rd_o    (dec_writes_rd),
        .is_div_o       (dec_is_div),
        .is_load_o      (dec_is_load),
        .is_store_o     (dec_is_store),
        .is_branch_o    (dec_is_branch),
        .is_jal_o       (dec_is_jal),
        .is_jalr_o      (dec_is_jalr),
        .is_fence_o     (dec_is_fence),
        .is_csr_o       (dec_is_csr),
        .is_custom0_o   (dec_is_custom0),
        .is_tg_exit_o   (dec_is_tg_exit),
        .is_tg_split_o  (dec_is_tg_split),
        .is_tg_join_o   (dec_is_tg_join),
        .is_tg_bar_o    (dec_is_tg_bar),
        .is_tg_ballot_o (dec_is_tg_ballot),
        .is_tg_shfl_o   (dec_is_tg_shfl),
        .is_tg_lds_o    (dec_is_tg_lds),
        .is_tg_sts_o    (dec_is_tg_sts),
        .is_tg_addw_o   (dec_is_tg_addw),
        .is_tg_swapw_o  (dec_is_tg_swapw),
        .illegal_o      (dec_illegal)
    );

    tg_int_alu u_alu (
        .opcode_i       (dec_opcode),
        .funct3_i       (dec_funct3),
        .funct7_i       (dec_funct7),
        .pc_i           (cur_pc_q),
        .rs1_i          (cur_rs1),
        .rs2_i          (cur_rs2),
        .imm_i          (dec_imm),
        .res_o          (alu_res),
        .branch_taken_o (alu_branch_taken)
    );

    tg_int_div u_div (
        .clk         (clk),
        .rst_n       (rst_n),
        .start_i     (div_start),
        .is_signed_i (~dec_funct3[0]),
        .is_rem_i    (dec_funct3[1]),
        .dividend_i  (cur_rs1),
        .divisor_i   (cur_rs2),
        .done_o      (div_done),
        .result_o    (div_res)
    );

    tg_regfile #(
        .P(P),
        .W(W),
        .ADDR_W(RF_ADDR_W)
    ) u_regfile (
        .clk     (clk),
        .we_i    (rf_we),
        .addr_i  (rf_addr),
        .wdata_i (rf_wdata),
        .rdata_o (rf_rdata)
    );

    tg_shared_sram #(
        .SHARED_BYTES(SHARED_CAPACITY),
        .ADDR_W(SRAM_ADDR_W)
    ) u_shared_sram (
        .clk     (clk),
        .we_i    (sram_we),
        .wstrb_i (sram_wstrb),
        .addr_i  (sram_addr),
        .wdata_i (sram_wdata),
        .rdata_o (sram_rdata)
    );

    tg_addr_check u_addr_check (
        .addr_i         (ac_addr),
        .size_i         (ac_size),
        .is_write_i     (ac_is_write),
        .tid_i          (ac_tid),
        .shared_bytes_i (shared_bytes_q),
        .ok_o           (ac_ok),
        .is_shared_o    (ac_is_shared)
    );

    tg_csr_read #(
        .W(W),
        .FEATURES(K_FEATURES)
    ) u_csr_read (
        .csr_num_i      (dec_csr_num),
        .thread_idx_x_i (cur_tx),
        .thread_idx_y_i (cur_ty),
        .thread_idx_z_i (cur_tz),
        .lane_id_i      (lane_idx_q),
        .warp_id_i      (cur_warp_q),
        .active_mask_i  (cur_active_mask_q),
        .valid_mask_i   (cur_warp_valid),
        .block_idx_x_i  (block_idx_x_q),
        .block_idx_y_i  (block_idx_y_q),
        .block_idx_z_i  (block_idx_z_q),
        .block_dim_x_i  (block_x_q),
        .block_dim_y_i  (block_y_q),
        .block_dim_z_i  (block_z_q),
        .grid_dim_x_i   (grid_x_q),
        .grid_dim_y_i   (grid_y_q),
        .grid_dim_z_i   (grid_z_q),
        .shared_bytes_i (shared_bytes_q),
        .csr_val_o      (csr_val)
    );

    // -------------------------------------------------------------------------
    // Combinational helpers: MMIO read, lane operand mux, RF/SRAM/MEM ports
    // -------------------------------------------------------------------------
    logic        is_mem_op;
    logic        is_atomic_op;
    logic        is_shared_custom;
    logic [2:0]  mem_op_size;
    logic        mem_op_is_write;
    logic [8:0]  block_warps_calc;
    logic [W-1:0] ballot_mask;
    logic [W-1:0] split_fall_mask;
    logic [W-1:0] split_jump_mask;
    logic        split_b_uniform;
    logic [31:0] cur_eff_addr;
    logic        unused_sigs;
    logic [3:0]  split_bad_lane;
    logic [3:0]  split_jump_first;
    logic [31:0] split_target_b;
    logic        any_warp_exited;
    logic [31:0] deadlock_pc;
    logic [31:0] shfl_val;
    logic [31:0] load_fmt_val;
    logic [31:0] raw_mem_word;
    logic [3:0]  store_wstrb;
    logic [31:0] store_wdata;
    logic [31:0] ring_word_addr;
    logic [31:0] copy_rd_word_addr;
    logic [31:0] copy_wr_word_addr;
    logic [3:0]  copy_wr_strb;
    logic [31:0] copy_wr_data;
    logic [31:0] init_stack_top;
    logic [RF_ADDR_W-1:0] rf_lane_base;
    logic [RF_ADDR_W-1:0] rf_init_addr;
    logic        cur_lane_active;
    logic [31:0] lane_next_pc_val;
    logic        lane_target_misaligned;
    logic [63:0] grid_mul_res;
    logic [31:0] grid_mul_a;
    logic [31:0] grid_mul_b;

    always_comb begin
        // MMIO read mux (offsets 0x00..0x28)
        mmio_rdata_o = 32'd0;
        if (mmio_addr_i[1:0] == 2'b00) begin
            case (mmio_addr_i)
                12'h000: mmio_rdata_o = K_ABI_VERSION;
                12'h004: mmio_rdata_o = K_FEATURES;
                12'h008: mmio_rdata_o = {L[7:0], W[7:0], P[7:0], 8'd1};
                12'h00C: mmio_rdata_o = SHARED_CAPACITY[31:0];
                12'h010: mmio_rdata_o = head_q;
                12'h014: mmio_rdata_o = tail_q;
                12'h018: mmio_rdata_o = {30'd0, faulted_q, busy_q};
                12'h01C: mmio_rdata_o = {28'd0, error_q};
                12'h020: mmio_rdata_o = fault_pc_q;
                12'h024: mmio_rdata_o = fault_block_q;
                12'h028: mmio_rdata_o = fault_thread_q;
                default: mmio_rdata_o = 32'd0;
            endcase
        end

        // Current lane operand & thread coordinate muxes
        cur_tid         = {4'd0, cur_warp_q} * W[7:0] + {4'd0, lane_idx_q};
        cur_lane_active = cur_active_mask_q[lane_idx_q[LW-1:0]];
        cur_rs1         = snap_rs1_q[lane_idx_q[LW-1:0]*32 +: 32];
        cur_rs2         = snap_rs2_q[lane_idx_q[LW-1:0]*32 +: 32];

        cur_tx = 8'd0;
        cur_ty = 8'd0;
        cur_tz = 8'd0;
        cur_warp_valid = '0;
        for (int unsigned w = 0; w < P; w = w + 1) begin
            if (w[3:0] == cur_warp_q) begin
                cur_warp_valid = valid_mask_q[w*W +: W];
                for (int unsigned i = 0; i < W; i = i + 1) begin
                    if (i[3:0] == lane_idx_q) begin
                        cur_tx = thread_x_q[(w*W + i)*8 +: 8];
                        cur_ty = thread_y_q[(w*W + i)*8 +: 8];
                        cur_tz = thread_z_q[(w*W + i)*8 +: 8];
                    end
                end
            end
        end

        // Classify memory instructions
        is_atomic_op     = dec_is_tg_addw || dec_is_tg_swapw;
        is_shared_custom = dec_is_tg_lds || dec_is_tg_sts;
        is_mem_op        = dec_is_load || dec_is_store || is_shared_custom || is_atomic_op;

        if (dec_is_load) begin
            case (dec_funct3)
                3'd0, 3'd4: mem_op_size = 3'd1;
                3'd1, 3'd5: mem_op_size = 3'd2;
                default:    mem_op_size = 3'd4;
            endcase
            mem_op_is_write = 1'b0;
        end else if (dec_is_store) begin
            case (dec_funct3)
                3'd0:    mem_op_size = 3'd1;
                3'd1:    mem_op_size = 3'd2;
                default: mem_op_size = 3'd4;
            endcase
            mem_op_is_write = 1'b1;
        end else if (dec_is_tg_lds) begin
            mem_op_size     = 3'd4;
            mem_op_is_write = 1'b0;
        end else if (dec_is_tg_sts) begin
            mem_op_size     = 3'd4;
            mem_op_is_write = 1'b1;
        end else begin
            mem_op_size     = 3'd4;
            mem_op_is_write = 1'b1;
        end

        if (is_shared_custom) begin
            if (cur_rs1 <= 32'h0000_FFFF) begin
                cur_eff_addr = K_SHARED_BASE + cur_rs1;
            end else begin
                // Guaranteed out-of-range fault address
                cur_eff_addr = 32'hFFFF_FFFC;
            end
        end else if (is_atomic_op) begin
            cur_eff_addr = cur_rs1;
        end else begin
            cur_eff_addr = cur_rs1 + dec_imm;
        end

        ac_addr     = cur_eff_addr;
        ac_size     = mem_op_size;
        ac_is_write = mem_op_is_write;
        ac_tid      = cur_tid;

        // Collective combinational helpers (ballot, split, shfl, deadlock pc)
        block_warps_calc = ({1'b0, block_threads_q} + W[8:0] - 9'd1) >> LW;
        unused_sigs      = desc_is_launch | dec_is_fence | dec_is_custom0 | (|block_warps_calc[8:4]);
        ballot_mask      = '0;
        split_fall_mask  = '0;
        split_jump_mask  = '0;
        split_target_b   = snap_rs2_q[cur_leader_q[LW-1:0]*32 +: 32];
        split_b_uniform  = 1'b1;
        split_bad_lane   = cur_leader_q;
        split_jump_first = cur_leader_q;
        for (int i = W - 1; i >= 0; i = i - 1) begin
            if (cur_active_mask_q[i]) begin
                if (snap_rs1_q[i*32 +: 32] != 32'd0) begin
                    ballot_mask[i]     = 1'b1;
                    split_fall_mask[i] = 1'b1;
                end else begin
                    split_jump_mask[i] = 1'b1;
                    split_jump_first   = i[3:0];
                end
                if (snap_rs2_q[i*32 +: 32] != split_target_b) begin
                    split_b_uniform = 1'b0;
                    split_bad_lane  = i[3:0];
                end
            end
        end

        any_warp_exited = 1'b0;
        deadlock_pc     = 32'hFFFF_FFFF;
        for (int w = P - 1; w >= 0; w = w - 1) begin
            if (w < {28'd0, block_warps_q}) begin
                if ((exited_mask_q[w*W +: W] & valid_mask_q[w*W +: W]) != '0) begin
                    any_warp_exited = 1'b1;
                end
                if (join_active_q[w]) begin
                    deadlock_pc = join_pc_q[w*32 +: 32];
                end
            end
        end
        if (bar_active_q) begin
            deadlock_pc = bar_pc_q;
        end

        shfl_val = 32'd0;
        if ((cur_rs2 < W[31:0]) && cur_active_mask_q[cur_rs2[LW-1:0]]) begin
            shfl_val = snap_rs1_q[cur_rs2[LW-1:0]*32 +: 32];
        end

    end

    always_comb begin
        // Next PC and alignment check for branch / jal / jalr (depends on alu_branch_taken)
        lane_target_misaligned = 1'b0;
        lane_next_pc_val       = cur_pc_q + 32'd4;
        if (dec_is_jal) begin
            lane_next_pc_val       = cur_pc_q + dec_imm;
            lane_target_misaligned = (lane_next_pc_val[1:0] != 2'b00);
        end else if (dec_is_jalr) begin
            lane_next_pc_val       = (cur_rs1 + dec_imm) & 32'hFFFF_FFFE;
            lane_target_misaligned = (lane_next_pc_val[1:0] != 2'b00);
        end else if (dec_is_branch) begin
            if (alu_branch_taken) begin
                lane_next_pc_val       = cur_pc_q + dec_imm;
                lane_target_misaligned = (lane_next_pc_val[1:0] != 2'b00);
            end
        end

        // Shared SRAM port mux (depends on ac_is_shared)
        sram_we    = 1'b0;
        sram_wstrb = 4'b0000;
        sram_addr  = (state_q == ST_MEM_STEP) ? cur_eff_addr[SRAM_ADDR_W+1:2]
                                              : cur_mem_addr_q[SRAM_ADDR_W+1:2];
        sram_wdata = store_wdata;
        if (state_q == ST_MEM_STEP && cur_lane_active && ac_is_shared) begin
            if (dec_is_store || dec_is_tg_sts) begin
                sram_we = 1'b1;
                if (dec_is_store) begin
                    case (dec_funct3)
                        3'd0: begin
                            sram_wstrb = 4'b0001 << cur_eff_addr[1:0];
                            sram_wdata = {4{cur_rs2[7:0]}};
                        end
                        3'd1: begin
                            sram_wstrb = cur_eff_addr[1] ? 4'b1100 : 4'b0011;
                            sram_wdata = {2{cur_rs2[15:0]}};
                        end
                        default: begin
                            sram_wstrb = 4'b1111;
                            sram_wdata = cur_rs2;
                        end
                    endcase
                end else begin
                    sram_wstrb = 4'b1111;
                    sram_wdata = cur_rs2;
                end
            end
        end else if (state_q == ST_SRAM_RD_WAIT && is_atomic_op) begin
            sram_we    = 1'b1;
            sram_wstrb = 4'b1111;
            sram_wdata = dec_is_tg_addw ? (sram_rdata + cur_rs2) : cur_rs2;
        end
    end

    always_comb begin
        // Sub-word load extraction / sign-extension
        raw_mem_word = cur_mem_shared_q ? sram_rdata : mem_rsp_rdata_i;
        load_fmt_val = raw_mem_word;
        if (dec_is_load) begin
            case (dec_funct3)
                3'd0: begin // LB
                    case (cur_mem_addr_q[1:0])
                        2'd0: load_fmt_val = {{24{raw_mem_word[7]}},  raw_mem_word[7:0]};
                        2'd1: load_fmt_val = {{24{raw_mem_word[15]}}, raw_mem_word[15:8]};
                        2'd2: load_fmt_val = {{24{raw_mem_word[23]}}, raw_mem_word[23:16]};
                        2'd3: load_fmt_val = {{24{raw_mem_word[31]}}, raw_mem_word[31:24]};
                    endcase
                end
                3'd4: begin // LBU
                    case (cur_mem_addr_q[1:0])
                        2'd0: load_fmt_val = {24'd0, raw_mem_word[7:0]};
                        2'd1: load_fmt_val = {24'd0, raw_mem_word[15:8]};
                        2'd2: load_fmt_val = {24'd0, raw_mem_word[23:16]};
                        2'd3: load_fmt_val = {24'd0, raw_mem_word[31:24]};
                    endcase
                end
                3'd1: begin // LH
                    if (cur_mem_addr_q[1]) begin
                        load_fmt_val = {{16{raw_mem_word[31]}}, raw_mem_word[31:16]};
                    end else begin
                        load_fmt_val = {{16{raw_mem_word[15]}}, raw_mem_word[15:0]};
                    end
                end
                3'd5: begin // LHU
                    if (cur_mem_addr_q[1]) begin
                        load_fmt_val = {16'd0, raw_mem_word[31:16]};
                    end else begin
                        load_fmt_val = {16'd0, raw_mem_word[15:0]};
                    end
                end
                default: load_fmt_val = raw_mem_word; // LW
            endcase
        end

        // Sub-word store lane alignment & byte write strobe
        store_wstrb = 4'b1111;
        store_wdata = cur_mem_wval_q;
        if (dec_is_store) begin
            case (dec_funct3)
                3'd0: begin // SB
                    store_wstrb = 4'b0001 << cur_mem_addr_q[1:0];
                    store_wdata = {4{cur_mem_wval_q[7:0]}};
                end
                3'd1: begin // SH
                    store_wstrb = cur_mem_addr_q[1] ? 4'b1100 : 4'b0011;
                    store_wdata = {2{cur_mem_wval_q[15:0]}};
                end
                default: begin // SW
                    store_wstrb = 4'b1111;
                    store_wdata = cur_mem_wval_q;
                end
            endcase
        end

        // Grid product multiplier (2-cycle: grid_x * grid_y, then * grid_z)
        grid_mul_a   = grid_mul_phase_q ? total_blocks_q : grid_x_q;
        grid_mul_b   = grid_mul_phase_q ? grid_z_q       : grid_y_q;
        grid_mul_res = {32'd0, grid_mul_a} * {32'd0, grid_mul_b};

        // Register file port mux
        rf_lane_base = ({cur_warp_q[PW-1:0], lane_idx_q[LW-1:0], 5'd0});
        rf_init_addr = {rf_init_tid_q[RF_ADDR_W-6:0], rf_init_reg_q};
        init_stack_top = K_STACK_BASE + ({11'd0, rf_init_tid_q, 13'd0} + 32'h0000_2000);

        rf_we    = 1'b0;
        rf_addr  = '0;
        rf_wdata = 32'd0;
        if (state_q == ST_RF_INIT) begin
            rf_we   = 1'b1;
            rf_addr = rf_init_addr;
            if (rf_init_reg_q == 5'd1) begin
                rf_wdata = K_EXIT_STUB;
            end else if (rf_init_reg_q == 5'd2) begin
                rf_wdata = init_stack_top;
            end else if (rf_init_reg_q == 5'd10) begin
                rf_wdata = args_ptr_q;
            end else begin
                rf_wdata = 32'd0;
            end
        end else if (state_q == ST_RF_RS1_REQ) begin
            rf_addr = rf_lane_base | {{(RF_ADDR_W-5){1'b0}}, dec_rs1};
        end else if (state_q == ST_RF_RS2_REQ) begin
            rf_addr = rf_lane_base | {{(RF_ADDR_W-5){1'b0}}, dec_rs2};
        end else if (state_q == ST_WB_RF) begin
            rf_addr  = rf_lane_base | {{(RF_ADDR_W-5){1'b0}}, dec_rd};
            rf_wdata = res_rd_q[lane_idx_q[LW-1:0]*32 +: 32];
            rf_we    = res_rd_we_q[lane_idx_q[LW-1:0]] && (dec_rd != 5'd0);
        end

        // Divider start pulse
        div_start = (state_q == ST_EXEC_LANE) && cur_lane_active && dec_is_div;

        // Global memory request port mux (blocking ready/valid, stable under stall)
        ring_word_addr    = K_RING_BASE + {18'd0, head_q[7:0], desc_idx_q, 2'b00};
        copy_rd_word_addr = {copy_src_q[31:2], 2'b00};
        copy_wr_word_addr = {copy_dst_q[31:2], 2'b00};
        copy_wr_strb      = 4'b0001 << copy_dst_q[1:0];
        copy_wr_data      = {4{copy_byte_q}};

        mem_req_valid_o = 1'b0;
        mem_req_we_o    = 1'b0;
        mem_req_addr_o  = 32'd0;
        mem_req_wdata_o = 32'd0;
        mem_req_wstrb_o = 4'b0000;

        case (state_q)
            ST_DESC_RD_REQ: begin
                mem_req_valid_o = 1'b1;
                mem_req_we_o    = 1'b0;
                mem_req_addr_o  = ring_word_addr;
            end
            ST_COPY_RD_REQ: begin
                mem_req_valid_o = 1'b1;
                mem_req_we_o    = 1'b0;
                mem_req_addr_o  = copy_rd_word_addr;
            end
            ST_COPY_WR_REQ: begin
                mem_req_valid_o = 1'b1;
                mem_req_we_o    = 1'b1;
                mem_req_addr_o  = copy_wr_word_addr;
                mem_req_wdata_o = copy_wr_data;
                mem_req_wstrb_o = copy_wr_strb;
            end
            ST_FETCH_REQ: begin
                mem_req_valid_o = 1'b1;
                mem_req_we_o    = 1'b0;
                mem_req_addr_o  = cur_pc_q;
            end
            ST_MEM_RD_REQ: begin
                mem_req_valid_o = 1'b1;
                mem_req_we_o    = 1'b0;
                mem_req_addr_o  = {cur_mem_addr_q[31:2], 2'b00};
            end
            ST_MEM_WR_REQ: begin
                mem_req_valid_o = 1'b1;
                mem_req_we_o    = 1'b1;
                mem_req_addr_o  = {cur_mem_addr_q[31:2], 2'b00};
                mem_req_wdata_o = store_wdata;
                mem_req_wstrb_o = store_wstrb;
            end
            default: begin
                mem_req_valid_o = 1'b0;
            end
        endcase
    end

    // Combinational helper for tg.bar all-arrived check
    logic [P*W-1:0] bar_arrived_next;
    logic           bar_all_arrived_next;
    logic [W-1:0]   join_arrived_next;
    logic           cur_join_active;
    logic [31:0]    cur_join_pc;
    logic [W-1:0]   cur_join_arrived;
    logic [W-1:0]   cur_exited_mask;
    logic [31:0]    leader_tid_u32;

    always_comb begin
        leader_tid_u32 = {24'd0, ({4'd0, cur_warp_q} * W[7:0]) + {4'd0, cur_leader_q}};

        cur_join_active  = join_active_q[cur_warp_q[PW-1:0]];
        cur_join_pc      = join_pc_q[cur_warp_q[PW-1:0]*32 +: 32];
        cur_join_arrived = join_arrived_q[cur_warp_q[PW-1:0]*W +: W];
        cur_exited_mask  = exited_mask_q[cur_warp_q[PW-1:0]*W +: W];
        join_arrived_next = cur_join_arrived | cur_active_mask_q;

        bar_arrived_next = bar_arrived_q;
        bar_arrived_next[cur_warp_q[PW-1:0]*W +: W] =
            bar_arrived_q[cur_warp_q[PW-1:0]*W +: W] | cur_active_mask_q;

        bar_all_arrived_next = 1'b1;
        for (int unsigned w = 0; w < P; w = w + 1) begin
            if (w < {28'd0, block_warps_q}) begin
                if (bar_arrived_next[w*W +: W] != valid_mask_q[w*W +: W]) begin
                    bar_all_arrived_next = 1'b0;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Main sequential FSM
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q            <= ST_IDLE;
            head_q             <= 32'd0;
            tail_q             <= 32'd0;
            busy_q             <= 1'b0;
            faulted_q          <= 1'b0;
            error_q            <= ERR_NONE;
            fault_pc_q         <= 32'hFFFF_FFFF;
            fault_block_q      <= 32'hFFFF_FFFF;
            fault_thread_q     <= 32'hFFFF_FFFF;
            desc_q             <= '0;
            desc_idx_q         <= 4'd0;
            grid_mul_phase_q   <= 1'b0;
            copy_dst_q         <= 32'd0;
            copy_src_q         <= 32'd0;
            copy_rem_q         <= 32'd0;
            copy_byte_q        <= 8'd0;
            entry_pc_q         <= 32'd0;
            args_ptr_q         <= 32'd0;
            grid_x_q           <= 32'd0;
            grid_y_q           <= 32'd0;
            grid_z_q           <= 32'd0;
            block_x_q          <= 32'd0;
            block_y_q          <= 32'd0;
            block_z_q          <= 32'd0;
            shared_bytes_q     <= 32'd0;
            total_blocks_q     <= 32'd0;
            cur_block_q        <= 32'd0;
            block_idx_x_q      <= 32'd0;
            block_idx_y_q      <= 32'd0;
            block_idx_z_q      <= 32'd0;
            block_threads_q    <= 8'd0;
            block_warps_q      <= 4'd0;
            warp_rr_cursor_q   <= 4'd0;
            valid_mask_q       <= '0;
            exited_mask_q      <= '0;
            parked_mask_q      <= '0;
            lane_cursor_q      <= '0;
            lane_pc_q          <= '0;
            thread_x_q         <= '0;
            thread_y_q         <= '0;
            thread_z_q         <= '0;
            join_active_q      <= '0;
            join_pc_q          <= '0;
            join_arrived_q     <= '0;
            bar_active_q       <= 1'b0;
            bar_pc_q           <= 32'd0;
            bar_arrived_q      <= '0;
            cur_warp_q         <= 4'd0;
            cur_leader_q       <= 4'd0;
            cur_pc_q           <= 32'd0;
            cur_active_mask_q  <= '0;
            cur_insn_q         <= 32'd0;
            lane_idx_q         <= 4'd0;
            rf_init_reg_q      <= 5'd0;
            rf_init_tid_q      <= 8'd0;
            init_tx_q          <= 8'd0;
            init_ty_q          <= 8'd0;
            init_tz_q          <= 8'd0;
            snap_rs1_q         <= '0;
            snap_rs2_q         <= '0;
            res_rd_q           <= '0;
            res_rd_we_q        <= '0;
            next_pc_buf_q      <= '0;
            mem_valid_buf_q    <= '0;
            mem_kind_buf_q     <= 2'd0;
            mem_size_buf_q     <= 3'd4;
            mem_addr_buf_q     <= '0;
            mem_rval_buf_q     <= '0;
            mem_wval_buf_q     <= '0;
            cur_mem_addr_q     <= 32'd0;
            cur_mem_wval_q     <= 32'd0;
            cur_mem_shared_q   <= 1'b0;
            ret_valid_q        <= 1'b0;
            ret_block_q        <= 32'd0;
            ret_warp_q         <= 4'd0;
            ret_pc_q           <= 32'd0;
            ret_insn_q         <= 32'd0;
            ret_active_mask_q  <= '0;
            ret_next_pc_q      <= '0;
            ret_rd_we_q        <= '0;
            ret_rd_q           <= 5'd0;
            ret_rd_val_q       <= '0;
            ret_mem_valid_q    <= '0;
            ret_mem_kind_q     <= 2'd0;
            ret_mem_size_q     <= 3'd4;
            ret_mem_addr_q     <= '0;
            ret_mem_rval_q     <= '0;
            ret_mem_wval_q     <= '0;
            ret_fault_err_q    <= ERR_NONE;
            ret_fault_thread_q <= 32'hFFFF_FFFF;
        end else begin
            // Default: retirement pulse is single-cycle
            ret_valid_q <= 1'b0;

            // Host MMIO RESET (offset 0x2C, bit 0) overrides everything synchronously
            if (mmio_wr_en_i && mmio_addr_i == 12'h02C && mmio_wdata_i[0]) begin
                state_q            <= ST_IDLE;
                head_q             <= 32'd0;
                tail_q             <= 32'd0;
                busy_q             <= 1'b0;
                faulted_q          <= 1'b0;
                error_q            <= ERR_NONE;
                fault_pc_q         <= 32'hFFFF_FFFF;
                fault_block_q      <= 32'hFFFF_FFFF;
                fault_thread_q     <= 32'hFFFF_FFFF;
                join_active_q      <= '0;
                bar_active_q       <= 1'b0;
                ret_fault_err_q    <= ERR_NONE;
                ret_fault_thread_q <= 32'hFFFF_FFFF;
            end else begin
                // Host MMIO TAIL doorbell write (offset 0x14)
                if (mmio_wr_en_i && mmio_addr_i == 12'h014 && !faulted_q) begin
                    if ((mmio_wdata_i - head_q) > 32'd256) begin
                        faulted_q      <= 1'b1;
                        busy_q         <= 1'b0;
                        error_q        <= ERR_QDSC;
                        fault_pc_q     <= 32'hFFFF_FFFF;
                        fault_block_q  <= 32'hFFFF_FFFF;
                        fault_thread_q <= 32'hFFFF_FFFF;
                        state_q        <= ST_FAULT;
                    end else begin
                        tail_q <= mmio_wdata_i;
                        if (mmio_wdata_i != head_q) begin
                            busy_q <= 1'b1;
                        end
                    end
                end

                if (!faulted_q && !(mmio_wr_en_i && mmio_addr_i == 12'h014 && ((mmio_wdata_i - head_q) > 32'd256))) begin
                    case (state_q)
                        ST_IDLE: begin
                            if (head_q != tail_q) begin
                                busy_q     <= 1'b1;
                                desc_idx_q <= 4'd0;
                                state_q    <= ST_DESC_RD_REQ;
                            end else begin
                                busy_q <= 1'b0;
                            end
                        end

                        ST_DESC_RD_REQ: begin
                            if (mem_req_ready_i) begin
                                state_q <= ST_DESC_RD_RSP;
                            end
                        end

                        ST_DESC_RD_RSP: begin
                            if (mem_rsp_valid_i) begin
                                for (int unsigned d = 0; d < 16; d = d + 1) begin
                                    if (d[3:0] == desc_idx_q) begin
                                        desc_q[d*32 +: 32] <= mem_rsp_rdata_i;
                                    end
                                end
                                if (desc_idx_q == 4'd15) begin
                                    state_q <= ST_DESC_CHECK;
                                end else begin
                                    desc_idx_q <= desc_idx_q + 4'd1;
                                    state_q    <= ST_DESC_RD_REQ;
                                end
                            end
                        end

                        ST_DESC_CHECK: begin
                            if (!desc_valid) begin
                                faulted_q      <= 1'b1;
                                busy_q         <= 1'b0;
                                error_q        <= ERR_QDSC;
                                fault_pc_q     <= 32'hFFFF_FFFF;
                                fault_block_q  <= 32'hFFFF_FFFF;
                                fault_thread_q <= 32'hFFFF_FFFF;
                                state_q        <= ST_FAULT;
                            end else if (desc_is_copy) begin
                                copy_dst_q <= desc_q[1*32 +: 32];
                                copy_src_q <= desc_q[2*32 +: 32];
                                copy_rem_q <= desc_q[3*32 +: 32];
                                state_q    <= ST_COPY_RD_REQ;
                            end else begin
                                entry_pc_q       <= desc_q[1*32 +: 32];
                                args_ptr_q       <= desc_q[2*32 +: 32];
                                grid_x_q         <= desc_q[4*32 +: 32];
                                grid_y_q         <= desc_q[5*32 +: 32];
                                grid_z_q         <= desc_q[6*32 +: 32];
                                block_x_q        <= desc_q[7*32 +: 32];
                                block_y_q        <= desc_q[8*32 +: 32];
                                block_z_q        <= desc_q[9*32 +: 32];
                                shared_bytes_q   <= desc_q[10*32 +: 32];
                                block_threads_q  <= desc_block_threads;
                                grid_mul_phase_q <= 1'b0;
                                state_q          <= ST_GRID_MUL;
                            end
                        end

                        ST_GRID_MUL: begin
                            if (grid_mul_res[63:32] != 32'd0) begin
                                faulted_q      <= 1'b1;
                                busy_q         <= 1'b0;
                                error_q        <= ERR_QDSC;
                                fault_pc_q     <= 32'hFFFF_FFFF;
                                fault_block_q  <= 32'hFFFF_FFFF;
                                fault_thread_q <= 32'hFFFF_FFFF;
                                state_q        <= ST_FAULT;
                            end else if (!grid_mul_phase_q) begin
                                total_blocks_q   <= grid_mul_res[31:0];
                                grid_mul_phase_q <= 1'b1;
                            end else begin
                                total_blocks_q <= grid_mul_res[31:0];
                                cur_block_q    <= 32'd0;
                                block_idx_x_q  <= 32'd0;
                                block_idx_y_q  <= 32'd0;
                                block_idx_z_q  <= 32'd0;
                                state_q        <= ST_BLK_INIT;
                            end
                        end

                        ST_COPY_RD_REQ: begin
                            if (mem_req_ready_i) begin
                                state_q <= ST_COPY_RD_RSP;
                            end
                        end

                        ST_COPY_RD_RSP: begin
                            if (mem_rsp_valid_i) begin
                                case (copy_src_q[1:0])
                                    2'd0: copy_byte_q <= mem_rsp_rdata_i[7:0];
                                    2'd1: copy_byte_q <= mem_rsp_rdata_i[15:8];
                                    2'd2: copy_byte_q <= mem_rsp_rdata_i[23:16];
                                    2'd3: copy_byte_q <= mem_rsp_rdata_i[31:24];
                                endcase
                                state_q <= ST_COPY_WR_REQ;
                            end
                        end

                        ST_COPY_WR_REQ: begin
                            if (mem_req_ready_i) begin
                                state_q <= ST_COPY_WR_RSP;
                            end
                        end

                        ST_COPY_WR_RSP: begin
                            if (mem_rsp_valid_i) begin
                                if (copy_rem_q == 32'd1) begin
                                    head_q  <= head_q + 32'd1;
                                    state_q <= ST_IDLE;
                                end else begin
                                    copy_src_q <= copy_src_q + 32'd1;
                                    copy_dst_q <= copy_dst_q + 32'd1;
                                    copy_rem_q <= copy_rem_q - 32'd1;
                                    state_q    <= ST_COPY_RD_REQ;
                                end
                            end
                        end

                        ST_BLK_INIT: begin
                            // Initialize per-block warp metadata; RF init runs next
                            block_warps_q    <= block_warps_calc[3:0];
                            warp_rr_cursor_q <= 4'd0;
                            exited_mask_q    <= '0;
                            parked_mask_q    <= '0;
                            lane_cursor_q    <= '0;
                            join_active_q    <= '0;
                            join_pc_q        <= '0;
                            join_arrived_q   <= '0;
                            bar_active_q     <= 1'b0;
                            bar_pc_q         <= 32'd0;
                            bar_arrived_q    <= '0;
                            for (int unsigned t = 0; t < P * W; t = t + 1) begin
                                valid_mask_q[t]            <= (t < {24'd0, block_threads_q});
                                lane_pc_q[t*32 +: 32]      <= entry_pc_q;
                            end
                            rf_init_tid_q <= 8'd0;
                            rf_init_reg_q <= 5'd0;
                            init_tx_q     <= 8'd0;
                            init_ty_q     <= 8'd0;
                            init_tz_q     <= 8'd0;
                            state_q       <= ST_RF_INIT;
                        end

                        ST_RF_INIT: begin
                            // Record thread_x/y/z once per tid (on reg 0) and write all 32 regs
                            if (rf_init_reg_q == 5'd0) begin
                                for (int unsigned t = 0; t < P * W; t = t + 1) begin
                                    if (t[7:0] == rf_init_tid_q) begin
                                        thread_x_q[t*8 +: 8] <= init_tx_q;
                                        thread_y_q[t*8 +: 8] <= init_ty_q;
                                        thread_z_q[t*8 +: 8] <= init_tz_q;
                                    end
                                end
                            end
                            if (rf_init_reg_q == 5'd31) begin
                                rf_init_reg_q <= 5'd0;
                                if ({1'b0, rf_init_tid_q} + 9'd1 >= {1'b0, block_threads_q}) begin
                                    state_q <= ST_SCHED;
                                end else begin
                                    rf_init_tid_q <= rf_init_tid_q + 8'd1;
                                    if ({24'd0, init_tx_q} + 32'd1 < block_x_q) begin
                                        init_tx_q <= init_tx_q + 8'd1;
                                    end else begin
                                        init_tx_q <= 8'd0;
                                        if ({24'd0, init_ty_q} + 32'd1 < block_y_q) begin
                                            init_ty_q <= init_ty_q + 8'd1;
                                        end else begin
                                            init_ty_q <= 8'd0;
                                            init_tz_q <= init_tz_q + 8'd1;
                                        end
                                    end
                                end
                            end else begin
                                rf_init_reg_q <= rf_init_reg_q + 5'd1;
                            end
                        end

                        ST_SCHED: begin
                            if (sched_block_done) begin
                                if (cur_block_q + 32'd1 >= total_blocks_q) begin
                                    head_q  <= head_q + 32'd1;
                                    state_q <= ST_IDLE;
                                end else begin
                                    cur_block_q <= cur_block_q + 32'd1;
                                    if (block_idx_x_q + 32'd1 < grid_x_q) begin
                                        block_idx_x_q <= block_idx_x_q + 32'd1;
                                    end else begin
                                        block_idx_x_q <= 32'd0;
                                        if (block_idx_y_q + 32'd1 < grid_y_q) begin
                                            block_idx_y_q <= block_idx_y_q + 32'd1;
                                        end else begin
                                            block_idx_y_q <= 32'd0;
                                            block_idx_z_q <= block_idx_z_q + 32'd1;
                                        end
                                    end
                                    state_q <= ST_BLK_INIT;
                                end
                            end else if (!sched_has_runnable) begin
                                faulted_q      <= 1'b1;
                                busy_q         <= 1'b0;
                                error_q        <= ERR_COLL;
                                fault_pc_q     <= deadlock_pc;
                                fault_block_q  <= cur_block_q;
                                fault_thread_q <= 32'hFFFF_FFFF;
                                state_q        <= ST_FAULT;
                            end else begin
                                cur_warp_q        <= sched_sel_warp;
                                cur_leader_q      <= sched_sel_leader;
                                cur_pc_q          <= sched_sel_pc;
                                cur_active_mask_q <= sched_sel_active_mask;
                                warp_rr_cursor_q  <= sched_next_warp_rr;
                                for (int unsigned w = 0; w < P; w = w + 1) begin
                                    if (w[3:0] == sched_sel_warp) begin
                                        lane_cursor_q[w*4 +: 4] <= sched_next_lane_cur;
                                    end
                                end
                                res_rd_we_q       <= '0;
                                res_rd_q          <= '0;
                                next_pc_buf_q     <= '0;
                                mem_valid_buf_q   <= '0;
                                mem_addr_buf_q    <= '0;
                                mem_rval_buf_q    <= '0;
                                mem_wval_buf_q    <= '0;
                                if ((sched_sel_pc[1:0] != 2'b00) ||
                                    (sched_sel_pc < K_IMAGE_BASE) ||
                                    (sched_sel_pc > K_IMAGE_LIMIT3)) begin
                                    ret_valid_q        <= 1'b1;
                                    ret_block_q        <= cur_block_q;
                                    ret_warp_q         <= sched_sel_warp;
                                    ret_pc_q           <= sched_sel_pc;
                                    ret_insn_q         <= 32'd0;
                                    ret_active_mask_q  <= sched_sel_active_mask;
                                    ret_next_pc_q      <= '0;
                                    ret_rd_we_q        <= '0;
                                    ret_rd_q           <= 5'd0;
                                    ret_rd_val_q       <= '0;
                                    ret_mem_valid_q    <= '0;
                                    ret_fault_err_q    <= ERR_ADDR;
                                    ret_fault_thread_q <= {24'd0, ({4'd0, sched_sel_warp} * W[7:0]) + {4'd0, sched_sel_leader}};
                                    faulted_q          <= 1'b1;
                                    busy_q             <= 1'b0;
                                    error_q            <= ERR_ADDR;
                                    fault_pc_q         <= sched_sel_pc;
                                    fault_block_q      <= cur_block_q;
                                    fault_thread_q     <= {24'd0, ({4'd0, sched_sel_warp} * W[7:0]) + {4'd0, sched_sel_leader}};
                                    state_q            <= ST_FAULT;
                                end else begin
                                    state_q <= ST_FETCH_REQ;
                                end
                            end
                        end

                        ST_FETCH_REQ: begin
                            if (mem_req_ready_i) begin
                                state_q <= ST_FETCH_RSP;
                            end
                        end

                        ST_FETCH_RSP: begin
                            if (mem_rsp_valid_i) begin
                                cur_insn_q <= mem_rsp_rdata_i;
                                state_q    <= ST_DECODE_CHK;
                            end
                        end

                        ST_DECODE_CHK: begin
                            if (dec_illegal) begin
                                ret_valid_q        <= 1'b1;
                                ret_block_q        <= cur_block_q;
                                ret_warp_q         <= cur_warp_q;
                                ret_pc_q           <= cur_pc_q;
                                ret_insn_q         <= cur_insn_q;
                                ret_active_mask_q  <= cur_active_mask_q;
                                ret_next_pc_q      <= '0;
                                ret_rd_we_q        <= '0;
                                ret_rd_q           <= 5'd0;
                                ret_rd_val_q       <= '0;
                                ret_mem_valid_q    <= '0;
                                ret_fault_err_q    <= ERR_ILL;
                                ret_fault_thread_q <= leader_tid_u32;
                                faulted_q          <= 1'b1;
                                busy_q             <= 1'b0;
                                error_q            <= ERR_ILL;
                                fault_pc_q         <= cur_pc_q;
                                fault_block_q      <= cur_block_q;
                                fault_thread_q     <= leader_tid_u32;
                                state_q            <= ST_FAULT;
                            end else begin
                                lane_idx_q <= 4'd0;
                                state_q    <= ST_RF_RS1_REQ;
                            end
                        end

                        ST_RF_RS1_REQ: begin
                            state_q <= ST_RF_RS1_CAP;
                        end

                        ST_RF_RS1_CAP: begin
                            for (int unsigned i = 0; i < W; i = i + 1) begin
                                if (i[3:0] == lane_idx_q) begin
                                    snap_rs1_q[i*32 +: 32] <= (dec_rs1 == 5'd0) ? 32'd0 : rf_rdata;
                                end
                            end
                            state_q <= ST_RF_RS2_REQ;
                        end

                        ST_RF_RS2_REQ: begin
                            state_q <= ST_RF_RS2_CAP;
                        end

                        ST_RF_RS2_CAP: begin
                            for (int unsigned i = 0; i < W; i = i + 1) begin
                                if (i[3:0] == lane_idx_q) begin
                                    snap_rs2_q[i*32 +: 32] <= (dec_rs2 == 5'd0) ? 32'd0 : rf_rdata;
                                end
                            end
                            if ({1'b0, lane_idx_q} + 5'd1 >= W[4:0]) begin
                                lane_idx_q <= 4'd0;
                                if (is_mem_op) begin
                                    state_q <= ST_MEM_CHK;
                                end else begin
                                    state_q <= ST_EXEC_LANE;
                                end
                            end else begin
                                lane_idx_q <= lane_idx_q + 4'd1;
                                state_q    <= ST_RF_RS1_REQ;
                            end
                        end

                        ST_EXEC_LANE: begin
                            // Handle warp-wide collective/control custom-0 ops once (on lane_idx_q == 0)
                            if (dec_is_tg_exit) begin
                                if (cur_join_active || bar_active_q) begin
                                    ret_valid_q        <= 1'b1;
                                    ret_block_q        <= cur_block_q;
                                    ret_warp_q         <= cur_warp_q;
                                    ret_pc_q           <= cur_pc_q;
                                    ret_insn_q         <= cur_insn_q;
                                    ret_active_mask_q  <= cur_active_mask_q;
                                    ret_next_pc_q      <= '0;
                                    ret_rd_we_q        <= '0;
                                    ret_rd_q           <= 5'd0;
                                    ret_rd_val_q       <= '0;
                                    ret_mem_valid_q    <= '0;
                                    ret_fault_err_q    <= ERR_COLL;
                                    ret_fault_thread_q <= leader_tid_u32;
                                    faulted_q          <= 1'b1;
                                    busy_q             <= 1'b0;
                                    error_q            <= ERR_COLL;
                                    fault_pc_q         <= cur_pc_q;
                                    fault_block_q      <= cur_block_q;
                                    fault_thread_q     <= leader_tid_u32;
                                    state_q            <= ST_FAULT;
                                end else begin
                                    for (int unsigned w = 0; w < P; w = w + 1) begin
                                        if (w[3:0] == cur_warp_q) begin
                                            exited_mask_q[w*W +: W] <= cur_exited_mask | cur_active_mask_q;
                                        end
                                    end
                                    for (int unsigned i = 0; i < W; i = i + 1) begin
                                        if (cur_active_mask_q[i]) begin
                                            next_pc_buf_q[i*32 +: 32] <= cur_pc_q;
                                        end
                                    end
                                    state_q <= ST_RETIRE;
                                end
                            end else if (dec_is_tg_split) begin
                                if (!split_b_uniform) begin
                                    ret_valid_q        <= 1'b1;
                                    ret_block_q        <= cur_block_q;
                                    ret_warp_q         <= cur_warp_q;
                                    ret_pc_q           <= cur_pc_q;
                                    ret_insn_q         <= cur_insn_q;
                                    ret_active_mask_q  <= cur_active_mask_q;
                                    ret_next_pc_q      <= '0;
                                    ret_rd_we_q        <= '0;
                                    ret_rd_q           <= 5'd0;
                                    ret_rd_val_q       <= '0;
                                    ret_mem_valid_q    <= '0;
                                    ret_fault_err_q    <= ERR_COLL;
                                    ret_fault_thread_q <= {24'd0, ({4'd0, cur_warp_q} * W[7:0]) + {4'd0, split_bad_lane}};
                                    faulted_q          <= 1'b1;
                                    busy_q             <= 1'b0;
                                    error_q            <= ERR_COLL;
                                    fault_pc_q         <= cur_pc_q;
                                    fault_block_q      <= cur_block_q;
                                    fault_thread_q     <= {24'd0, ({4'd0, cur_warp_q} * W[7:0]) + {4'd0, split_bad_lane}};
                                    state_q            <= ST_FAULT;
                                end else if ((split_jump_mask != '0) && (split_target_b[1:0] != 2'b00)) begin
                                    ret_valid_q        <= 1'b1;
                                    ret_block_q        <= cur_block_q;
                                    ret_warp_q         <= cur_warp_q;
                                    ret_pc_q           <= cur_pc_q;
                                    ret_insn_q         <= cur_insn_q;
                                    ret_active_mask_q  <= cur_active_mask_q;
                                    ret_next_pc_q      <= '0;
                                    ret_rd_we_q        <= '0;
                                    ret_rd_q           <= 5'd0;
                                    ret_rd_val_q       <= '0;
                                    ret_mem_valid_q    <= '0;
                                    ret_fault_err_q    <= ERR_ADDR;
                                    ret_fault_thread_q <= {24'd0, ({4'd0, cur_warp_q} * W[7:0]) + {4'd0, split_jump_first}};
                                    faulted_q          <= 1'b1;
                                    busy_q             <= 1'b0;
                                    error_q            <= ERR_ADDR;
                                    fault_pc_q         <= cur_pc_q;
                                    fault_block_q      <= cur_block_q;
                                    fault_thread_q     <= {24'd0, ({4'd0, cur_warp_q} * W[7:0]) + {4'd0, split_jump_first}};
                                    state_q            <= ST_FAULT;
                                end else begin
                                    for (int unsigned i = 0; i < W; i = i + 1) begin
                                        if (cur_active_mask_q[i]) begin
                                            res_rd_we_q[i] <= (dec_rd != 5'd0);
                                            if (split_fall_mask[i]) begin
                                                res_rd_q[i*32 +: 32]      <= {{(32-W){1'b0}}, split_fall_mask};
                                                next_pc_buf_q[i*32 +: 32] <= cur_pc_q + 32'd4;
                                            end else begin
                                                res_rd_q[i*32 +: 32]      <= {{(32-W){1'b0}}, split_jump_mask};
                                                next_pc_buf_q[i*32 +: 32] <= split_target_b;
                                            end
                                        end
                                    end
                                    for (int unsigned w = 0; w < P; w = w + 1) begin
                                        if (w[3:0] == cur_warp_q) begin
                                            for (int unsigned i = 0; i < W; i = i + 1) begin
                                                if (cur_active_mask_q[i]) begin
                                                    lane_pc_q[(w*W + i)*32 +: 32] <= split_fall_mask[i] ? (cur_pc_q + 32'd4) : split_target_b;
                                                end
                                            end
                                        end
                                    end
                                    lane_idx_q <= 4'd0;
                                    state_q    <= ST_WB_RF;
                                end
                            end else if (dec_is_tg_join) begin
                                if (((cur_exited_mask & cur_warp_valid) != '0) ||
                                    (cur_join_active && (cur_join_pc != cur_pc_q))) begin
                                    ret_valid_q        <= 1'b1;
                                    ret_block_q        <= cur_block_q;
                                    ret_warp_q         <= cur_warp_q;
                                    ret_pc_q           <= cur_pc_q;
                                    ret_insn_q         <= cur_insn_q;
                                    ret_active_mask_q  <= cur_active_mask_q;
                                    ret_next_pc_q      <= '0;
                                    ret_rd_we_q        <= '0;
                                    ret_rd_q           <= 5'd0;
                                    ret_rd_val_q       <= '0;
                                    ret_mem_valid_q    <= '0;
                                    ret_fault_err_q    <= ERR_COLL;
                                    ret_fault_thread_q <= leader_tid_u32;
                                    faulted_q          <= 1'b1;
                                    busy_q             <= 1'b0;
                                    error_q            <= ERR_COLL;
                                    fault_pc_q         <= cur_pc_q;
                                    fault_block_q      <= cur_block_q;
                                    fault_thread_q     <= leader_tid_u32;
                                    state_q            <= ST_FAULT;
                                end else if (join_arrived_next == cur_warp_valid) begin
                                    for (int unsigned w = 0; w < P; w = w + 1) begin
                                        if (w[3:0] == cur_warp_q) begin
                                            join_active_q[w]          <= 1'b0;
                                            join_pc_q[w*32 +: 32]     <= 32'd0;
                                            join_arrived_q[w*W +: W]  <= '0;
                                            parked_mask_q[w*W +: W]   <= parked_mask_q[w*W +: W] & ~cur_warp_valid;
                                            for (int unsigned i = 0; i < W; i = i + 1) begin
                                                if (cur_warp_valid[i]) begin
                                                    lane_pc_q[(w*W + i)*32 +: 32] <= cur_pc_q + 32'd4;
                                                end
                                            end
                                        end
                                    end
                                    for (int unsigned i = 0; i < W; i = i + 1) begin
                                        if (cur_active_mask_q[i]) begin
                                            next_pc_buf_q[i*32 +: 32] <= cur_pc_q + 32'd4;
                                        end
                                    end
                                    state_q <= ST_RETIRE;
                                end else begin
                                    for (int unsigned w = 0; w < P; w = w + 1) begin
                                        if (w[3:0] == cur_warp_q) begin
                                            join_active_q[w]         <= 1'b1;
                                            join_pc_q[w*32 +: 32]    <= cur_pc_q;
                                            join_arrived_q[w*W +: W] <= join_arrived_next;
                                            parked_mask_q[w*W +: W]  <= parked_mask_q[w*W +: W] | cur_active_mask_q;
                                        end
                                    end
                                    for (int unsigned i = 0; i < W; i = i + 1) begin
                                        if (cur_active_mask_q[i]) begin
                                            next_pc_buf_q[i*32 +: 32] <= cur_pc_q;
                                        end
                                    end
                                    state_q <= ST_RETIRE;
                                end
                            end else if (dec_is_tg_bar) begin
                                if (any_warp_exited || (bar_active_q && (bar_pc_q != cur_pc_q))) begin
                                    ret_valid_q        <= 1'b1;
                                    ret_block_q        <= cur_block_q;
                                    ret_warp_q         <= cur_warp_q;
                                    ret_pc_q           <= cur_pc_q;
                                    ret_insn_q         <= cur_insn_q;
                                    ret_active_mask_q  <= cur_active_mask_q;
                                    ret_next_pc_q      <= '0;
                                    ret_rd_we_q        <= '0;
                                    ret_rd_q           <= 5'd0;
                                    ret_rd_val_q       <= '0;
                                    ret_mem_valid_q    <= '0;
                                    ret_fault_err_q    <= ERR_COLL;
                                    ret_fault_thread_q <= leader_tid_u32;
                                    faulted_q          <= 1'b1;
                                    busy_q             <= 1'b0;
                                    error_q            <= ERR_COLL;
                                    fault_pc_q         <= cur_pc_q;
                                    fault_block_q      <= cur_block_q;
                                    fault_thread_q     <= leader_tid_u32;
                                    state_q            <= ST_FAULT;
                                end else if (bar_all_arrived_next) begin
                                    bar_active_q  <= 1'b0;
                                    bar_pc_q      <= 32'd0;
                                    bar_arrived_q <= '0;
                                    for (int unsigned w = 0; w < P; w = w + 1) begin
                                        if (w < {28'd0, block_warps_q}) begin
                                            parked_mask_q[w*W +: W] <= parked_mask_q[w*W +: W] & ~valid_mask_q[w*W +: W];
                                            for (int unsigned i = 0; i < W; i = i + 1) begin
                                                if (valid_mask_q[w*W + i]) begin
                                                    lane_pc_q[(w*W + i)*32 +: 32] <= cur_pc_q + 32'd4;
                                                end
                                            end
                                        end
                                    end
                                    for (int unsigned i = 0; i < W; i = i + 1) begin
                                        if (cur_active_mask_q[i]) begin
                                            next_pc_buf_q[i*32 +: 32] <= cur_pc_q + 32'd4;
                                        end
                                    end
                                    state_q <= ST_RETIRE;
                                end else begin
                                    bar_active_q  <= 1'b1;
                                    bar_pc_q      <= cur_pc_q;
                                    bar_arrived_q <= bar_arrived_next;
                                    for (int unsigned w = 0; w < P; w = w + 1) begin
                                        if (w[3:0] == cur_warp_q) begin
                                            parked_mask_q[w*W +: W] <= parked_mask_q[w*W +: W] | cur_active_mask_q;
                                        end
                                    end
                                    for (int unsigned i = 0; i < W; i = i + 1) begin
                                        if (cur_active_mask_q[i]) begin
                                            next_pc_buf_q[i*32 +: 32] <= cur_pc_q;
                                        end
                                    end
                                    state_q <= ST_RETIRE;
                                end
                            end else begin
                                // Per-lane ALU / DIV / CSR / FENCE / BALLOT / SHFL / BRANCH / JAL / JALR
                                if (cur_lane_active) begin
                                    if (dec_is_div) begin
                                        state_q <= ST_DIV_WAIT;
                                    end else if (lane_target_misaligned) begin
                                        ret_valid_q        <= 1'b1;
                                        ret_block_q        <= cur_block_q;
                                        ret_warp_q         <= cur_warp_q;
                                        ret_pc_q           <= cur_pc_q;
                                        ret_insn_q         <= cur_insn_q;
                                        ret_active_mask_q  <= cur_active_mask_q;
                                        ret_next_pc_q      <= '0;
                                        ret_rd_we_q        <= '0;
                                        ret_rd_q           <= 5'd0;
                                        ret_rd_val_q       <= '0;
                                        ret_mem_valid_q    <= '0;
                                        ret_fault_err_q    <= ERR_ADDR;
                                        ret_fault_thread_q <= {24'd0, cur_tid};
                                        faulted_q          <= 1'b1;
                                        busy_q             <= 1'b0;
                                        error_q            <= ERR_ADDR;
                                        fault_pc_q         <= cur_pc_q;
                                        fault_block_q      <= cur_block_q;
                                        fault_thread_q     <= {24'd0, cur_tid};
                                        state_q            <= ST_FAULT;
                                    end else begin
                                        for (int unsigned i = 0; i < W; i = i + 1) begin
                                            if (i[3:0] == lane_idx_q) begin
                                                next_pc_buf_q[i*32 +: 32] <= lane_next_pc_val;
                                                if (dec_writes_rd && (dec_rd != 5'd0)) begin
                                                    res_rd_we_q[i] <= 1'b1;
                                                    if (dec_is_csr) begin
                                                        res_rd_q[i*32 +: 32] <= csr_val;
                                                    end else if (dec_is_tg_ballot) begin
                                                        res_rd_q[i*32 +: 32] <= {{(32-W){1'b0}}, ballot_mask};
                                                    end else if (dec_is_tg_shfl) begin
                                                        res_rd_q[i*32 +: 32] <= shfl_val;
                                                    end else begin
                                                        res_rd_q[i*32 +: 32] <= alu_res;
                                                    end
                                                end
                                            end
                                        end
                                        if ({1'b0, lane_idx_q} + 5'd1 >= W[4:0]) begin
                                            for (int unsigned w = 0; w < P; w = w + 1) begin
                                                if (w[3:0] == cur_warp_q) begin
                                                    for (int unsigned i = 0; i < W; i = i + 1) begin
                                                        if (cur_active_mask_q[i]) begin
                                                            if (i[3:0] == lane_idx_q) begin
                                                                lane_pc_q[(w*W + i)*32 +: 32] <= lane_next_pc_val;
                                                            end else begin
                                                                lane_pc_q[(w*W + i)*32 +: 32] <= next_pc_buf_q[i*32 +: 32];
                                                            end
                                                        end
                                                    end
                                                end
                                            end
                                            lane_idx_q <= 4'd0;
                                            state_q    <= ST_WB_RF;
                                        end else begin
                                            lane_idx_q <= lane_idx_q + 4'd1;
                                        end
                                    end
                                end else begin
                                    if ({1'b0, lane_idx_q} + 5'd1 >= W[4:0]) begin
                                        for (int unsigned w = 0; w < P; w = w + 1) begin
                                            if (w[3:0] == cur_warp_q) begin
                                                for (int unsigned i = 0; i < W; i = i + 1) begin
                                                    if (cur_active_mask_q[i]) begin
                                                        lane_pc_q[(w*W + i)*32 +: 32] <= next_pc_buf_q[i*32 +: 32];
                                                    end
                                                end
                                            end
                                        end
                                        lane_idx_q <= 4'd0;
                                        state_q    <= ST_WB_RF;
                                    end else begin
                                        lane_idx_q <= lane_idx_q + 4'd1;
                                    end
                                end
                            end
                        end

                        ST_DIV_WAIT: begin
                            if (div_done) begin
                                for (int unsigned i = 0; i < W; i = i + 1) begin
                                    if (i[3:0] == lane_idx_q) begin
                                        next_pc_buf_q[i*32 +: 32] <= cur_pc_q + 32'd4;
                                        if (dec_rd != 5'd0) begin
                                            res_rd_we_q[i]       <= 1'b1;
                                            res_rd_q[i*32 +: 32] <= div_res;
                                        end
                                    end
                                end
                                if ({1'b0, lane_idx_q} + 5'd1 >= W[4:0]) begin
                                    for (int unsigned w = 0; w < P; w = w + 1) begin
                                        if (w[3:0] == cur_warp_q) begin
                                            for (int unsigned i = 0; i < W; i = i + 1) begin
                                                if (cur_active_mask_q[i]) begin
                                                    lane_pc_q[(w*W + i)*32 +: 32] <= cur_pc_q + 32'd4;
                                                end
                                            end
                                        end
                                    end
                                    lane_idx_q <= 4'd0;
                                    state_q    <= ST_WB_RF;
                                end else begin
                                    lane_idx_q <= lane_idx_q + 4'd1;
                                    state_q    <= ST_EXEC_LANE;
                                end
                            end
                        end

                        ST_MEM_CHK: begin
                            // Validate all active lanes before mutating any state
                            if (cur_lane_active && !ac_ok) begin
                                ret_valid_q        <= 1'b1;
                                ret_block_q        <= cur_block_q;
                                ret_warp_q         <= cur_warp_q;
                                ret_pc_q           <= cur_pc_q;
                                ret_insn_q         <= cur_insn_q;
                                ret_active_mask_q  <= cur_active_mask_q;
                                ret_next_pc_q      <= '0;
                                ret_rd_we_q        <= '0;
                                ret_rd_q           <= 5'd0;
                                ret_rd_val_q       <= '0;
                                ret_mem_valid_q    <= '0;
                                ret_fault_err_q    <= ERR_ADDR;
                                ret_fault_thread_q <= {24'd0, cur_tid};
                                faulted_q          <= 1'b1;
                                busy_q             <= 1'b0;
                                error_q            <= ERR_ADDR;
                                fault_pc_q         <= cur_pc_q;
                                fault_block_q      <= cur_block_q;
                                fault_thread_q     <= {24'd0, cur_tid};
                                state_q            <= ST_FAULT;
                            end else if ({1'b0, lane_idx_q} + 5'd1 >= W[4:0]) begin
                                lane_idx_q     <= 4'd0;
                                mem_size_buf_q <= mem_op_size;
                                if (dec_is_load || dec_is_tg_lds) begin
                                    mem_kind_buf_q <= 2'd0;
                                end else if (dec_is_store || dec_is_tg_sts) begin
                                    mem_kind_buf_q <= 2'd1;
                                end else if (dec_is_tg_addw) begin
                                    mem_kind_buf_q <= 2'd2;
                                end else begin
                                    mem_kind_buf_q <= 2'd3;
                                end
                                state_q <= ST_MEM_STEP;
                            end else begin
                                lane_idx_q <= lane_idx_q + 4'd1;
                            end
                        end

                        ST_MEM_STEP: begin
                            if (!cur_lane_active) begin
                                if ({1'b0, lane_idx_q} + 5'd1 >= W[4:0]) begin
                                    for (int unsigned i = 0; i < W; i = i + 1) begin
                                        if (cur_active_mask_q[i]) begin
                                            next_pc_buf_q[i*32 +: 32] <= cur_pc_q + 32'd4;
                                        end
                                    end
                                    for (int unsigned w = 0; w < P; w = w + 1) begin
                                        if (w[3:0] == cur_warp_q) begin
                                            for (int unsigned i = 0; i < W; i = i + 1) begin
                                                if (cur_active_mask_q[i]) begin
                                                    lane_pc_q[(w*W + i)*32 +: 32] <= cur_pc_q + 32'd4;
                                                end
                                            end
                                        end
                                    end
                                    lane_idx_q <= 4'd0;
                                    state_q    <= ST_WB_RF;
                                end else begin
                                    lane_idx_q <= lane_idx_q + 4'd1;
                                end
                            end else begin
                                cur_mem_addr_q   <= cur_eff_addr;
                                cur_mem_wval_q   <= cur_rs2;
                                cur_mem_shared_q <= ac_is_shared;
                                for (int unsigned i = 0; i < W; i = i + 1) begin
                                    if (i[3:0] == lane_idx_q) begin
                                        mem_valid_buf_q[i]         <= 1'b1;
                                        mem_addr_buf_q[i*32 +: 32] <= cur_eff_addr;
                                    end
                                end
                                if (ac_is_shared) begin
                                    if (dec_is_store || dec_is_tg_sts) begin
                                        // SRAM write executes on this posedge
                                        for (int unsigned i = 0; i < W; i = i + 1) begin
                                            if (i[3:0] == lane_idx_q) begin
                                                mem_wval_buf_q[i*32 +: 32] <= cur_rs2;
                                            end
                                        end
                                        if ({1'b0, lane_idx_q} + 5'd1 >= W[4:0]) begin
                                            for (int unsigned i = 0; i < W; i = i + 1) begin
                                                if (cur_active_mask_q[i]) begin
                                                    next_pc_buf_q[i*32 +: 32] <= cur_pc_q + 32'd4;
                                                end
                                            end
                                            for (int unsigned w = 0; w < P; w = w + 1) begin
                                                if (w[3:0] == cur_warp_q) begin
                                                    for (int unsigned i = 0; i < W; i = i + 1) begin
                                                        if (cur_active_mask_q[i]) begin
                                                            lane_pc_q[(w*W + i)*32 +: 32] <= cur_pc_q + 32'd4;
                                                        end
                                                    end
                                                end
                                            end
                                            lane_idx_q <= 4'd0;
                                            state_q    <= ST_WB_RF;
                                        end else begin
                                            lane_idx_q <= lane_idx_q + 4'd1;
                                        end
                                    end else begin
                                        // SRAM read data available next cycle
                                        state_q <= ST_SRAM_RD_WAIT;
                                    end
                                end else begin
                                    if (dec_is_store || dec_is_tg_sts) begin
                                        for (int unsigned i = 0; i < W; i = i + 1) begin
                                            if (i[3:0] == lane_idx_q) begin
                                                mem_wval_buf_q[i*32 +: 32] <= cur_rs2;
                                            end
                                        end
                                        state_q <= ST_MEM_WR_REQ;
                                    end else begin
                                        state_q <= ST_MEM_RD_REQ;
                                    end
                                end
                            end
                        end

                        ST_SRAM_RD_WAIT: begin
                            for (int unsigned i = 0; i < W; i = i + 1) begin
                                if (i[3:0] == lane_idx_q) begin
                                    mem_rval_buf_q[i*32 +: 32] <= load_fmt_val;
                                    if (dec_rd != 5'd0) begin
                                        res_rd_we_q[i]       <= 1'b1;
                                        res_rd_q[i*32 +: 32] <= load_fmt_val;
                                    end
                                    if (is_atomic_op) begin
                                        mem_wval_buf_q[i*32 +: 32] <=
                                            dec_is_tg_addw ? (sram_rdata + cur_rs2) : cur_rs2;
                                    end
                                end
                            end
                            if ({1'b0, lane_idx_q} + 5'd1 >= W[4:0]) begin
                                for (int unsigned i = 0; i < W; i = i + 1) begin
                                    if (cur_active_mask_q[i]) begin
                                        next_pc_buf_q[i*32 +: 32] <= cur_pc_q + 32'd4;
                                    end
                                end
                                for (int unsigned w = 0; w < P; w = w + 1) begin
                                    if (w[3:0] == cur_warp_q) begin
                                        for (int unsigned i = 0; i < W; i = i + 1) begin
                                            if (cur_active_mask_q[i]) begin
                                                lane_pc_q[(w*W + i)*32 +: 32] <= cur_pc_q + 32'd4;
                                            end
                                        end
                                    end
                                end
                                lane_idx_q <= 4'd0;
                                state_q    <= ST_WB_RF;
                            end else begin
                                lane_idx_q <= lane_idx_q + 4'd1;
                                state_q    <= ST_MEM_STEP;
                            end
                        end

                        ST_MEM_RD_REQ: begin
                            if (mem_req_ready_i) begin
                                state_q <= ST_MEM_RD_RSP;
                            end
                        end

                        ST_MEM_RD_RSP: begin
                            if (mem_rsp_valid_i) begin
                                for (int unsigned i = 0; i < W; i = i + 1) begin
                                    if (i[3:0] == lane_idx_q) begin
                                        mem_rval_buf_q[i*32 +: 32] <= load_fmt_val;
                                        if (dec_rd != 5'd0) begin
                                            res_rd_we_q[i]       <= 1'b1;
                                            res_rd_q[i*32 +: 32] <= load_fmt_val;
                                        end
                                        if (is_atomic_op) begin
                                            mem_wval_buf_q[i*32 +: 32] <=
                                                dec_is_tg_addw ? (mem_rsp_rdata_i + cur_rs2) : cur_rs2;
                                        end
                                    end
                                end
                                if (is_atomic_op) begin
                                    cur_mem_wval_q <= dec_is_tg_addw ? (mem_rsp_rdata_i + cur_rs2) : cur_rs2;
                                    state_q <= ST_MEM_WR_REQ;
                                end else if ({1'b0, lane_idx_q} + 5'd1 >= W[4:0]) begin
                                    for (int unsigned i = 0; i < W; i = i + 1) begin
                                        if (cur_active_mask_q[i]) begin
                                            next_pc_buf_q[i*32 +: 32] <= cur_pc_q + 32'd4;
                                        end
                                    end
                                    for (int unsigned w = 0; w < P; w = w + 1) begin
                                        if (w[3:0] == cur_warp_q) begin
                                            for (int unsigned i = 0; i < W; i = i + 1) begin
                                                if (cur_active_mask_q[i]) begin
                                                    lane_pc_q[(w*W + i)*32 +: 32] <= cur_pc_q + 32'd4;
                                                end
                                            end
                                        end
                                    end
                                    lane_idx_q <= 4'd0;
                                    state_q    <= ST_WB_RF;
                                end else begin
                                    lane_idx_q <= lane_idx_q + 4'd1;
                                    state_q    <= ST_MEM_STEP;
                                end
                            end
                        end

                        ST_MEM_WR_REQ: begin
                            if (mem_req_ready_i) begin
                                state_q <= ST_MEM_WR_RSP;
                            end
                        end

                        ST_MEM_WR_RSP: begin
                            if (mem_rsp_valid_i) begin
                                if ({1'b0, lane_idx_q} + 5'd1 >= W[4:0]) begin
                                    for (int unsigned i = 0; i < W; i = i + 1) begin
                                        if (cur_active_mask_q[i]) begin
                                            next_pc_buf_q[i*32 +: 32] <= cur_pc_q + 32'd4;
                                        end
                                    end
                                    for (int unsigned w = 0; w < P; w = w + 1) begin
                                        if (w[3:0] == cur_warp_q) begin
                                            for (int unsigned i = 0; i < W; i = i + 1) begin
                                                if (cur_active_mask_q[i]) begin
                                                    lane_pc_q[(w*W + i)*32 +: 32] <= cur_pc_q + 32'd4;
                                                end
                                            end
                                        end
                                    end
                                    lane_idx_q <= 4'd0;
                                    state_q    <= ST_WB_RF;
                                end else begin
                                    lane_idx_q <= lane_idx_q + 4'd1;
                                    state_q    <= ST_MEM_STEP;
                                end
                            end
                        end

                        ST_WB_RF: begin
                            if ({1'b0, lane_idx_q} + 5'd1 >= W[4:0]) begin
                                state_q <= ST_RETIRE;
                            end else begin
                                lane_idx_q <= lane_idx_q + 4'd1;
                            end
                        end

                        ST_RETIRE: begin
                            ret_valid_q        <= 1'b1;
                            ret_block_q        <= cur_block_q;
                            ret_warp_q         <= cur_warp_q;
                            ret_pc_q           <= cur_pc_q;
                            ret_insn_q         <= cur_insn_q;
                            ret_active_mask_q  <= cur_active_mask_q;
                            ret_next_pc_q      <= next_pc_buf_q;
                            ret_rd_we_q        <= res_rd_we_q;
                            ret_rd_q           <= dec_rd;
                            ret_rd_val_q       <= res_rd_q;
                            ret_mem_valid_q    <= mem_valid_buf_q;
                            ret_mem_kind_q     <= mem_kind_buf_q;
                            ret_mem_size_q     <= mem_size_buf_q;
                            ret_mem_addr_q     <= mem_addr_buf_q;
                            ret_mem_rval_q     <= mem_rval_buf_q;
                            ret_mem_wval_q     <= mem_wval_buf_q;
                            ret_fault_err_q    <= ERR_NONE;
                            ret_fault_thread_q <= 32'hFFFF_FFFF;
                            state_q            <= ST_SCHED;
                        end

                        ST_FAULT: begin
                            // Stay halted until host writes MMIO RESET
                            busy_q    <= 1'b0;
                            faulted_q <= 1'b1;
                        end

                        default: begin
                            state_q <= ST_IDLE;
                        end
                    endcase
                end
            end
        end
    end

    // Drive retirement trace outputs from registered pulse
    assign ret_valid_o        = ret_valid_q;
    assign ret_block_o        = ret_block_q;
    assign ret_warp_o         = ret_warp_q;
    assign ret_pc_o           = ret_pc_q;
    assign ret_insn_o         = ret_insn_q;
    assign ret_active_mask_o  = ret_active_mask_q;
    assign ret_next_pc_o      = ret_next_pc_q;
    assign ret_rd_we_o        = ret_rd_we_q;
    assign ret_rd_o           = ret_rd_q;
    assign ret_rd_val_o       = ret_rd_val_q;
    assign ret_mem_valid_o    = ret_mem_valid_q;
    assign ret_mem_kind_o     = ret_mem_kind_q;
    assign ret_mem_size_o     = ret_mem_size_q;
    assign ret_mem_addr_o     = ret_mem_addr_q;
    assign ret_mem_rval_o     = ret_mem_rval_q;
    assign ret_mem_wval_o     = ret_mem_wval_q;
    assign ret_fault_err_o    = ret_fault_err_q;
    assign ret_fault_thread_o = ret_fault_thread_q;

endmodule

