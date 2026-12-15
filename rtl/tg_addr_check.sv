// tiny-gpu v0.1 combinational address, alignment, and protection checker.
// Implements the physical memory map from docs/architecture.md Section 3.
// IEEE 1800-2012 3-tool subset (Verilator 5.020 / Icarus 12 / Yosys 0.33).

module tg_addr_check (
    input  logic [31:0] addr_i,
    input  logic [2:0]  size_i,         // 1, 2, or 4 bytes
    input  logic        is_write_i,
    input  logic [7:0]  tid_i,          // linear thread id within block
    input  logic [31:0] shared_bytes_i,
    output logic        ok_o,
    output logic        is_shared_o
);

    localparam logic [32:0] K_IMAGE_BASE   = 33'h0_8000_0000;
    localparam logic [32:0] K_IMAGE_END_EX = 33'h0_8100_0000;
    localparam logic [32:0] K_ARG_BASE     = 33'h0_8100_4000;
    localparam logic [32:0] K_ARG_END_EX   = 33'h0_8200_0000;
    localparam logic [32:0] K_STACK_BASE   = 33'h0_8200_0000;
    localparam logic [32:0] K_ARENA_BASE   = 33'h0_8300_0000;
    localparam logic [32:0] K_ARENA_END_EX = 33'h0_FFFF_FFC0;

    logic        aligned;
    logic [32:0] start_addr;
    logic [32:0] end_addr;
    logic [32:0] shared_off;
    logic [32:0] shared_end;
    logic [32:0] stack_lo;
    logic [32:0] stack_hi;
    logic        in_shared;
    logic        in_image;
    logic        in_arg;
    logic        in_stack;
    logic        in_arena;

    always_comb begin
        case (size_i)
            3'd1:    aligned = 1'b1;
            3'd2:    aligned = (addr_i[0] == 1'b0);
            3'd4:    aligned = (addr_i[1:0] == 2'b00);
            default: aligned = 1'b0;
        endcase

        start_addr = {1'b0, addr_i};
        end_addr   = start_addr + {30'd0, size_i};

        // Shared alias: [0x10000000, 0x1000FFFF], first shared_bytes_i accessible
        shared_off = start_addr - 33'h0_1000_0000;
        shared_end = shared_off + {30'd0, size_i};
        in_shared  = (addr_i >= 32'h1000_0000) && (addr_i <= 32'h1000_FFFF) &&
                     (shared_end <= {1'b0, shared_bytes_i});

        // Kernel image (read-only for data loads)
        in_image   = (!is_write_i) &&
                     (start_addr >= K_IMAGE_BASE) && (end_addr <= K_IMAGE_END_EX);

        // Argument slabs (read-only for device lanes)
        in_arg     = (!is_write_i) &&
                     (start_addr >= K_ARG_BASE) && (end_addr <= K_ARG_END_EX);

        // Per-lane 8 KiB stack slice (core_id = 0)
        stack_lo   = K_STACK_BASE + ({12'd0, tid_i, 13'd0});
        stack_hi   = stack_lo + 33'h0_0000_2000;
        in_stack   = (start_addr >= stack_lo) && (end_addr <= stack_hi);

        // Global tensor/workspace arena (guard sector 0xFFFFFFC0..0xFFFFFFFF excluded)
        in_arena   = (start_addr >= K_ARENA_BASE) && (end_addr <= K_ARENA_END_EX);

        is_shared_o = aligned && in_shared;
        ok_o        = aligned && (in_shared || in_image || in_arg || in_stack || in_arena);
    end

endmodule
