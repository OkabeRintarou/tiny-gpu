// tiny-gpu v0.1 combinational read-only CSR generator (0xCC0..0xCD2)
// per docs/architecture.md Section 2.
// Thread coordinates (tx, ty, tz) are incremented in hardware during block init /
// lane tracking so no combinational divider is synthesized.
// IEEE 1800-2012 3-tool subset (Verilator 5.020 / Icarus 12 / Yosys 0.33).

module tg_csr_read #(
    parameter int unsigned W = 8,
    parameter logic [31:0] FEATURES = 32'd0
) (
    input  logic [11:0]  csr_num_i,
    input  logic [7:0]   thread_idx_x_i,
    input  logic [7:0]   thread_idx_y_i,
    input  logic [7:0]   thread_idx_z_i,
    input  logic [3:0]   lane_id_i,
    input  logic [3:0]   warp_id_i,
    input  logic [W-1:0] active_mask_i,
    input  logic [W-1:0] valid_mask_i,
    input  logic [31:0]  block_idx_x_i,
    input  logic [31:0]  block_idx_y_i,
    input  logic [31:0]  block_idx_z_i,
    input  logic [31:0]  block_dim_x_i,
    input  logic [31:0]  block_dim_y_i,
    input  logic [31:0]  block_dim_z_i,
    input  logic [31:0]  grid_dim_x_i,
    input  logic [31:0]  grid_dim_y_i,
    input  logic [31:0]  grid_dim_z_i,
    input  logic [31:0]  shared_bytes_i,
    output logic [31:0]  csr_val_o
);

    logic [31:0] am_u32;
    logic [31:0] vm_u32;

    always_comb begin
        am_u32 = 32'd0;
        vm_u32 = 32'd0;
        am_u32[W-1:0] = active_mask_i;
        vm_u32[W-1:0] = valid_mask_i;

        case (csr_num_i)
            12'hCC0: csr_val_o = {24'd0, thread_idx_x_i};
            12'hCC1: csr_val_o = {24'd0, thread_idx_y_i};
            12'hCC2: csr_val_o = {24'd0, thread_idx_z_i};
            12'hCC3: csr_val_o = block_idx_x_i;
            12'hCC4: csr_val_o = block_idx_y_i;
            12'hCC5: csr_val_o = block_idx_z_i;
            12'hCC6: csr_val_o = block_dim_x_i;
            12'hCC7: csr_val_o = block_dim_y_i;
            12'hCC8: csr_val_o = block_dim_z_i;
            12'hCC9: csr_val_o = grid_dim_x_i;
            12'hCCA: csr_val_o = grid_dim_y_i;
            12'hCCB: csr_val_o = grid_dim_z_i;
            12'hCCC: csr_val_o = {28'd0, lane_id_i};
            12'hCCD: csr_val_o = {28'd0, warp_id_i};
            12'hCCE: csr_val_o = W[31:0];
            12'hCCF: csr_val_o = am_u32;
            12'hCD0: csr_val_o = vm_u32;
            12'hCD1: csr_val_o = shared_bytes_i;
            12'hCD2: csr_val_o = FEATURES;
            default: csr_val_o = 32'd0;
        endcase
    end

endmodule
