#pragma once

#include "tinygpu/arch.h"
#include "tinygpu/memory.h"
#include "tinygpu/trace.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace tinygpu {

class Simulator {
public:
    explicit Simulator(const MachineConfig &cfg = MachineConfig{});

    const MachineConfig &config() const { return cfg_; }

    // Host MMIO interface (aligned u32 offsets in 0x0000..0x0FFF)
    uint32_t mmio_read(uint32_t offset) const;
    void     mmio_write(uint32_t offset, uint32_t value);

    // Host DRAM aperture interface ([0x80000000, 0xFFFFFFBF])
    bool host_write_dram(uint32_t addr, const void *src, size_t len);
    bool host_read_dram(uint32_t addr, void *dst, size_t len) const;
    bool host_zero_dram(uint32_t addr, size_t len);
    uint32_t host_read_u32(uint32_t addr) const;
    void     host_write_u32(uint32_t addr, uint32_t val);

    // Optional retirement trace callback
    void set_retire_callback(RetireCallback cb);

    // Step one retired warp instruction (or command dispatch/completion step).
    // Returns true if work was performed; false if idle or faulted.
    bool step();

    // Run until idle, faulted, or max_steps exceeded.
    // Returns true if idle with no fault; false if faulted or step limit hit.
    bool run_until_idle(uint64_t max_steps = 10'000'000ULL);

    bool is_busy() const { return (status_ & kStatusBusy) != 0; }
    bool is_faulted() const { return (status_ & kStatusFaulted) != 0; }
    ErrorCode error() const { return error_; }
    uint64_t retired_instructions() const { return retire_seq_; }

private:
    struct LaneState {
        std::array<uint32_t, 32> x = {};
        uint32_t pc = 0;
    };

    struct JoinSlot {
        bool     active  = false;
        uint32_t pc      = 0;
        uint32_t arrived = 0;
    };

    struct WarpState {
        std::array<LaneState, 16> lanes = {};
        uint32_t valid_mask  = 0;
        uint32_t exited_mask = 0;
        uint32_t parked_mask = 0;
        uint32_t cursor      = 0;
        JoinSlot join_slot   = {};
    };

    struct BarSlot {
        bool     active = false;
        uint32_t pc     = 0;
        std::array<uint32_t, 16> arrived = {};
    };

    struct CoreState {
        bool     active         = false;
        uint32_t linear_block   = 0;
        uint32_t block_idx_x    = 0;
        uint32_t block_idx_y    = 0;
        uint32_t block_idx_z    = 0;
        uint32_t block_threads  = 0;
        uint32_t block_warps    = 0;
        uint32_t warp_rr_cursor = 0;
        BarSlot  bar_slot       = {};
        std::vector<WarpState> warps;
        std::vector<uint8_t>   shared_sram;
    };

    struct LaunchState {
        bool     active       = false;
        uint32_t entry_pc     = 0;
        uint32_t args_ptr     = 0;
        uint32_t args_bytes   = 0;
        uint32_t grid_x       = 0;
        uint32_t grid_y       = 0;
        uint32_t grid_z       = 0;
        uint32_t block_x      = 0;
        uint32_t block_y      = 0;
        uint32_t block_z      = 0;
        uint32_t shared_bytes = 0;
        uint64_t total_blocks = 0;
        uint64_t next_block   = 0;
        uint64_t done_blocks  = 0;
    };

    void validate_config();
    void do_reset();
    void raise_fault(ErrorCode err, uint32_t pc, uint32_t block, uint32_t thread);

    bool fetch_and_start_command();
    bool validate_launch(const CommandDescriptor &desc);
    bool validate_copy(const CommandDescriptor &desc);
    void dispatch_blocks_to_free_cores();
    void init_core_for_block(uint32_t core_id, uint32_t linear_block);

    bool step_core(uint32_t core_id);
    bool execute_warp_instruction(uint32_t core_id, uint32_t warp_id);
    bool read_csr(uint32_t core_id, uint32_t warp_id, uint32_t lane_id,
                  uint32_t active_mask, uint32_t csr_num, uint32_t &out_val) const;

    // Lane-scoped memory checks and accesses
    bool check_lane_access(uint32_t core_id, uint32_t tid, uint32_t addr,
                           uint32_t size, bool is_write, bool &is_shared) const;
    bool lane_load(uint32_t core_id, uint32_t tid, uint32_t addr,
                   uint32_t size, uint32_t &out_val) const;
    bool lane_store(uint32_t core_id, uint32_t tid, uint32_t addr,
                    uint32_t size, uint32_t val);
    bool check_shared_offset(uint32_t offset, uint32_t size) const;
    bool is_block_done(const CoreState &core) const;
    bool has_runnable_lane(const CoreState &core) const;

    MachineConfig cfg_;
    SparseMemory  dram_;
    std::vector<CoreState> cores_;
    uint32_t core_rr_cursor_ = 0;

    // MMIO & dispatcher state
    uint32_t  head_         = 0;
    uint32_t  tail_         = 0;
    uint32_t  status_       = 0;
    ErrorCode error_        = ErrorCode::None;
    uint32_t  fault_pc_     = 0xFFFFFFFFu;
    uint32_t  fault_block_  = 0xFFFFFFFFu;
    uint32_t  fault_thread_ = 0xFFFFFFFFu;

    LaunchState launch_ = {};
    uint64_t retire_seq_ = 0;
    RetireCallback retire_cb_;
};

}  // namespace tinygpu
