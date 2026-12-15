#pragma once

#include "tinygpu/arch.h"

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace tinygpu {

class Simulator;

struct LoadedElf {
    uint32_t entry_pc = 0;
    std::unordered_map<std::string, uint32_t> symbols;

    uint32_t symbol_addr(const std::string &name) const;
};

// Load a statically linked little-endian ELF32 RISC-V image into the simulator's
// kernel image aperture [0x80000000, 0x80FFFFFF] and install the fixed exit stub
// (0x0000000b) at 0x80000000.
LoadedElf load_elf32(Simulator &sim, const std::string &path);

// 64-byte aligned arena bump allocator enforcing base >= 0x83000000 and
// base + padded_bytes <= 0xFFFFFFC0 in 64-bit arithmetic (Section 3).
class ArenaAllocator {
public:
    static constexpr uint32_t kAlignment = 64u;

    ArenaAllocator(uint32_t base = kArenaBase, uint64_t limit_ex = kArenaEndEx);

    uint32_t alloc(uint64_t bytes);
    uint32_t cursor() const { return static_cast<uint32_t>(cursor_); }
    uint64_t remaining() const { return limit_ex_ - cursor_; }
    void     reset();

private:
    uint64_t base_     = kArenaBase;
    uint64_t limit_ex_ = kArenaEndEx;
    uint64_t cursor_   = kArenaBase;
};

struct LaunchParams {
    uint32_t entry_pc     = 0;
    uint32_t args_ptr     = 0;
    uint32_t args_bytes   = 0;
    uint32_t grid_x       = 1;
    uint32_t grid_y       = 1;
    uint32_t grid_z       = 1;
    uint32_t block_x      = 1;
    uint32_t block_y      = 1;
    uint32_t block_z      = 1;
    uint32_t shared_bytes = 0;
    uint32_t req_features = 0;
};

// Host runtime managing ELF loading, argument slabs, arena allocations,
// ring submission, completion polling, and reset.
class HostRuntime {
public:
    explicit HostRuntime(Simulator &sim);

    Simulator &sim() { return sim_; }
    const Simulator &sim() const { return sim_; }

    ArenaAllocator &arena() { return arena_; }

    LoadedElf load_kernel_elf(const std::string &path);

    // Allocate a 16-byte aligned argument slab in [0x81004000, 0x82000000)
    // and copy `data` into it.
    uint32_t upload_args(const void *data, uint32_t bytes);
    void     reset_args();

    // Host <-> Device arena transfers
    void copy_to_device(uint32_t dev_addr, const void *host_src, size_t bytes);
    void copy_from_device(void *host_dst, uint32_t dev_addr, size_t bytes) const;

    // Submit a raw 64-byte descriptor to the ring and ring the TAIL doorbell.
    uint32_t submit_raw(const CommandDescriptor &desc);

    // Submit LAUNCH or COPY commands
    uint32_t submit_launch(const LaunchParams &params);
    uint32_t submit_copy(uint32_t dst_addr, uint32_t src_addr, uint32_t bytes);

    // Run until all submitted commands complete or a fault occurs.
    bool wait_idle(uint64_t max_steps = 10'000'000ULL);

    // Reset device via MMIO RESET register and clear host ring/arg cursors.
    void reset_device();

private:
    Simulator     &sim_;
    ArenaAllocator arena_;
    uint64_t       arg_cursor_ = kArgSlabBase;
    uint32_t       next_tail_  = 0;
};

}  // namespace tinygpu
