#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace tinygpu {

struct RegWrite {
    uint8_t  lane  = 0;
    uint8_t  rd    = 0;
    uint32_t value = 0;
};

struct MemEffect {
    enum class Kind : uint8_t {
        Load = 0,
        Store = 1,
        AtomicAdd = 2,
        AtomicSwap = 3,
    };
    uint8_t  lane      = 0;
    Kind     kind      = Kind::Load;
    uint32_t addr      = 0;
    uint8_t  size      = 4;
    uint32_t read_val  = 0;
    uint32_t write_val = 0;
};

struct RetireRecord {
    uint64_t seq          = 0;
    uint32_t core         = 0;
    uint32_t block        = 0;
    uint32_t warp         = 0;
    uint32_t pc           = 0;
    uint32_t insn         = 0;
    uint32_t active_mask  = 0;
    std::array<uint32_t, 16> next_pc = {};
    std::vector<RegWrite>  x_writes;
    std::vector<MemEffect> mem_effects;
    uint32_t fault_err    = 0;
    uint32_t fault_thread = 0xFFFFFFFFu;
};

using RetireCallback = std::function<void(const RetireRecord &)>;

// Format a single retirement record as one JSONL line (no trailing newline).
std::string format_retire_jsonl(const RetireRecord &rec);

}  // namespace tinygpu
