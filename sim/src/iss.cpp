#include "tinygpu/iss.h"

#include <algorithm>
#include <cstring>
#include <stdexcept>

namespace tinygpu {

namespace {

bool range_within(uint32_t addr, uint64_t size, uint64_t base, uint64_t end_ex) {
    const uint64_t start = addr;
    const uint64_t finish = start + size;
    return finish >= start && start >= base && finish <= end_ex;
}

}  // namespace

Simulator::Simulator(const MachineConfig &cfg) : cfg_(cfg) {
    validate_config();
    cores_.resize(cfg_.num_cores);
    for (auto &core : cores_) {
        core.warps.resize(cfg_.warps_per_core);
        core.shared_sram.assign(cfg_.shared_capacity, 0);
    }
    do_reset();
}

void Simulator::validate_config() {
    if (cfg_.num_cores < 1 || cfg_.num_cores > 8) {
        throw std::invalid_argument("num_cores (C) must be in 1..8");
    }
    if (cfg_.warps_per_core < 1 || cfg_.warps_per_core > 16) {
        throw std::invalid_argument("warps_per_core (P) must be in 1..16");
    }
    if (cfg_.warp_width != 8 && cfg_.warp_width != 16) {
        throw std::invalid_argument("warp_width (W) must be 8 or 16");
    }
    if (cfg_.alus_per_core < 1 || cfg_.alus_per_core > cfg_.warp_width ||
        (cfg_.warp_width % cfg_.alus_per_core) != 0) {
        throw std::invalid_argument("alus_per_core (L) must divide W");
    }
    if (cfg_.shared_capacity != 16384 && cfg_.shared_capacity != 32768 &&
        cfg_.shared_capacity != 65536) {
        throw std::invalid_argument("shared_capacity must be 16, 32, or 64 KiB");
    }
}

void Simulator::do_reset() {
    head_ = 0;
    tail_ = 0;
    status_ = 0;
    error_ = ErrorCode::None;
    fault_pc_ = 0xFFFFFFFFu;
    fault_block_ = 0xFFFFFFFFu;
    fault_thread_ = 0xFFFFFFFFu;
    launch_ = LaunchState{};
    core_rr_cursor_ = 0;
    for (auto &core : cores_) {
        core.active = false;
        core.bar_slot = BarSlot{};
        core.warp_rr_cursor = 0;
        for (auto &w : core.warps) {
            w = WarpState{};
        }
        std::fill(core.shared_sram.begin(), core.shared_sram.end(), 0);
    }
}

void Simulator::raise_fault(ErrorCode err, uint32_t pc, uint32_t block, uint32_t thread) {
    if (!is_faulted()) {
        error_ = err;
        fault_pc_ = pc;
        fault_block_ = block;
        fault_thread_ = thread;
    }
    status_ = kStatusFaulted;  // halt issue, clear busy, set faulted
    launch_.active = false;
    for (auto &core : cores_) {
        core.active = false;
    }
}

void Simulator::set_retire_callback(RetireCallback cb) {
    retire_cb_ = std::move(cb);
}

uint32_t Simulator::mmio_read(uint32_t offset) const {
    if ((offset & 3u) != 0 || offset > kMmioLimit) {
        return 0;
    }
    switch (offset) {
        case mmio::kAbiVersion:  return kAbiVersion;
        case mmio::kFeatures:    return cfg_.features;
        case mmio::kGeometry:
            return (cfg_.num_cores & 0xFFu) |
                   ((cfg_.warps_per_core & 0xFFu) << 8) |
                   ((cfg_.warp_width & 0xFFu) << 16) |
                   ((cfg_.alus_per_core & 0xFFu) << 24);
        case mmio::kSharedCap:   return cfg_.shared_capacity;
        case mmio::kHead:        return head_;
        case mmio::kTail:        return tail_;
        case mmio::kStatus:      return status_;
        case mmio::kError:       return static_cast<uint32_t>(error_);
        case mmio::kFaultPc:     return fault_pc_;
        case mmio::kFaultBlock:  return fault_block_;
        case mmio::kFaultThread: return fault_thread_;
        default:                 return 0;
    }
}

void Simulator::mmio_write(uint32_t offset, uint32_t value) {
    if ((offset & 3u) != 0 || offset > kMmioLimit) {
        return;
    }
    if (offset == mmio::kReset) {
        if ((value & 1u) != 0) {
            do_reset();
        }
        return;
    }
    if (offset == mmio::kTail) {
        if (is_faulted()) {
            return;
        }
        const uint32_t pending = value - head_;
        if (pending > kRingSlots) {
            raise_fault(ErrorCode::QueueDescriptor, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu);
            return;
        }
        tail_ = value;
        if (tail_ != head_) {
            status_ |= kStatusBusy;
        }
        return;
    }
}

bool Simulator::host_write_dram(uint32_t addr, const void *src, size_t len) {
    if (len == 0) {
        return true;
    }
    if (!range_within(addr, len, kImageBase, kArenaEndEx)) {
        return false;
    }
    dram_.write_bytes(addr, src, len);
    return true;
}

bool Simulator::host_read_dram(uint32_t addr, void *dst, size_t len) const {
    if (len == 0) {
        return true;
    }
    if (!range_within(addr, len, kImageBase, kArenaEndEx)) {
        return false;
    }
    dram_.read_bytes(addr, dst, len);
    return true;
}

bool Simulator::host_zero_dram(uint32_t addr, size_t len) {
    if (len == 0) {
        return true;
    }
    if (!range_within(addr, len, kImageBase, kArenaEndEx)) {
        return false;
    }
    dram_.zero_bytes(addr, len);
    return true;
}

uint32_t Simulator::host_read_u32(uint32_t addr) const {
    return dram_.read_u32(addr);
}

void Simulator::host_write_u32(uint32_t addr, uint32_t val) {
    dram_.write_u32(addr, val);
}

bool Simulator::validate_launch(const CommandDescriptor &desc) {
    // Reserved words 12..15 must be zero
    for (int i = 12; i < 16; ++i) {
        if (desc.words[i] != 0) {
            return false;
        }
    }
    const uint32_t entry_pc     = desc.words[1];
    const uint32_t args_ptr     = desc.words[2];
    const uint32_t args_bytes   = desc.words[3];
    const uint32_t grid_x       = desc.words[4];
    const uint32_t grid_y       = desc.words[5];
    const uint32_t grid_z       = desc.words[6];
    const uint32_t block_x      = desc.words[7];
    const uint32_t block_y      = desc.words[8];
    const uint32_t block_z      = desc.words[9];
    const uint32_t shared_bytes = desc.words[10];
    const uint32_t req_features = desc.words[11];

    // Entry PC: 4-byte aligned, within kernel image [0x80000000, 0x80FFFFFF]
    if ((entry_pc & 3u) != 0 ||
        !range_within(entry_pc, 4u, kImageBase, static_cast<uint64_t>(kImageLimit) + 1ULL)) {
        return false;
    }

    // Argument slab: both zero if none, else 16-byte aligned and inside [0x81004000, 0x82000000)
    if (args_ptr == 0 && args_bytes == 0) {
        // valid: no args
    } else {
        if (args_bytes == 0 || (args_ptr & 15u) != 0 ||
            !range_within(args_ptr, args_bytes, kArgSlabBase, kArgSlabEndEx)) {
            return false;
        }
    }

    // Dimensions must be positive
    if (grid_x == 0 || grid_y == 0 || grid_z == 0 ||
        block_x == 0 || block_y == 0 || block_z == 0) {
        return false;
    }

    // Grid product <= 2^32 - 1 (check in 64-bit without overflow)
    const uint64_t gxy = static_cast<uint64_t>(grid_x) * static_cast<uint64_t>(grid_y);
    if (gxy > 0xFFFFFFFFULL) {
        return false;
    }
    const uint64_t gxyz = gxy * static_cast<uint64_t>(grid_z);
    if (gxyz > 0xFFFFFFFFULL) {
        return false;
    }

    // Block product <= P * W
    const uint64_t max_threads =
        static_cast<uint64_t>(cfg_.warps_per_core) * static_cast<uint64_t>(cfg_.warp_width);
    const uint64_t bxy = static_cast<uint64_t>(block_x) * static_cast<uint64_t>(block_y);
    if (bxy > max_threads) {
        return false;
    }
    const uint64_t bxyz = bxy * static_cast<uint64_t>(block_z);
    if (bxyz > max_threads) {
        return false;
    }

    // Shared bytes: multiple of 16 and <= shared_capacity
    if ((shared_bytes & 15u) != 0 || shared_bytes > cfg_.shared_capacity) {
        return false;
    }

    // Required features subset of MMIO features
    if ((req_features & ~cfg_.features) != 0) {
        return false;
    }

    return true;
}

bool Simulator::validate_copy(const CommandDescriptor &desc) {
    for (int i = 4; i < 16; ++i) {
        if (desc.words[i] != 0) {
            return false;
        }
    }
    const uint32_t dst   = desc.words[1];
    const uint32_t src   = desc.words[2];
    const uint32_t bytes = desc.words[3];

    if (bytes == 0) {
        return false;
    }
    if (!range_within(dst, bytes, kArenaBase, kArenaEndEx) ||
        !range_within(src, bytes, kArenaBase, kArenaEndEx)) {
        return false;
    }
    const uint64_t dst_start = dst;
    const uint64_t dst_end   = dst_start + bytes;
    const uint64_t src_start = src;
    const uint64_t src_end   = src_start + bytes;
    if (!(dst_end <= src_start || src_end <= dst_start)) {
        return false;  // overlapping spans rejected
    }
    return true;
}

bool Simulator::fetch_and_start_command() {
    if (head_ == tail_) {
        status_ &= ~kStatusBusy;
        return false;
    }
    const uint32_t slot_addr = kRingBase + kRingSlotBytes * (head_ & (kRingSlots - 1u));
    CommandDescriptor desc{};
    for (uint32_t i = 0; i < 16; ++i) {
        desc.words[i] = dram_.read_u32(slot_addr + i * 4u);
    }

    const uint32_t op = desc.words[0];
    if (op == kCmdCopy) {
        if (!validate_copy(desc)) {
            raise_fault(ErrorCode::QueueDescriptor, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu);
            return false;
        }
        const uint32_t dst   = desc.words[1];
        const uint32_t src   = desc.words[2];
        const uint32_t bytes = desc.words[3];
        std::vector<uint8_t> buf(bytes);
        dram_.read_bytes(src, buf.data(), bytes);
        dram_.write_bytes(dst, buf.data(), bytes);
        head_ += 1u;
        if (head_ == tail_) {
            status_ &= ~kStatusBusy;
        }
        return true;
    }

    if (op == kCmdLaunch) {
        if (!validate_launch(desc)) {
            raise_fault(ErrorCode::QueueDescriptor, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu);
            return false;
        }
        launch_ = LaunchState{};
        launch_.active       = true;
        launch_.entry_pc     = desc.words[1];
        launch_.args_ptr     = desc.words[2];
        launch_.args_bytes   = desc.words[3];
        launch_.grid_x       = desc.words[4];
        launch_.grid_y       = desc.words[5];
        launch_.grid_z       = desc.words[6];
        launch_.block_x      = desc.words[7];
        launch_.block_y      = desc.words[8];
        launch_.block_z      = desc.words[9];
        launch_.shared_bytes = desc.words[10];
        launch_.total_blocks =
            static_cast<uint64_t>(launch_.grid_x) * launch_.grid_y * launch_.grid_z;
        launch_.next_block   = 0;
        launch_.done_blocks  = 0;
        dispatch_blocks_to_free_cores();
        return true;
    }

    raise_fault(ErrorCode::QueueDescriptor, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu);
    return false;
}

void Simulator::dispatch_blocks_to_free_cores() {
    for (uint32_t c = 0; c < cfg_.num_cores; ++c) {
        if (!cores_[c].active && launch_.next_block < launch_.total_blocks) {
            init_core_for_block(c, static_cast<uint32_t>(launch_.next_block));
            launch_.next_block += 1;
        }
    }
}

void Simulator::init_core_for_block(uint32_t core_id, uint32_t linear_block) {
    CoreState &core = cores_[core_id];
    core.active = true;
    core.linear_block = linear_block;
    core.block_idx_x = linear_block % launch_.grid_x;
    core.block_idx_y = (linear_block / launch_.grid_x) % launch_.grid_y;
    core.block_idx_z = linear_block / (launch_.grid_x * launch_.grid_y);
    core.block_threads = launch_.block_x * launch_.block_y * launch_.block_z;
    core.block_warps = (core.block_threads + cfg_.warp_width - 1u) / cfg_.warp_width;
    core.warp_rr_cursor = 0;
    core.bar_slot = BarSlot{};
    std::fill(core.shared_sram.begin(), core.shared_sram.end(), 0);

    const uint32_t lanes_per_core = cfg_.warps_per_core * cfg_.warp_width;
    for (uint32_t w = 0; w < cfg_.warps_per_core; ++w) {
        WarpState &warp = core.warps[w];
        warp = WarpState{};
        if (w >= core.block_warps) {
            continue;
        }
        uint32_t vmask = 0;
        for (uint32_t i = 0; i < cfg_.warp_width; ++i) {
            const uint32_t tid = w * cfg_.warp_width + i;
            if (tid < core.block_threads) {
                vmask |= (1u << i);
                LaneState &lane = warp.lanes[i];
                lane.x.fill(0);
                lane.x[1]  = kExitStubAddr;  // ra
                lane.x[2]  = kStackBase +
                             kStackPerLane * (core_id * lanes_per_core + tid + 1u);  // sp
                lane.x[10] = launch_.args_ptr;  // a0
                lane.pc    = launch_.entry_pc;
            }
        }
        warp.valid_mask = vmask;
    }
}

bool Simulator::check_shared_offset(uint32_t offset, uint32_t size) const {
    if ((offset & (size - 1u)) != 0) {
        return false;
    }
    const uint64_t end = static_cast<uint64_t>(offset) + size;
    return end <= launch_.shared_bytes;
}

bool Simulator::check_lane_access(uint32_t core_id, uint32_t tid, uint32_t addr,
                                  uint32_t size, bool is_write, bool &is_shared) const {
    is_shared = false;
    // Natural alignment check
    if ((addr & (size - 1u)) != 0) {
        return false;
    }
    // Block-private shared alias: [0x10000000, 0x1000FFFF], only first shared_bytes accessible
    if (addr >= kSharedBase && addr <= kSharedLimit) {
        const uint32_t off = addr - kSharedBase;
        if (!check_shared_offset(off, size)) {
            return false;
        }
        is_shared = true;
        return true;
    }
    // Kernel image: read-only for data loads
    if (range_within(addr, size, kImageBase, static_cast<uint64_t>(kImageLimit) + 1ULL)) {
        return !is_write;
    }
    // Argument slabs: read-only for device lanes
    if (range_within(addr, size, kArgSlabBase, kArgSlabEndEx)) {
        return !is_write;
    }
    // Per-lane stack slice: only own 8 KiB slice is accessible
    const uint32_t lanes_per_core = cfg_.warps_per_core * cfg_.warp_width;
    const uint64_t slice_base =
        static_cast<uint64_t>(kStackBase) +
        static_cast<uint64_t>(kStackPerLane) * (core_id * lanes_per_core + tid);
    const uint64_t slice_end_ex = slice_base + kStackPerLane;
    if (range_within(addr, size, slice_base, slice_end_ex)) {
        return true;
    }
    // Global tensor/workspace arena: [0x83000000, 0xFFFFFFC0)
    if (range_within(addr, size, kArenaBase, kArenaEndEx)) {
        return true;
    }
    // MMIO, ring, other lanes' stacks, guard sector, unmapped regions -> fault
    return false;
}

bool Simulator::lane_load(uint32_t core_id, uint32_t tid, uint32_t addr,
                          uint32_t size, uint32_t &out_val) const {
    bool is_shared = false;
    if (!check_lane_access(core_id, tid, addr, size, /*is_write=*/false, is_shared)) {
        return false;
    }
    if (is_shared) {
        const uint32_t off = addr - kSharedBase;
        const auto &sram = cores_[core_id].shared_sram;
        if (size == 1) {
            out_val = sram[off];
        } else if (size == 2) {
            uint16_t v = 0;
            std::memcpy(&v, &sram[off], 2);
            out_val = v;
        } else {
            uint32_t v = 0;
            std::memcpy(&v, &sram[off], 4);
            out_val = v;
        }
        return true;
    }
    if (size == 1) {
        out_val = dram_.read_u8(addr);
    } else if (size == 2) {
        out_val = dram_.read_u16(addr);
    } else {
        out_val = dram_.read_u32(addr);
    }
    return true;
}

bool Simulator::lane_store(uint32_t core_id, uint32_t tid, uint32_t addr,
                           uint32_t size, uint32_t val) {
    bool is_shared = false;
    if (!check_lane_access(core_id, tid, addr, size, /*is_write=*/true, is_shared)) {
        return false;
    }
    if (is_shared) {
        const uint32_t off = addr - kSharedBase;
        auto &sram = cores_[core_id].shared_sram;
        if (size == 1) {
            sram[off] = static_cast<uint8_t>(val & 0xFFu);
        } else if (size == 2) {
            uint16_t v = static_cast<uint16_t>(val & 0xFFFFu);
            std::memcpy(&sram[off], &v, 2);
        } else {
            std::memcpy(&sram[off], &val, 4);
        }
        return true;
    }
    if (size == 1) {
        dram_.write_u8(addr, static_cast<uint8_t>(val & 0xFFu));
    } else if (size == 2) {
        dram_.write_u16(addr, static_cast<uint16_t>(val & 0xFFFFu));
    } else {
        dram_.write_u32(addr, val);
    }
    return true;
}

bool Simulator::is_block_done(const CoreState &core) const {
    for (uint32_t w = 0; w < core.block_warps; ++w) {
        const WarpState &warp = core.warps[w];
        if ((warp.valid_mask & ~warp.exited_mask) != 0) {
            return false;
        }
    }
    return true;
}

bool Simulator::has_runnable_lane(const CoreState &core) const {
    for (uint32_t w = 0; w < core.block_warps; ++w) {
        const WarpState &warp = core.warps[w];
        const uint32_t runnable = warp.valid_mask & ~warp.exited_mask & ~warp.parked_mask;
        if (runnable != 0) {
            return true;
        }
    }
    return false;
}

}  // namespace tinygpu
