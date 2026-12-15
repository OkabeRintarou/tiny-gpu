#include "tinygpu/iss.h"

#include <cstring>

namespace tinygpu {

namespace {

inline int32_t sext(uint32_t val, int bits) {
    const uint32_t shift = 32 - bits;
    return static_cast<int32_t>(val << shift) >> shift;
}

inline uint32_t imm_i(uint32_t insn) {
    return static_cast<uint32_t>(static_cast<int32_t>(insn) >> 20);
}

inline uint32_t imm_s(uint32_t insn) {
    const uint32_t raw = ((insn >> 25) << 5) | ((insn >> 7) & 0x1Fu);
    return static_cast<uint32_t>(sext(raw, 12));
}

inline uint32_t imm_b(uint32_t insn) {
    const uint32_t raw =
        (((insn >> 31) & 1u) << 12) |
        (((insn >> 7) & 1u) << 11) |
        (((insn >> 25) & 0x3Fu) << 5) |
        (((insn >> 8) & 0xFu) << 1);
    return static_cast<uint32_t>(sext(raw, 13));
}

inline uint32_t imm_u(uint32_t insn) {
    return insn & 0xFFFFF000u;
}

inline uint32_t imm_j(uint32_t insn) {
    const uint32_t raw =
        (((insn >> 31) & 1u) << 20) |
        (((insn >> 12) & 0xFFu) << 12) |
        (((insn >> 20) & 1u) << 11) |
        (((insn >> 21) & 0x3FFu) << 1);
    return static_cast<uint32_t>(sext(raw, 21));
}

}  // namespace

bool Simulator::read_csr(uint32_t core_id, uint32_t warp_id, uint32_t lane_id,
                         uint32_t active_mask, uint32_t csr_num, uint32_t &out_val) const {
    const CoreState &core = cores_[core_id];
    const WarpState &warp = core.warps[warp_id];
    const uint32_t tid = warp_id * cfg_.warp_width + lane_id;
    const uint32_t tx  = tid % launch_.block_x;
    const uint32_t ty  = (tid / launch_.block_x) % launch_.block_y;
    const uint32_t tz  = tid / (launch_.block_x * launch_.block_y);

    switch (csr_num) {
        case csr::kThreadIdxX:  out_val = tx; return true;
        case csr::kThreadIdxY:  out_val = ty; return true;
        case csr::kThreadIdxZ:  out_val = tz; return true;
        case csr::kBlockIdxX:   out_val = core.block_idx_x; return true;
        case csr::kBlockIdxY:   out_val = core.block_idx_y; return true;
        case csr::kBlockIdxZ:   out_val = core.block_idx_z; return true;
        case csr::kBlockDimX:   out_val = launch_.block_x; return true;
        case csr::kBlockDimY:   out_val = launch_.block_y; return true;
        case csr::kBlockDimZ:   out_val = launch_.block_z; return true;
        case csr::kGridDimX:    out_val = launch_.grid_x; return true;
        case csr::kGridDimY:    out_val = launch_.grid_y; return true;
        case csr::kGridDimZ:    out_val = launch_.grid_z; return true;
        case csr::kLaneId:      out_val = lane_id; return true;
        case csr::kWarpId:      out_val = warp_id; return true;
        case csr::kWarpWidth:   out_val = cfg_.warp_width; return true;
        case csr::kWarpMaskA:   out_val = active_mask; return true;
        case csr::kValidMaskV:  out_val = warp.valid_mask; return true;
        case csr::kSharedBytes: out_val = launch_.shared_bytes; return true;
        case csr::kFeatures:    out_val = cfg_.features; return true;
        default:                return false;
    }
}

bool Simulator::step() {
    if (is_faulted()) {
        return false;
    }
    if (!launch_.active) {
        return fetch_and_start_command();
    }

    // Round-robin across active cores
    const uint32_t ncores = cfg_.num_cores;
    for (uint32_t k = 0; k < ncores; ++k) {
        const uint32_t c = (core_rr_cursor_ + k) % ncores;
        if (cores_[c].active) {
            core_rr_cursor_ = (c + 1u) % ncores;
            return step_core(c);
        }
    }

    // All cores finished for this launch
    if (launch_.done_blocks >= launch_.total_blocks) {
        launch_.active = false;
        head_ += 1u;
        if (head_ == tail_) {
            status_ &= ~kStatusBusy;
        }
        return true;
    }

    dispatch_blocks_to_free_cores();
    return true;
}

bool Simulator::run_until_idle(uint64_t max_steps) {
    uint64_t steps = 0;
    while (!is_faulted() && (launch_.active || head_ != tail_)) {
        if (steps >= max_steps) {
            return false;
        }
        step();
        ++steps;
    }
    return !is_faulted() && !is_busy();
}

bool Simulator::step_core(uint32_t core_id) {
    CoreState &core = cores_[core_id];

    if (is_block_done(core)) {
        core.active = false;
        launch_.done_blocks += 1;
        dispatch_blocks_to_free_cores();
        if (launch_.done_blocks >= launch_.total_blocks) {
            launch_.active = false;
            head_ += 1u;
            if (head_ == tail_) {
                status_ &= ~kStatusBusy;
            }
        }
        return true;
    }

    // Pick next ready warp round-robin
    const uint32_t nwarps = core.block_warps;
    for (uint32_t k = 0; k < nwarps; ++k) {
        const uint32_t w = (core.warp_rr_cursor + k) % nwarps;
        const WarpState &warp = core.warps[w];
        const uint32_t runnable = warp.valid_mask & ~warp.exited_mask & ~warp.parked_mask;
        if (runnable != 0) {
            core.warp_rr_cursor = (w + 1u) % nwarps;
            const bool ok = execute_warp_instruction(core_id, w);
            if (!ok || is_faulted()) {
                return false;
            }
            if (is_block_done(core)) {
                core.active = false;
                launch_.done_blocks += 1;
                dispatch_blocks_to_free_cores();
                if (launch_.done_blocks >= launch_.total_blocks) {
                    launch_.active = false;
                    head_ += 1u;
                    if (head_ == tail_) {
                        status_ &= ~kStatusBusy;
                    }
                }
            } else if (!has_runnable_lane(core)) {
                // Resident block with no possible progress -> collective deadlock fault
                uint32_t pc = core.bar_slot.active ? core.bar_slot.pc : 0xFFFFFFFFu;
                if (pc == 0xFFFFFFFFu) {
                    for (uint32_t wi = 0; wi < core.block_warps; ++wi) {
                        if (core.warps[wi].join_slot.active) {
                            pc = core.warps[wi].join_slot.pc;
                            break;
                        }
                    }
                }
                raise_fault(ErrorCode::Collective, pc, core.linear_block, 0xFFFFFFFFu);
                return false;
            }
            return true;
        }
    }

    // No runnable warp and block not done -> collective deadlock fault
    raise_fault(ErrorCode::Collective, 0xFFFFFFFFu, core.linear_block, 0xFFFFFFFFu);
    return false;
}

bool Simulator::execute_warp_instruction(uint32_t core_id, uint32_t warp_id) {
    CoreState &core = cores_[core_id];
    WarpState &warp = core.warps[warp_id];
    const uint32_t W = cfg_.warp_width;

    const uint32_t runnable = warp.valid_mask & ~warp.exited_mask & ~warp.parked_mask;
    uint32_t leader = 0;
    bool found = false;
    for (uint32_t k = 0; k < W; ++k) {
        const uint32_t cand = (warp.cursor + k) % W;
        if ((runnable >> cand) & 1u) {
            leader = cand;
            found = true;
            break;
        }
    }
    if (!found) {
        return false;
    }

    const uint32_t pc = warp.lanes[leader].pc;
    uint32_t active_mask = 0;
    for (uint32_t i = 0; i < W; ++i) {
        if (((runnable >> i) & 1u) && warp.lanes[i].pc == pc) {
            active_mask |= (1u << i);
        }
    }
    warp.cursor = (leader + 1u) % W;

    RetireRecord rec{};
    rec.seq = ++retire_seq_;
    rec.core = core_id;
    rec.block = core.linear_block;
    rec.warp = warp_id;
    rec.pc = pc;
    rec.active_mask = active_mask;

    auto emit_and_fault = [&](ErrorCode err, uint32_t fault_tid) -> bool {
        rec.fault_err = static_cast<uint32_t>(err);
        rec.fault_thread = fault_tid;
        if (retire_cb_) {
            retire_cb_(rec);
        }
        raise_fault(err, pc, core.linear_block, fault_tid);
        return false;
    };

    // Instruction fetch check: aligned and strictly inside image [0x80000000, 0x80FFFFFF]
    if ((pc & 3u) != 0 || pc < kImageBase || pc > (kImageLimit - 3u)) {
        return emit_and_fault(ErrorCode::AddressAlign, warp_id * W + leader);
    }

    const uint32_t insn = dram_.read_u32(pc);
    rec.insn = insn;

    // Snapshot register state for all lanes before any writeback
    std::array<std::array<uint32_t, 32>, 16> orig_x{};
    for (uint32_t i = 0; i < W; ++i) {
        if ((active_mask >> i) & 1u) {
            orig_x[i] = warp.lanes[i].x;
        }
    }

    const uint32_t opcode = insn & 0x7Fu;
    const uint32_t rd     = (insn >> 7) & 0x1Fu;
    const uint32_t funct3 = (insn >> 12) & 0x7u;
    const uint32_t rs1    = (insn >> 15) & 0x1Fu;
    const uint32_t rs2    = (insn >> 20) & 0x1Fu;
    const uint32_t funct7 = (insn >> 25) & 0x7Fu;

    auto write_rd = [&](uint32_t lane, uint32_t val) {
        if (rd != 0) {
            warp.lanes[lane].x[rd] = val;
            rec.x_writes.push_back(RegWrite{static_cast<uint8_t>(lane),
                                            static_cast<uint8_t>(rd), val});
        }
    };

    auto set_default_next_pc = [&]() {
        for (uint32_t i = 0; i < W; ++i) {
            if ((active_mask >> i) & 1u) {
                warp.lanes[i].pc = pc + 4u;
                rec.next_pc[i] = pc + 4u;
            }
        }
    };

    switch (opcode) {
        case 0x37: {  // LUI
            const uint32_t imm = imm_u(insn);
            for (uint32_t i = 0; i < W; ++i) {
                if ((active_mask >> i) & 1u) {
                    write_rd(i, imm);
                }
            }
            set_default_next_pc();
            break;
        }

        case 0x17: {  // AUIPC
            const uint32_t val = pc + imm_u(insn);
            for (uint32_t i = 0; i < W; ++i) {
                if ((active_mask >> i) & 1u) {
                    write_rd(i, val);
                }
            }
            set_default_next_pc();
            break;
        }

        case 0x6F: {  // JAL
            const uint32_t target = pc + imm_j(insn);
            if ((target & 3u) != 0) {
                return emit_and_fault(ErrorCode::AddressAlign, warp_id * W + leader);
            }
            for (uint32_t i = 0; i < W; ++i) {
                if ((active_mask >> i) & 1u) {
                    write_rd(i, pc + 4u);
                    warp.lanes[i].pc = target;
                    rec.next_pc[i] = target;
                }
            }
            break;
        }

        case 0x67: {  // JALR
            if (funct3 != 0) {
                return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + leader);
            }
            const uint32_t imm = imm_i(insn);
            std::array<uint32_t, 16> targets{};
            for (uint32_t i = 0; i < W; ++i) {
                if ((active_mask >> i) & 1u) {
                    const uint32_t target = (orig_x[i][rs1] + imm) & ~1u;
                    if ((target & 3u) != 0) {
                        return emit_and_fault(ErrorCode::AddressAlign, warp_id * W + i);
                    }
                    targets[i] = target;
                }
            }
            for (uint32_t i = 0; i < W; ++i) {
                if ((active_mask >> i) & 1u) {
                    write_rd(i, pc + 4u);
                    warp.lanes[i].pc = targets[i];
                    rec.next_pc[i] = targets[i];
                }
            }
            break;
        }

        case 0x63: {  // BRANCH
            const uint32_t imm = imm_b(insn);
            std::array<uint32_t, 16> targets{};
            for (uint32_t i = 0; i < W; ++i) {
                if (!((active_mask >> i) & 1u)) {
                    continue;
                }
                const uint32_t a = orig_x[i][rs1];
                const uint32_t b = orig_x[i][rs2];
                bool take = false;
                switch (funct3) {
                    case 0: take = (a == b); break;
                    case 1: take = (a != b); break;
                    case 4: take = (static_cast<int32_t>(a) < static_cast<int32_t>(b)); break;
                    case 5: take = (static_cast<int32_t>(a) >= static_cast<int32_t>(b)); break;
                    case 6: take = (a < b); break;
                    case 7: take = (a >= b); break;
                    default:
                        return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + i);
                }
                const uint32_t target = take ? (pc + imm) : (pc + 4u);
                if ((target & 3u) != 0) {
                    return emit_and_fault(ErrorCode::AddressAlign, warp_id * W + i);
                }
                targets[i] = target;
            }
            for (uint32_t i = 0; i < W; ++i) {
                if ((active_mask >> i) & 1u) {
                    warp.lanes[i].pc = targets[i];
                    rec.next_pc[i] = targets[i];
                }
            }
            break;
        }

        case 0x03: {  // LOAD
            uint32_t size = 0;
            bool is_signed = false;
            switch (funct3) {
                case 0: size = 1; is_signed = true;  break;  // LB
                case 1: size = 2; is_signed = true;  break;  // LH
                case 2: size = 4; is_signed = false; break;  // LW
                case 4: size = 1; is_signed = false; break;  // LBU
                case 5: size = 2; is_signed = false; break;  // LHU
                default:
                    return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + leader);
            }
            const uint32_t imm = imm_i(insn);
            // Validate all active lanes before recording memory effects so faults match RTL
            for (uint32_t i = 0; i < W; ++i) {
                if (!((active_mask >> i) & 1u)) {
                    continue;
                }
                const uint32_t tid = warp_id * W + i;
                const uint32_t addr = orig_x[i][rs1] + imm;
                bool is_shared = false;
                if (!check_lane_access(core_id, tid, addr, size, /*is_write=*/false, is_shared)) {
                    return emit_and_fault(ErrorCode::AddressAlign, tid);
                }
            }
            std::array<uint32_t, 16> vals{};
            for (uint32_t i = 0; i < W; ++i) {
                if (!((active_mask >> i) & 1u)) {
                    continue;
                }
                const uint32_t tid = warp_id * W + i;
                const uint32_t addr = orig_x[i][rs1] + imm;
                uint32_t raw = 0;
                lane_load(core_id, tid, addr, size, raw);
                uint32_t val = raw;
                if (is_signed) {
                    val = static_cast<uint32_t>(sext(raw, static_cast<int>(size * 8)));
                }
                vals[i] = val;
                rec.mem_effects.push_back(MemEffect{
                    static_cast<uint8_t>(i), MemEffect::Kind::Load, addr,
                    static_cast<uint8_t>(size), val, 0});
            }
            for (uint32_t i = 0; i < W; ++i) {
                if ((active_mask >> i) & 1u) {
                    write_rd(i, vals[i]);
                }
            }
            set_default_next_pc();
            break;
        }

        case 0x23: {  // STORE
            uint32_t size = 0;
            switch (funct3) {
                case 0: size = 1; break;  // SB
                case 1: size = 2; break;  // SH
                case 2: size = 4; break;  // SW
                default:
                    return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + leader);
            }
            const uint32_t imm = imm_s(insn);
            // Validate all lanes before mutating state so faults leave clean diagnostics
            for (uint32_t i = 0; i < W; ++i) {
                if (!((active_mask >> i) & 1u)) {
                    continue;
                }
                const uint32_t tid = warp_id * W + i;
                const uint32_t addr = orig_x[i][rs1] + imm;
                bool is_shared = false;
                if (!check_lane_access(core_id, tid, addr, size, /*is_write=*/true, is_shared)) {
                    return emit_and_fault(ErrorCode::AddressAlign, tid);
                }
            }
            // Conflicting lanes ordered by increasing i
            for (uint32_t i = 0; i < W; ++i) {
                if (!((active_mask >> i) & 1u)) {
                    continue;
                }
                const uint32_t tid = warp_id * W + i;
                const uint32_t addr = orig_x[i][rs1] + imm;
                const uint32_t val = orig_x[i][rs2];
                lane_store(core_id, tid, addr, size, val);
                rec.mem_effects.push_back(MemEffect{
                    static_cast<uint8_t>(i), MemEffect::Kind::Store, addr,
                    static_cast<uint8_t>(size), 0, val});
            }
            set_default_next_pc();
            break;
        }

        case 0x13: {  // OP-IMM
            const uint32_t imm = imm_i(insn);
            const uint32_t shamt = (insn >> 20) & 0x1Fu;
            if ((funct3 == 1 && funct7 != 0x00) ||
                (funct3 == 5 && funct7 != 0x00 && funct7 != 0x20)) {
                return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + leader);
            }
            for (uint32_t i = 0; i < W; ++i) {
                if (!((active_mask >> i) & 1u)) {
                    continue;
                }
                const uint32_t a = orig_x[i][rs1];
                uint32_t res = 0;
                switch (funct3) {
                    case 0: res = a + imm; break;                                        // ADDI
                    case 1: res = a << shamt; break;                                     // SLLI
                    case 2: res = (static_cast<int32_t>(a) < static_cast<int32_t>(imm)) ? 1u : 0u; break;
                    case 3: res = (a < imm) ? 1u : 0u; break;                            // SLTIU
                    case 4: res = a ^ imm; break;                                        // XORI
                    case 5:
                        res = (funct7 == 0x20)
                                  ? static_cast<uint32_t>(static_cast<int32_t>(a) >> shamt)
                                  : (a >> shamt);
                        break;
                    case 6: res = a | imm; break;                                        // ORI
                    case 7: res = a & imm; break;                                        // ANDI
                    default: break;
                }
                write_rd(i, res);
            }
            set_default_next_pc();
            break;
        }

        case 0x33: {  // OP (RV32I + RV32M)
            if (funct7 != 0x00 && funct7 != 0x20 && funct7 != 0x01) {
                return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + leader);
            }
            if (funct7 == 0x20 && funct3 != 0 && funct3 != 5) {
                return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + leader);
            }
            for (uint32_t i = 0; i < W; ++i) {
                if (!((active_mask >> i) & 1u)) {
                    continue;
                }
                const uint32_t a = orig_x[i][rs1];
                const uint32_t b = orig_x[i][rs2];
                uint32_t res = 0;
                if (funct7 == 0x01) {  // RV32M
                    switch (funct3) {
                        case 0:  // MUL
                            res = a * b;
                            break;
                        case 1: {  // MULH
                            const int64_t prod =
                                static_cast<int64_t>(static_cast<int32_t>(a)) *
                                static_cast<int64_t>(static_cast<int32_t>(b));
                            res = static_cast<uint32_t>(static_cast<uint64_t>(prod) >> 32);
                            break;
                        }
                        case 2: {  // MULHSU
                            const int64_t prod =
                                static_cast<int64_t>(static_cast<int32_t>(a)) *
                                static_cast<int64_t>(static_cast<uint64_t>(b));
                            res = static_cast<uint32_t>(static_cast<uint64_t>(prod) >> 32);
                            break;
                        }
                        case 3: {  // MULHU
                            const uint64_t prod =
                                static_cast<uint64_t>(a) * static_cast<uint64_t>(b);
                            res = static_cast<uint32_t>(prod >> 32);
                            break;
                        }
                        case 4:  // DIV
                            if (b == 0) {
                                res = 0xFFFFFFFFu;
                            } else if (a == 0x80000000u && b == 0xFFFFFFFFu) {
                                res = 0x80000000u;
                            } else {
                                res = static_cast<uint32_t>(
                                    static_cast<int32_t>(a) / static_cast<int32_t>(b));
                            }
                            break;
                        case 5:  // DIVU
                            res = (b == 0) ? 0xFFFFFFFFu : (a / b);
                            break;
                        case 6:  // REM
                            if (b == 0) {
                                res = a;
                            } else if (a == 0x80000000u && b == 0xFFFFFFFFu) {
                                res = 0u;
                            } else {
                                res = static_cast<uint32_t>(
                                    static_cast<int32_t>(a) % static_cast<int32_t>(b));
                            }
                            break;
                        case 7:  // REMU
                            res = (b == 0) ? a : (a % b);
                            break;
                        default: break;
                    }
                } else {  // RV32I ALU
                    switch (funct3) {
                        case 0: res = (funct7 == 0x20) ? (a - b) : (a + b); break;
                        case 1: res = a << (b & 0x1Fu); break;
                        case 2: res = (static_cast<int32_t>(a) < static_cast<int32_t>(b)) ? 1u : 0u; break;
                        case 3: res = (a < b) ? 1u : 0u; break;
                        case 4: res = a ^ b; break;
                        case 5:
                            res = (funct7 == 0x20)
                                      ? static_cast<uint32_t>(static_cast<int32_t>(a) >> (b & 0x1Fu))
                                      : (a >> (b & 0x1Fu));
                            break;
                        case 6: res = a | b; break;
                        case 7: res = a & b; break;
                        default: break;
                    }
                }
                write_rd(i, res);
            }
            set_default_next_pc();
            break;
        }

        case 0x0F: {  // MISC-MEM (FENCE only)
            if (funct3 != 0) {
                return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + leader);
            }
            set_default_next_pc();
            break;
        }

        case 0x73: {  // SYSTEM: read-only CSRRS (rs1=x0) for CC0..CD2; ECALL/EBREAK/writes fault
            if (funct3 != 2 || rs1 != 0) {
                return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + leader);
            }
            const uint32_t csr_num = (insn >> 20) & 0xFFFu;
            for (uint32_t i = 0; i < W; ++i) {
                if (!((active_mask >> i) & 1u)) {
                    continue;
                }
                uint32_t val = 0;
                if (!read_csr(core_id, warp_id, i, active_mask, csr_num, val)) {
                    return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + i);
                }
                write_rd(i, val);
            }
            set_default_next_pc();
            break;
        }

        case 0x0B: {  // custom-0: tiny-gpu SIMT & memory ops
            if (funct7 == 0x00 && funct3 == 0) {  // tg.exit
                if (rd != 0 || rs1 != 0 || rs2 != 0) {
                    return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + leader);
                }
                // Exiting while a join or barrier is active violates required-participant contract
                if (warp.join_slot.active || core.bar_slot.active) {
                    return emit_and_fault(ErrorCode::Collective, warp_id * W + leader);
                }
                warp.exited_mask |= active_mask;
                for (uint32_t i = 0; i < W; ++i) {
                    if ((active_mask >> i) & 1u) {
                        rec.next_pc[i] = pc;
                    }
                }
            } else if (funct7 == 0x00 && funct3 == 1) {  // tg.split d, a, b
                const uint32_t target_b = orig_x[leader][rs2];
                for (uint32_t i = 0; i < W; ++i) {
                    if (((active_mask >> i) & 1u) && orig_x[i][rs2] != target_b) {
                        return emit_and_fault(ErrorCode::Collective, warp_id * W + i);
                    }
                }
                uint32_t fall_mask = 0;
                uint32_t jump_mask = 0;
                for (uint32_t i = 0; i < W; ++i) {
                    if ((active_mask >> i) & 1u) {
                        if (orig_x[i][rs1] != 0) {
                            fall_mask |= (1u << i);
                        } else {
                            jump_mask |= (1u << i);
                        }
                    }
                }
                if (jump_mask != 0 && (target_b & 3u) != 0) {
                    uint32_t bad_lane = leader;
                    for (uint32_t i = 0; i < W; ++i) {
                        if ((jump_mask >> i) & 1u) {
                            bad_lane = i;
                            break;
                        }
                    }
                    return emit_and_fault(ErrorCode::AddressAlign, warp_id * W + bad_lane);
                }
                for (uint32_t i = 0; i < W; ++i) {
                    if (!((active_mask >> i) & 1u)) {
                        continue;
                    }
                    if ((fall_mask >> i) & 1u) {
                        write_rd(i, fall_mask);
                        warp.lanes[i].pc = pc + 4u;
                        rec.next_pc[i] = pc + 4u;
                    } else {
                        write_rd(i, jump_mask);
                        warp.lanes[i].pc = target_b;
                        rec.next_pc[i] = target_b;
                    }
                }
            } else if (funct7 == 0x00 && funct3 == 2) {  // tg.join
                if (rd != 0 || rs1 != 0 || rs2 != 0) {
                    return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + leader);
                }
                if ((warp.exited_mask & warp.valid_mask) != 0) {
                    return emit_and_fault(ErrorCode::Collective, warp_id * W + leader);
                }
                if (warp.join_slot.active && warp.join_slot.pc != pc) {
                    return emit_and_fault(ErrorCode::Collective, warp_id * W + leader);
                }
                warp.join_slot.active = true;
                warp.join_slot.pc = pc;
                warp.join_slot.arrived |= active_mask;
                warp.parked_mask |= active_mask;

                if (warp.join_slot.arrived == warp.valid_mask) {
                    warp.join_slot = JoinSlot{};
                    warp.parked_mask &= ~warp.valid_mask;
                    for (uint32_t i = 0; i < W; ++i) {
                        if ((warp.valid_mask >> i) & 1u) {
                            warp.lanes[i].pc = pc + 4u;
                            if ((active_mask >> i) & 1u) {
                                rec.next_pc[i] = pc + 4u;
                            }
                        }
                    }
                } else {
                    for (uint32_t i = 0; i < W; ++i) {
                        if ((active_mask >> i) & 1u) {
                            rec.next_pc[i] = pc;
                        }
                    }
                }
            } else if (funct7 == 0x00 && funct3 == 3) {  // tg.bar
                if (rd != 0 || rs1 != 0 || rs2 != 0) {
                    return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + leader);
                }
                for (uint32_t w = 0; w < core.block_warps; ++w) {
                    if ((core.warps[w].exited_mask & core.warps[w].valid_mask) != 0) {
                        return emit_and_fault(ErrorCode::Collective, warp_id * W + leader);
                    }
                }
                if (core.bar_slot.active && core.bar_slot.pc != pc) {
                    return emit_and_fault(ErrorCode::Collective, warp_id * W + leader);
                }
                core.bar_slot.active = true;
                core.bar_slot.pc = pc;
                core.bar_slot.arrived[warp_id] |= active_mask;
                warp.parked_mask |= active_mask;

                bool all_arrived = true;
                for (uint32_t w = 0; w < core.block_warps; ++w) {
                    if (core.bar_slot.arrived[w] != core.warps[w].valid_mask) {
                        all_arrived = false;
                        break;
                    }
                }
                if (all_arrived) {
                    core.bar_slot = BarSlot{};
                    for (uint32_t w = 0; w < core.block_warps; ++w) {
                        WarpState &ww = core.warps[w];
                        ww.parked_mask &= ~ww.valid_mask;
                        for (uint32_t i = 0; i < W; ++i) {
                            if ((ww.valid_mask >> i) & 1u) {
                                ww.lanes[i].pc = pc + 4u;
                            }
                        }
                    }
                    for (uint32_t i = 0; i < W; ++i) {
                        if ((active_mask >> i) & 1u) {
                            rec.next_pc[i] = pc + 4u;
                        }
                    }
                } else {
                    for (uint32_t i = 0; i < W; ++i) {
                        if ((active_mask >> i) & 1u) {
                            rec.next_pc[i] = pc;
                        }
                    }
                }
            } else if (funct7 == 0x00 && funct3 == 4) {  // tg.ballot d, a, 0
                if (rs2 != 0) {
                    return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + leader);
                }
                uint32_t ballot = 0;
                for (uint32_t i = 0; i < W; ++i) {
                    if (((active_mask >> i) & 1u) && orig_x[i][rs1] != 0) {
                        ballot |= (1u << i);
                    }
                }
                for (uint32_t i = 0; i < W; ++i) {
                    if ((active_mask >> i) & 1u) {
                        write_rd(i, ballot);
                    }
                }
                set_default_next_pc();
            } else if (funct7 == 0x00 && funct3 == 5) {  // tg.shfl d, a, b
                for (uint32_t i = 0; i < W; ++i) {
                    if (!((active_mask >> i) & 1u)) {
                        continue;
                    }
                    const uint32_t src_lane = orig_x[i][rs2];
                    uint32_t val = 0;
                    if (src_lane < W && ((active_mask >> src_lane) & 1u)) {
                        val = orig_x[src_lane][rs1];
                    }
                    write_rd(i, val);
                }
                set_default_next_pc();
            } else if (funct7 == 0x01 && funct3 == 0) {  // tg.ld.s d, a, 0
                if (rs2 != 0) {
                    return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + leader);
                }
                // Validate all active lanes before recording memory effects so faults match RTL
                for (uint32_t i = 0; i < W; ++i) {
                    if (!((active_mask >> i) & 1u)) {
                        continue;
                    }
                    const uint32_t off = orig_x[i][rs1];
                    if (!check_shared_offset(off, 4u)) {
                        return emit_and_fault(ErrorCode::AddressAlign, warp_id * W + i);
                    }
                }
                std::array<uint32_t, 16> vals{};
                for (uint32_t i = 0; i < W; ++i) {
                    if (!((active_mask >> i) & 1u)) {
                        continue;
                    }
                    const uint32_t off = orig_x[i][rs1];
                    uint32_t val = 0;
                    std::memcpy(&val, &core.shared_sram[off], 4);
                    vals[i] = val;
                    rec.mem_effects.push_back(MemEffect{
                        static_cast<uint8_t>(i), MemEffect::Kind::Load,
                        kSharedBase + off, 4, val, 0});
                }
                for (uint32_t i = 0; i < W; ++i) {
                    if ((active_mask >> i) & 1u) {
                        write_rd(i, vals[i]);
                    }
                }
                set_default_next_pc();
            } else if (funct7 == 0x01 && funct3 == 1) {  // tg.st.s 0, a, b
                if (rd != 0) {
                    return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + leader);
                }
                for (uint32_t i = 0; i < W; ++i) {
                    if (!((active_mask >> i) & 1u)) {
                        continue;
                    }
                    const uint32_t off = orig_x[i][rs1];
                    if (!check_shared_offset(off, 4u)) {
                        return emit_and_fault(ErrorCode::AddressAlign, warp_id * W + i);
                    }
                }
                for (uint32_t i = 0; i < W; ++i) {
                    if (!((active_mask >> i) & 1u)) {
                        continue;
                    }
                    const uint32_t off = orig_x[i][rs1];
                    const uint32_t val = orig_x[i][rs2];
                    std::memcpy(&core.shared_sram[off], &val, 4);
                    rec.mem_effects.push_back(MemEffect{
                        static_cast<uint8_t>(i), MemEffect::Kind::Store,
                        kSharedBase + off, 4, 0, val});
                }
                set_default_next_pc();
            } else if (funct7 == 0x02 && (funct3 == 0 || funct3 == 1)) {  // tg.add.w / tg.swap.w
                const bool is_add = (funct3 == 0);
                // Validate all lanes before applying atomic RMWs
                for (uint32_t i = 0; i < W; ++i) {
                    if (!((active_mask >> i) & 1u)) {
                        continue;
                    }
                    const uint32_t tid = warp_id * W + i;
                    const uint32_t addr = orig_x[i][rs1];
                    bool is_shared = false;
                    if (!check_lane_access(core_id, tid, addr, 4u, /*is_write=*/true, is_shared)) {
                        return emit_and_fault(ErrorCode::AddressAlign, tid);
                    }
                }
                // Execute indivisibly in increasing lane order
                for (uint32_t i = 0; i < W; ++i) {
                    if (!((active_mask >> i) & 1u)) {
                        continue;
                    }
                    const uint32_t tid = warp_id * W + i;
                    const uint32_t addr = orig_x[i][rs1];
                    const uint32_t op_b = orig_x[i][rs2];
                    uint32_t old_val = 0;
                    lane_load(core_id, tid, addr, 4u, old_val);
                    const uint32_t new_val = is_add ? (old_val + op_b) : op_b;
                    lane_store(core_id, tid, addr, 4u, new_val);
                    write_rd(i, old_val);
                    rec.mem_effects.push_back(MemEffect{
                        static_cast<uint8_t>(i),
                        is_add ? MemEffect::Kind::AtomicAdd : MemEffect::Kind::AtomicSwap,
                        addr, 4, old_val, new_val});
                }
                set_default_next_pc();
            } else {
                return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + leader);
            }
            break;
        }

        default:
            return emit_and_fault(ErrorCode::IllegalInsn, warp_id * W + leader);
    }

    if (retire_cb_) {
        retire_cb_(rec);
    }
    return true;
}

}  // namespace tinygpu
