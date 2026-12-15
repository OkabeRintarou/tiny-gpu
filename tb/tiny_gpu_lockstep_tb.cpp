// Verilator C++ lockstep co-simulation & fault/stall testbench for tiny_gpu_top.
// Compares RTL retirement state (ret_*) against the functional ISS (libtinygpu_sim.a)
// instruction-by-instruction across:
//   - vector_add, divergent_branch_shfl, shared_reduction, global_atomics
//   - randomized memory stall / backpressure injection
//   - COPY command
//   - all 4 fault categories (1=queue/desc, 2=illegal, 3=addr/align/guard, 4=collective)
//   - MMIO RESET recovery
// Compiled separately for W=8 (-DTG_W=8) and W=16 (-DTG_W=16).

#include "Vtiny_gpu_top.h"
#include "verilated.h"

#include "tinygpu/arch.h"
#include "tinygpu/iss.h"
#include "tinygpu/memory.h"
#include "tinygpu/runtime.h"
#include "tinygpu/trace.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <set>
#include <string>
#include <vector>

#ifndef TG_P
#define TG_P 4
#endif

#ifndef TG_W
#define TG_W 8
#endif

using namespace tinygpu;

namespace {

constexpr uint32_t kP = TG_P;
constexpr uint32_t kW = TG_W;
int g_failures = 0;

#define CHECK(cond)                                                                         \
    do {                                                                                    \
        if (!(cond)) {                                                                      \
            std::fprintf(stderr, "FAIL [W=%u] %s:%d: %s\n", kW, __FILE__, __LINE__, #cond); \
            ++g_failures;                                                                   \
            return;                                                                         \
        }                                                                                   \
    } while (0)

#define CHECK_EQ(a, b)                                                                      \
    do {                                                                                    \
        auto _va = (a);                                                                     \
        auto _vb = (b);                                                                     \
        if (!(_va == _vb)) {                                                                \
            std::fprintf(stderr, "FAIL [W=%u] %s:%d: %s != %s (0x%llx vs 0x%llx)\n",        \
                         kW, __FILE__, __LINE__, #a, #b,                                    \
                         static_cast<unsigned long long>(_va),                              \
                         static_cast<unsigned long long>(_vb));                             \
            ++g_failures;                                                                   \
            return;                                                                         \
        }                                                                                   \
    } while (0)

// RV32 instruction encoders for fault/stall unit tests
constexpr uint32_t enc_r(uint32_t opcode, uint32_t rd, uint32_t funct3,
                         uint32_t rs1, uint32_t rs2, uint32_t funct7) {
    return (funct7 << 25) | (rs2 << 20) | (rs1 << 15) | (funct3 << 12) | (rd << 7) | opcode;
}

constexpr uint32_t enc_i(uint32_t opcode, uint32_t rd, uint32_t funct3,
                         uint32_t rs1, int32_t imm) {
    return ((static_cast<uint32_t>(imm) & 0xFFFu) << 20) |
           (rs1 << 15) | (funct3 << 12) | (rd << 7) | opcode;
}

constexpr uint32_t enc_s(uint32_t opcode, uint32_t funct3,
                         uint32_t rs1, uint32_t rs2, int32_t imm) {
    const uint32_t u = static_cast<uint32_t>(imm) & 0xFFFu;
    return ((u >> 5) << 25) | (rs2 << 20) | (rs1 << 15) | (funct3 << 12) |
           ((u & 0x1Fu) << 7) | opcode;
}

constexpr uint32_t enc_u(uint32_t opcode, uint32_t rd, uint32_t imm20) {
    return (imm20 & 0xFFFFF000u) | (rd << 7) | opcode;
}

constexpr uint32_t enc_b(uint32_t funct3, uint32_t rs1, uint32_t rs2, int32_t imm) {
    const uint32_t u = static_cast<uint32_t>(imm);
    return (((u >> 12) & 1u) << 31) |
           (((u >> 5) & 0x3Fu) << 25) |
           (rs2 << 20) | (rs1 << 15) | (funct3 << 12) |
           (((u >> 1) & 0xFu) << 8) |
           (((u >> 11) & 1u) << 7) | 0x63u;
}

constexpr uint32_t kInsnRet    = enc_i(0x67, 0, 0, 1, 0);
constexpr uint32_t kInsnEcall  = 0x00000073u;
constexpr uint32_t kInsnEbreak = 0x00100073u;
constexpr uint32_t kInsnJoin   = enc_r(0x0B, 0, 2, 0, 0, 0);
constexpr uint32_t kInsnBar    = enc_r(0x0B, 0, 3, 0, 0, 0);
constexpr uint32_t kInsnExit   = kExitStubWord;

std::string kernel_path(const char *name) {
    return std::string(TINYGPU_KERNEL_DIR) + "/" + name + ".elf";
}

// Helper to extract word `lane` from a Verilator VlWide<N> signal
template <std::size_t N>
uint32_t wide_word(const VlWide<N> &w, uint32_t lane) {
    return w[lane];
}

// RTL harness wrapping Vtiny_gpu_top + sparse DRAM + configurable stall/backpressure
class RtlHarness {
public:
    RtlHarness() : dut_(new Vtiny_gpu_top) {
        hard_reset();
    }
    ~RtlHarness() {
        delete dut_;
    }

    void set_stall_config(uint32_t seed, uint32_t req_stall_pct, uint32_t rsp_delay_max) {
        rng_ = seed ? seed : 0x12345678u;
        req_stall_pct_ = req_stall_pct;
        rsp_delay_max_ = rsp_delay_max;
    }

    void hard_reset() {
        dut_->clk = 0;
        dut_->rst_n = 0;
        dut_->mmio_wr_en_i = 0;
        dut_->mmio_addr_i = 0;
        dut_->mmio_wdata_i = 0;
        dut_->mem_req_ready_i = 0;
        dut_->mem_rsp_valid_i = 0;
        dut_->mem_rsp_rdata_i = 0;
        pending_rsp_ = false;
        rsp_countdown_ = 0;
        for (int i = 0; i < 4; ++i) {
            dut_->clk = 0;
            dut_->eval();
            dut_->clk = 1;
            dut_->eval();
        }
        dut_->rst_n = 1;
        dut_->clk = 0;
        dut_->eval();
    }

    uint32_t mmio_read(uint32_t offset) {
        dut_->mmio_wr_en_i = 0;
        dut_->mmio_addr_i = static_cast<uint16_t>(offset & 0xFFFu);
        dut_->eval();
        return dut_->mmio_rdata_o;
    }

    void mmio_write(uint32_t offset, uint32_t value) {
        dut_->mmio_wr_en_i = 1;
        dut_->mmio_addr_i = static_cast<uint16_t>(offset & 0xFFFu);
        dut_->mmio_wdata_i = value;
        step_cycle();
        dut_->mmio_wr_en_i = 0;
        dut_->eval();
    }

    void write_dram(uint32_t addr, const void *src, size_t len) {
        dram_.write_bytes(addr, src, len);
    }

    void read_dram(uint32_t addr, void *dst, size_t len) const {
        dram_.read_bytes(addr, dst, len);
    }

    void write_u32(uint32_t addr, uint32_t v) {
        dram_.write_u32(addr, v);
    }

    uint32_t read_u32(uint32_t addr) const {
        return dram_.read_u32(addr);
    }

    // Mirror an entire DRAM image from a Simulator (used for ELF + args + arena setup)
    void copy_dram_range_from(const Simulator &sim, uint32_t base, size_t bytes) {
        std::vector<uint8_t> buf(bytes);
        if (sim.host_read_dram(base, buf.data(), bytes)) {
            dram_.write_bytes(base, buf.data(), bytes);
        }
    }

    void step_cycle(std::vector<RetireRecord> *trace_out = nullptr) {
        // Decide mem_req_ready_i and mem_rsp_valid_i before rising edge
        uint32_t ready = 1;
        if (pending_rsp_) {
            ready = 0;
        } else if (req_stall_pct_ > 0) {
            ready = ((next_rng() % 100u) >= req_stall_pct_) ? 1u : 0u;
        }

        uint32_t rsp_v = 0;
        uint32_t rsp_d = 0;
        if (pending_rsp_) {
            if (rsp_countdown_ == 0) {
                rsp_v = 1;
                rsp_d = pending_rdata_;
            }
        }

        dut_->mem_req_ready_i = static_cast<uint8_t>(ready);
        dut_->mem_rsp_valid_i = static_cast<uint8_t>(rsp_v);
        dut_->mem_rsp_rdata_i = rsp_d;

        dut_->clk = 0;
        dut_->eval();

        // Sample accepted memory request at rising edge (before state update)
        const bool req_fire = (dut_->mem_req_valid_o != 0) && (ready != 0);
        const bool req_we = (dut_->mem_req_we_o != 0);
        const uint32_t req_addr = dut_->mem_req_addr_o;
        const uint32_t req_wdata = dut_->mem_req_wdata_o;
        const uint32_t req_wstrb = dut_->mem_req_wstrb_o;

        // Verify payload stability under stall
        if (prev_req_stalled_) {
            if (!dut_->mem_req_valid_o || dut_->mem_req_we_o != prev_req_we_ ||
                dut_->mem_req_addr_o != prev_req_addr_ ||
                dut_->mem_req_wdata_o != prev_req_wdata_ ||
                dut_->mem_req_wstrb_o != prev_req_wstrb_) {
                std::fprintf(stderr, "FAIL: memory request payload mutated under stall!\n");
                ++g_failures;
            }
        }
        prev_req_stalled_ = (dut_->mem_req_valid_o != 0) && (ready == 0);
        prev_req_we_      = dut_->mem_req_we_o;
        prev_req_addr_    = dut_->mem_req_addr_o;
        prev_req_wdata_   = dut_->mem_req_wdata_o;
        prev_req_wstrb_   = dut_->mem_req_wstrb_o;

        // Rising edge
        dut_->clk = 1;
        dut_->eval();

        // Update memory slave model after rising edge
        if (pending_rsp_) {
            if (rsp_countdown_ == 0) {
                pending_rsp_ = false;
            } else {
                --rsp_countdown_;
            }
        }
        if (req_fire) {
            uint32_t rdata = 0;
            if (req_we) {
                const uint32_t cur = dram_.read_u32(req_addr);
                uint32_t next = cur;
                for (uint32_t b = 0; b < 4; ++b) {
                    if ((req_wstrb >> b) & 1u) {
                        const uint32_t mask = 0xFFu << (b * 8u);
                        next = (next & ~mask) | (req_wdata & mask);
                    }
                }
                dram_.write_u32(req_addr, next);
            } else {
                rdata = dram_.read_u32(req_addr);
            }
            pending_rsp_ = true;
            pending_rdata_ = rdata;
            rsp_countdown_ = (rsp_delay_max_ > 0) ? (next_rng() % (rsp_delay_max_ + 1u)) : 0u;
        }

        // Capture retirement trace pulse if asserted
        if (trace_out != nullptr && dut_->ret_valid_o != 0) {
            RetireRecord rec{};
            rec.seq         = trace_out->size() + 1;
            rec.core        = 0;
            rec.block       = dut_->ret_block_o;
            rec.warp        = dut_->ret_warp_o;
            rec.pc          = dut_->ret_pc_o;
            rec.insn        = dut_->ret_insn_o;
            rec.active_mask = dut_->ret_active_mask_o;
            rec.fault_err   = dut_->ret_fault_err_o;
            rec.fault_thread = dut_->ret_fault_thread_o;

            for (uint32_t i = 0; i < kW; ++i) {
                if ((rec.active_mask >> i) & 1u) {
                    rec.next_pc[i] = wide_word(dut_->ret_next_pc_o, i);
                }
            }
            for (uint32_t i = 0; i < kW; ++i) {
                if ((dut_->ret_rd_we_o >> i) & 1u) {
                    rec.x_writes.push_back(RegWrite{
                        static_cast<uint8_t>(i),
                        static_cast<uint8_t>(dut_->ret_rd_o),
                        wide_word(dut_->ret_rd_val_o, i),
                    });
                }
            }
            for (uint32_t i = 0; i < kW; ++i) {
                if ((dut_->ret_mem_valid_o >> i) & 1u) {
                    rec.mem_effects.push_back(MemEffect{
                        static_cast<uint8_t>(i),
                        static_cast<MemEffect::Kind>(dut_->ret_mem_kind_o),
                        wide_word(dut_->ret_mem_addr_o, i),
                        static_cast<uint8_t>(dut_->ret_mem_size_o),
                        wide_word(dut_->ret_mem_rval_o, i),
                        wide_word(dut_->ret_mem_wval_o, i),
                    });
                }
            }
            trace_out->push_back(std::move(rec));
        }

        // Clear stalling state after reset
        if (dut_->mmio_wr_en_i && dut_->mmio_addr_i == mmio::kReset && (dut_->mmio_wdata_i & 1u)) {
            pending_rsp_ = false;
            prev_req_stalled_ = false;
        }
    }

    bool run_until_idle(std::vector<RetireRecord> *trace_out = nullptr,
                        uint64_t max_cycles = 5'000'000ULL) {
        for (uint64_t c = 0; c < max_cycles; ++c) {
            step_cycle(trace_out);
            const uint32_t st = mmio_read(mmio::kStatus);
            if ((st & kStatusFaulted) != 0) {
                return false;
            }
            if ((st & kStatusBusy) == 0 && mmio_read(mmio::kHead) == mmio_read(mmio::kTail)) {
                return true;
            }
        }
        return false;
    }

private:
    uint32_t next_rng() {
        rng_ ^= rng_ << 13;
        rng_ ^= rng_ >> 17;
        rng_ ^= rng_ << 5;
        return rng_;
    }

    Vtiny_gpu_top *dut_ = nullptr;
    SparseMemory   dram_;
    uint32_t rng_ = 0x12345678u;
    uint32_t req_stall_pct_ = 0;
    uint32_t rsp_delay_max_ = 0;
    bool     pending_rsp_ = false;
    uint32_t pending_rdata_ = 0;
    uint32_t rsp_countdown_ = 0;
    bool     prev_req_stalled_ = false;
    uint8_t  prev_req_we_ = 0;
    uint32_t prev_req_addr_ = 0;
    uint32_t prev_req_wdata_ = 0;
    uint8_t  prev_req_wstrb_ = 0;
};

// Compare ISS and RTL retirement traces strictly field-by-field
bool compare_traces(const char *label,
                    const std::vector<RetireRecord> &iss_trace,
                    const std::vector<RetireRecord> &rtl_trace) {
    if (iss_trace.size() != rtl_trace.size()) {
        std::fprintf(stderr, "LOCKSTEP MISMATCH [%s W=%u]: trace length ISS=%zu RTL=%zu\n",
                     label, kW, iss_trace.size(), rtl_trace.size());
        return false;
    }
    for (size_t idx = 0; idx < iss_trace.size(); ++idx) {
        const auto &a = iss_trace[idx];
        const auto &b = rtl_trace[idx];
        bool ok = (a.core == b.core) &&
                  (a.block == b.block) &&
                  (a.warp == b.warp) &&
                  (a.pc == b.pc) &&
                  (a.insn == b.insn) &&
                  (a.active_mask == b.active_mask) &&
                  (a.fault_err == b.fault_err) &&
                  (a.fault_thread == b.fault_thread) &&
                  (a.x_writes.size() == b.x_writes.size()) &&
                  (a.mem_effects.size() == b.mem_effects.size());
        if (ok && a.fault_err == 0) {
            for (uint32_t l = 0; l < kW; ++l) {
                if (((a.active_mask >> l) & 1u) && (a.next_pc[l] != b.next_pc[l])) {
                    ok = false;
                    break;
                }
            }
        }
        if (ok) {
            for (size_t k = 0; k < a.x_writes.size(); ++k) {
                if (a.x_writes[k].lane != b.x_writes[k].lane ||
                    a.x_writes[k].rd != b.x_writes[k].rd ||
                    a.x_writes[k].value != b.x_writes[k].value) {
                    ok = false;
                    break;
                }
            }
        }
        if (ok) {
            for (size_t k = 0; k < a.mem_effects.size(); ++k) {
                if (a.mem_effects[k].lane != b.mem_effects[k].lane ||
                    a.mem_effects[k].kind != b.mem_effects[k].kind ||
                    a.mem_effects[k].addr != b.mem_effects[k].addr ||
                    a.mem_effects[k].size != b.mem_effects[k].size ||
                    a.mem_effects[k].read_val != b.mem_effects[k].read_val ||
                    a.mem_effects[k].write_val != b.mem_effects[k].write_val) {
                    ok = false;
                    break;
                }
            }
        }
        if (!ok) {
            std::fprintf(stderr, "LOCKSTEP MISMATCH [%s W=%u] at seq=%zu:\n  ISS: %s\n  RTL: %s\n",
                         label, kW, idx + 1,
                         format_retire_jsonl(a).c_str(),
                         format_retire_jsonl(b).c_str());
            return false;
        }
    }
    return true;
}

// Mirror ELF, arg slab, ring slot 0, and arena buffers from ISS to RTL, then run lockstep
void run_lockstep_launch(const char *label,
                         Simulator &iss,
                         RtlHarness &rtl,
                         const LaunchParams &lp,
                         uint32_t arena_used_bytes,
                         uint32_t stall_seed,
                         uint32_t stall_pct,
                         uint32_t rsp_delay) {
    // Copy image (first 64 KiB covers all kernels), arg slab, and arena bytes
    rtl.copy_dram_range_from(iss, kImageBase, 65536);
    if (lp.args_bytes > 0) {
        rtl.copy_dram_range_from(iss, lp.args_ptr, lp.args_bytes);
    }
    if (arena_used_bytes > 0) {
        rtl.copy_dram_range_from(iss, kArenaBase, arena_used_bytes);
    }

    CommandDescriptor desc{};
    desc.words[0]  = kCmdLaunch;
    desc.words[1]  = lp.entry_pc;
    desc.words[2]  = lp.args_ptr;
    desc.words[3]  = lp.args_bytes;
    desc.words[4]  = lp.grid_x;
    desc.words[5]  = lp.grid_y;
    desc.words[6]  = lp.grid_z;
    desc.words[7]  = lp.block_x;
    desc.words[8]  = lp.block_y;
    desc.words[9]  = lp.block_z;
    desc.words[10] = lp.shared_bytes;
    desc.words[11] = lp.req_features;

    // Write descriptor into both ISS and RTL ring slot 0
    for (uint32_t i = 0; i < 16; ++i) {
        iss.host_write_u32(kRingBase + i * 4u, desc.words[i]);
        rtl.write_u32(kRingBase + i * 4u, desc.words[i]);
    }

    std::vector<RetireRecord> iss_trace;
    std::vector<RetireRecord> rtl_trace;
    iss.set_retire_callback([&](const RetireRecord &rec) {
        iss_trace.push_back(rec);
    });

    iss.mmio_write(mmio::kTail, 1u);
    const bool iss_ok = iss.run_until_idle();

    rtl.set_stall_config(stall_seed, stall_pct, rsp_delay);
    rtl.mmio_write(mmio::kTail, 1u);
    const bool rtl_ok = rtl.run_until_idle(&rtl_trace);

    CHECK_EQ(iss_ok, true);
    CHECK_EQ(rtl_ok, true);
    CHECK_EQ(iss.mmio_read(mmio::kHead), rtl.mmio_read(mmio::kHead));
    CHECK(compare_traces(label, iss_trace, rtl_trace));

    // Compare final DRAM arena bytes identically
    std::vector<uint8_t> iss_mem(arena_used_bytes);
    std::vector<uint8_t> rtl_mem(arena_used_bytes);
    iss.host_read_dram(kArenaBase, iss_mem.data(), arena_used_bytes);
    rtl.read_dram(kArenaBase, rtl_mem.data(), arena_used_bytes);
    CHECK(iss_mem == rtl_mem);
}

// -----------------------------------------------------------------------------
// Lockstep kernel tests (vector_add, divergent_branch_shfl, shared_reduction, global_atomics)
// -----------------------------------------------------------------------------
void test_lockstep_vector_add() {
    MachineConfig cfg{};
    cfg.num_cores = 1;
    cfg.warps_per_core = kP;
    cfg.warp_width = kW;
    cfg.alus_per_core = 8;
    Simulator iss(cfg);
    HostRuntime rt(iss);
    RtlHarness rtl;

    CHECK_EQ(rtl.mmio_read(mmio::kAbiVersion), iss.mmio_read(mmio::kAbiVersion));
    CHECK_EQ(rtl.mmio_read(mmio::kGeometry), iss.mmio_read(mmio::kGeometry));
    CHECK_EQ(rtl.mmio_read(mmio::kSharedCap), iss.mmio_read(mmio::kSharedCap));

    const LoadedElf elf = rt.load_kernel_elf(kernel_path("vector_add"));
    const uint32_t N = (kW == 8) ? 29u : 45u;
    const uint32_t block_threads = (kW == 8) ? 13u : 21u;  // partial tail warp
    const uint32_t grid_x = (N + block_threads - 1u) / block_threads;

    std::vector<int32_t> h_a(N), h_b(N);
    for (uint32_t i = 0; i < N; ++i) {
        h_a[i] = static_cast<int32_t>(i * 7) - 50;
        h_b[i] = static_cast<int32_t>(i * 11) + 9;
    }
    const uint32_t d_a   = rt.arena().alloc(N * 4u);
    const uint32_t d_b   = rt.arena().alloc(N * 4u);
    const uint32_t d_out = rt.arena().alloc(N * 4u);
    rt.copy_to_device(d_a, h_a.data(), N * 4u);
    rt.copy_to_device(d_b, h_b.data(), N * 4u);

    struct VecAddArgs { uint32_t a, b, out, n; } args{d_a, d_b, d_out, N};
    const uint32_t d_args = rt.upload_args(&args, sizeof(args));

    LaunchParams lp{};
    lp.entry_pc   = elf.symbol_addr("vector_add_kernel");
    lp.args_ptr   = d_args;
    lp.args_bytes = sizeof(args);
    lp.grid_x     = grid_x;
    lp.block_x    = block_threads;

    run_lockstep_launch("vector_add", iss, rtl, lp, rt.arena().cursor() - kArenaBase,
                        0x101u, 35u, 3u);

    std::vector<int32_t> h_out(N, 0);
    rtl.read_dram(d_out, h_out.data(), N * 4u);
    for (uint32_t i = 0; i < N; ++i) {
        CHECK_EQ(h_out[i], h_a[i] + h_b[i]);
    }
}

void test_lockstep_divergent_branch_shfl() {
    MachineConfig cfg{};
    cfg.num_cores = 1;
    cfg.warps_per_core = kP;
    cfg.warp_width = kW;
    cfg.alus_per_core = 8;
    Simulator iss(cfg);
    HostRuntime rt(iss);
    RtlHarness rtl;

    const LoadedElf elf = rt.load_kernel_elf(kernel_path("divergent_branch_shfl"));
    const uint32_t N = kW + (kW / 2u) + 1u;  // 1 full + 1 partial warp

    std::vector<int32_t> h_in(N);
    for (uint32_t i = 0; i < N; ++i) {
        h_in[i] = static_cast<int32_t>(i) - 3;
    }

    const uint32_t d_in     = rt.arena().alloc(N * 4u);
    const uint32_t d_branch = rt.arena().alloc(N * 4u);
    const uint32_t d_smask  = rt.arena().alloc(N * 4u);
    const uint32_t d_ballot = rt.arena().alloc(N * 4u);
    const uint32_t d_shfl   = rt.arena().alloc(N * 4u);
    rt.copy_to_device(d_in, h_in.data(), N * 4u);

    struct DivShflArgs {
        uint32_t in, out_branch, out_split_mask, out_ballot, out_shfl, n;
    } args{d_in, d_branch, d_smask, d_ballot, d_shfl, N};
    const uint32_t d_args = rt.upload_args(&args, sizeof(args));

    LaunchParams lp{};
    lp.entry_pc   = elf.symbol_addr("divergent_branch_shfl_kernel");
    lp.args_ptr   = d_args;
    lp.args_bytes = sizeof(args);
    lp.grid_x     = 1;
    lp.block_x    = N;

    run_lockstep_launch("divergent_branch_shfl", iss, rtl, lp, rt.arena().cursor() - kArenaBase,
                        0x202u, 40u, 2u);
}

void test_lockstep_shared_reduction() {
    MachineConfig cfg{};
    cfg.num_cores = 1;
    cfg.warps_per_core = kP;
    cfg.warp_width = kW;
    cfg.alus_per_core = 8;
    Simulator iss(cfg);
    HostRuntime rt(iss);
    RtlHarness rtl;

    const LoadedElf elf = rt.load_kernel_elf(kernel_path("shared_reduction"));
    const uint32_t block_threads = (kW == 8) ? 19u : 35u;
    const uint32_t grid_x = 2;
    const uint32_t N = block_threads * grid_x - 3u;

    std::vector<int32_t> h_in(N);
    for (uint32_t i = 0; i < N; ++i) {
        h_in[i] = static_cast<int32_t>((i * 17) % 31) - 12;
    }

    const uint32_t d_in   = rt.arena().alloc(N * 4u);
    const uint32_t d_sums = rt.arena().alloc(grid_x * 4u);
    rt.copy_to_device(d_in, h_in.data(), N * 4u);

    struct SharedRedArgs { uint32_t in, block_sums, n; } args{d_in, d_sums, N};
    const uint32_t d_args = rt.upload_args(&args, sizeof(args));

    LaunchParams lp{};
    lp.entry_pc     = elf.symbol_addr("shared_reduction_kernel");
    lp.args_ptr     = d_args;
    lp.args_bytes   = sizeof(args);
    lp.grid_x       = grid_x;
    lp.block_x      = block_threads;
    lp.shared_bytes = ((block_threads * 4u + 15u) & ~15u);

    run_lockstep_launch("shared_reduction", iss, rtl, lp, rt.arena().cursor() - kArenaBase,
                        0x303u, 30u, 2u);
}

void test_lockstep_global_atomics() {
    MachineConfig cfg{};
    cfg.num_cores = 1;
    cfg.warps_per_core = kP;
    cfg.warp_width = kW;
    cfg.alus_per_core = 8;
    Simulator iss(cfg);
    HostRuntime rt(iss);
    RtlHarness rtl;

    const LoadedElf elf = rt.load_kernel_elf(kernel_path("global_atomics"));
    const uint32_t block_threads = (kW == 8) ? 14u : 22u;
    const uint32_t grid_x = 2;
    const uint32_t total_threads = block_threads * grid_x;
    const uint32_t iters = 2;

    const uint32_t d_gsum   = rt.arena().alloc(4);
    const uint32_t d_gswap  = rt.arena().alloc(4);
    const uint32_t d_oldadd = rt.arena().alloc(total_threads * 4u);
    const uint32_t d_oldswp = rt.arena().alloc(total_threads * 4u);
    const uint32_t d_ssum   = rt.arena().alloc(grid_x * 4u);

    const uint32_t init_sum  = 0u;
    const uint32_t init_swap = 0xDEADBEEFu;
    rt.copy_to_device(d_gsum, &init_sum, 4);
    rt.copy_to_device(d_gswap, &init_swap, 4);

    struct AtomicsArgs {
        uint32_t global_sum, global_swap_cell, old_add_vals, old_swap_vals, shared_sum_out, iters;
    } args{d_gsum, d_gswap, d_oldadd, d_oldswp, d_ssum, iters};
    const uint32_t d_args = rt.upload_args(&args, sizeof(args));

    LaunchParams lp{};
    lp.entry_pc     = elf.symbol_addr("global_atomics_kernel");
    lp.args_ptr     = d_args;
    lp.args_bytes   = sizeof(args);
    lp.grid_x       = grid_x;
    lp.block_x      = block_threads;
    lp.shared_bytes = 64u;

    run_lockstep_launch("global_atomics", iss, rtl, lp, rt.arena().cursor() - kArenaBase,
                        0x404u, 45u, 3u);
}

// -----------------------------------------------------------------------------
// RV32M divide/multiply corner cases + COPY op + heavy stalls
// -----------------------------------------------------------------------------
void test_rtl_rv32m_and_copy_stalls() {
    MachineConfig cfg{};
    cfg.num_cores = 1;
    cfg.warps_per_core = kP;
    cfg.warp_width = kW;
    cfg.alus_per_core = 8;
    Simulator iss(cfg);
    HostRuntime rt(iss);
    RtlHarness rtl;

    // 1. COPY command with heavy random backpressure
    const uint32_t src = rt.arena().alloc(64);
    const uint32_t dst = rt.arena().alloc(64);
    std::vector<uint8_t> h_src(64), h_dst(64, 0);
    for (size_t i = 0; i < h_src.size(); ++i) {
        h_src[i] = static_cast<uint8_t>((i * 29 + 7) & 0xFFu);
    }
    rtl.write_dram(src, h_src.data(), h_src.size());
    CommandDescriptor cdesc{};
    cdesc.words[0] = kCmdCopy;
    cdesc.words[1] = dst;
    cdesc.words[2] = src;
    cdesc.words[3] = 64;
    for (uint32_t i = 0; i < 16; ++i) {
        rtl.write_u32(kRingBase + i * 4u, cdesc.words[i]);
    }
    rtl.set_stall_config(0x505u, 60u, 4u);
    rtl.mmio_write(mmio::kTail, 1u);
    CHECK(rtl.run_until_idle());
    CHECK_EQ(rtl.mmio_read(mmio::kHead), 1u);
    rtl.read_dram(dst, h_dst.data(), h_dst.size());
    CHECK(h_dst == h_src);

    // 2. RV32M corner cases lockstep (INT_MIN / -1, div by 0, MULH/MULHSU/MULHU)
    rtl.mmio_write(mmio::kReset, 1u);
    rt.arena().reset();
    const uint32_t d_in  = rt.arena().alloc(64);
    const uint32_t d_out = rt.arena().alloc(64);
    const uint32_t inputs[6] = {
        0x80000000u, 0xFFFFFFFFu,
        0x12345678u, 0x00000000u,
        0x80000000u, 0x80000000u,
    };
    rt.copy_to_device(d_in, inputs, sizeof(inputs));

    const uint32_t entry = 0x80000010u;
    iss.host_write_u32(kExitStubAddr, kExitStubWord);
    const std::vector<uint32_t> prog = {
        enc_i(0x03, 8, 2, 10, 0),
        enc_i(0x03, 9, 2, 10, 4),
        enc_i(0x03, 5, 2, 8, 0),
        enc_i(0x03, 6, 2, 8, 4),
        enc_r(0x33, 7, 4, 5, 6, 1),  // DIV(INT_MIN, -1)
        enc_s(0x23, 2, 9, 7, 0),
        enc_r(0x33, 7, 6, 5, 6, 1),  // REM(INT_MIN, -1)
        enc_s(0x23, 2, 9, 7, 4),
        enc_i(0x03, 5, 2, 8, 8),
        enc_i(0x03, 6, 2, 8, 12),
        enc_r(0x33, 7, 4, 5, 6, 1),  // DIV(x, 0)
        enc_s(0x23, 2, 9, 7, 8),
        enc_r(0x33, 7, 7, 5, 6, 1),  // REMU(x, 0)
        enc_s(0x23, 2, 9, 7, 12),
        enc_i(0x03, 5, 2, 8, 16),
        enc_i(0x03, 6, 2, 8, 20),
        enc_r(0x33, 7, 1, 5, 6, 1),  // MULH
        enc_s(0x23, 2, 9, 7, 16),
        enc_r(0x33, 7, 2, 5, 6, 1),  // MULHSU
        enc_s(0x23, 2, 9, 7, 20),
        kInsnRet,
    };
    for (size_t i = 0; i < prog.size(); ++i) {
        iss.host_write_u32(entry + static_cast<uint32_t>(i * 4u), prog[i]);
    }
    const uint32_t ptrs[2] = {d_in, d_out};
    const uint32_t d_args = rt.upload_args(ptrs, sizeof(ptrs));

    LaunchParams lp{};
    lp.entry_pc = entry;
    lp.args_ptr = d_args;
    lp.args_bytes = sizeof(ptrs);
    lp.grid_x = 1;
    lp.block_x = 2;

    run_lockstep_launch("rv32m_corners", iss, rtl, lp, rt.arena().cursor() - kArenaBase,
                        0x606u, 50u, 2u);
}

// -----------------------------------------------------------------------------
// All 4 fault categories + MMIO RESET recovery on RTL (matched against ISS)
// -----------------------------------------------------------------------------
void test_rtl_faults_and_reset() {
    MachineConfig cfg{};
    cfg.num_cores = 1;
    cfg.warps_per_core = kP;
    cfg.warp_width = kW;
    cfg.alus_per_core = 8;
    Simulator iss(cfg);
    RtlHarness rtl;

    auto run_fault_case = [&](const char *name,
                              const std::vector<uint32_t> &prog,
                              const CommandDescriptor &desc,
                              uint32_t expected_err) {
        iss.mmio_write(mmio::kReset, 1u);
        rtl.mmio_write(mmio::kReset, 1u);

        const uint32_t entry = 0x80000010u;
        iss.host_write_u32(kExitStubAddr, kExitStubWord);
        rtl.write_u32(kExitStubAddr, kExitStubWord);
        for (size_t i = 0; i < prog.size(); ++i) {
            iss.host_write_u32(entry + static_cast<uint32_t>(i * 4u), prog[i]);
            rtl.write_u32(entry + static_cast<uint32_t>(i * 4u), prog[i]);
        }
        for (uint32_t i = 0; i < 16; ++i) {
            iss.host_write_u32(kRingBase + i * 4u, desc.words[i]);
            rtl.write_u32(kRingBase + i * 4u, desc.words[i]);
        }

        std::vector<RetireRecord> iss_tr, rtl_tr;
        iss.set_retire_callback([&](const RetireRecord &r) { iss_tr.push_back(r); });

        iss.mmio_write(mmio::kTail, 1u);
        const bool iss_ok = iss.run_until_idle();

        rtl.set_stall_config(0x707u, 25u, 2u);
        rtl.mmio_write(mmio::kTail, 1u);
        const bool rtl_ok = rtl.run_until_idle(&rtl_tr);

        CHECK_EQ(iss_ok, false);
        CHECK_EQ(rtl_ok, false);
        CHECK_EQ(iss.mmio_read(mmio::kError), expected_err);
        CHECK_EQ(rtl.mmio_read(mmio::kError), expected_err);
        CHECK_EQ(rtl.mmio_read(mmio::kFaultPc), iss.mmio_read(mmio::kFaultPc));
        CHECK_EQ(rtl.mmio_read(mmio::kFaultBlock), iss.mmio_read(mmio::kFaultBlock));
        CHECK_EQ(rtl.mmio_read(mmio::kFaultThread), iss.mmio_read(mmio::kFaultThread));
        CHECK_EQ(rtl.mmio_read(mmio::kHead), 0u);
        CHECK(compare_traces(name, iss_tr, rtl_tr));
    };

    auto make_launch = [](uint32_t block_x, uint32_t shared_bytes = 0) {
        CommandDescriptor d{};
        d.words[0]  = kCmdLaunch;
        d.words[1]  = 0x80000010u;
        d.words[4]  = 1;
        d.words[5]  = 1;
        d.words[6]  = 1;
        d.words[7]  = block_x;
        d.words[8]  = 1;
        d.words[9]  = 1;
        d.words[10] = shared_bytes;
        return d;
    };

    // Error 1: Queue / descriptor (unknown opcode, oversized block)
    {
        CommandDescriptor bad{};
        bad.words[0] = 99u;
        run_fault_case("err1_bad_op", {kInsnRet}, bad, 1u);
    }
    run_fault_case("err1_bad_block", {kInsnRet}, make_launch(kP * kW + 1u), 1u);

    // Error 2: Illegal instruction (ECALL, EBREAK, CSR write)
    run_fault_case("err2_ecall", {kInsnEcall, kInsnRet}, make_launch(4), 2u);
    run_fault_case("err2_ebreak", {kInsnEbreak, kInsnRet}, make_launch(4), 2u);
    run_fault_case("err2_csr_wr", {enc_i(0x73, 5, 1, 5, 0xCC0), kInsnRet}, make_launch(4), 2u);

    // Error 3: Address / alignment / guard / shared OOB (including mixed-lane valid+faulting loads)
    run_fault_case("err3_guard",
                   {enc_i(0x13, 5, 0, 0, -64), enc_i(0x03, 6, 2, 5, 0), kInsnRet},
                   make_launch(1), 3u);
    run_fault_case("err3_align",
                   {enc_u(0x37, 5, kArenaBase), enc_i(0x03, 6, 2, 5, 2), kInsnRet},
                   make_launch(1), 3u);
    run_fault_case("err3_sram_oob",
                   {enc_i(0x13, 5, 0, 0, 16), enc_r(0x0B, 6, 0, 5, 0, 1), kInsnRet},
                   make_launch(1, 16), 3u);
    // Mixed-lane faulting LW: lane 0 reads valid 0x83000000, lane 1 faults on misaligned 0x83000002
    run_fault_case("err3_mixed_lw",
                   {enc_i(0x73, 5, 2, 0, 0xCCC),   // csrr t0, lane
                    enc_i(0x13, 5, 1, 5, 1),       // slli t0, t0, 1  (2*lane)
                    enc_u(0x37, 6, kArenaBase),    // lui  t1, 0x83000
                    enc_r(0x33, 6, 0, 6, 5, 0),    // add  t1, t1, t0
                    enc_i(0x03, 7, 2, 6, 0),       // lw   t2, 0(t1) -> lane 0 ok, lane 1 misaligned
                    kInsnRet},
                   make_launch(4), 3u);
    // Mixed-lane faulting tg.ld.s: shared=16, lane 0 reads offset 0, lane 1 faults on offset 16
    run_fault_case("err3_mixed_lds",
                   {enc_i(0x73, 5, 2, 0, 0xCCC),   // csrr t0, lane
                    enc_i(0x13, 5, 1, 5, 4),       // slli t0, t0, 4  (16*lane)
                    enc_r(0x0B, 7, 0, 5, 0, 1),    // tg.ld.s t2, t0, 0 -> lane 0 ok, lane 1 OOB
                    kInsnRet},
                   make_launch(4, 16), 3u);

    // Error 4: Collective (bar PC mismatch, join deadlock, non-uniform tg.split b)
    run_fault_case("err4_bar_pc",
                   {enc_i(0x73, 5, 2, 0, 0xCCC), enc_b(0, 5, 0, 12),
                    kInsnBar, kInsnRet, kInsnBar, kInsnRet},
                   make_launch(4), 4u);
    run_fault_case("err4_join_exit",
                   {enc_i(0x73, 5, 2, 0, 0xCCC), enc_b(0, 5, 0, 12),
                    kInsnJoin, kInsnRet, kInsnExit},
                   make_launch(4), 4u);
    run_fault_case("err4_split_b",
                   {enc_i(0x73, 5, 2, 0, 0xCCC), enc_i(0x13, 6, 0, 0, 1),
                    enc_r(0x0B, 7, 1, 6, 5, 0), kInsnRet},
                   make_launch(4), 4u);

    // Verify MMIO RESET clears fault and allows subsequent valid launch to pass
    rtl.mmio_write(mmio::kReset, 1u);
    CHECK_EQ(rtl.mmio_read(mmio::kStatus), 0u);
    CHECK_EQ(rtl.mmio_read(mmio::kError), 0u);
    CHECK_EQ(rtl.mmio_read(mmio::kHead), 0u);
    CHECK_EQ(rtl.mmio_read(mmio::kTail), 0u);

    rtl.write_u32(kExitStubAddr, kExitStubWord);
    rtl.write_u32(0x80000010u, kInsnRet);
    const CommandDescriptor ok_desc = make_launch(4);
    for (uint32_t i = 0; i < 16; ++i) {
        rtl.write_u32(kRingBase + i * 4u, ok_desc.words[i]);
    }
    rtl.mmio_write(mmio::kTail, 1u);
    CHECK(rtl.run_until_idle());
    CHECK_EQ(rtl.mmio_read(mmio::kHead), 1u);
    CHECK_EQ(rtl.mmio_read(mmio::kStatus), 0u);
}

// Full-block capacity lockstep test (exercises P*W threads in a single block, e.g. 128 or 256)
void test_lockstep_full_block_vector_add() {
    MachineConfig cfg{};
    cfg.num_cores = 1;
    cfg.warps_per_core = kP;
    cfg.warp_width = kW;
    cfg.alus_per_core = 8;
    Simulator iss(cfg);
    HostRuntime rt(iss);
    RtlHarness rtl;

    const LoadedElf elf = rt.load_kernel_elf(kernel_path("vector_add"));
    const uint32_t N = kP * kW;

    std::vector<int32_t> h_a(N), h_b(N);
    for (uint32_t i = 0; i < N; ++i) {
        h_a[i] = static_cast<int32_t>(i * 5) - 64;
        h_b[i] = static_cast<int32_t>(i * 3) + 17;
    }
    const uint32_t d_a   = rt.arena().alloc(N * 4u);
    const uint32_t d_b   = rt.arena().alloc(N * 4u);
    const uint32_t d_out = rt.arena().alloc(N * 4u);
    rt.copy_to_device(d_a, h_a.data(), N * 4u);
    rt.copy_to_device(d_b, h_b.data(), N * 4u);

    struct VecAddArgs { uint32_t a, b, out, n; } args{d_a, d_b, d_out, N};
    const uint32_t d_args = rt.upload_args(&args, sizeof(args));

    LaunchParams lp{};
    lp.entry_pc   = elf.symbol_addr("vector_add_kernel");
    lp.args_ptr   = d_args;
    lp.args_bytes = sizeof(args);
    lp.grid_x     = 1;
    lp.block_x    = N;

    run_lockstep_launch("full_block_vector_add", iss, rtl, lp, rt.arena().cursor() - kArenaBase,
                        0x808u, 20u, 2u);

    std::vector<int32_t> h_out(N, 0);
    rtl.read_dram(d_out, h_out.data(), N * 4u);
    for (uint32_t i = 0; i < N; ++i) {
        CHECK_EQ(h_out[i], h_a[i] + h_b[i]);
    }
}

}  // namespace

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);

    auto run = [](const char *name, auto fn) {
        const int before = g_failures;
        fn();
        if (g_failures == before) {
            std::printf("[PASS P=%u W=%u] %s\n", kP, kW, name);
        } else {
            std::printf("[FAIL P=%u W=%u] %s\n", kP, kW, name);
        }
    };

    run("lockstep_vector_add", [] { test_lockstep_vector_add(); });
    run("lockstep_full_block_vector_add", [] { test_lockstep_full_block_vector_add(); });
    run("lockstep_divergent_branch_shfl", [] { test_lockstep_divergent_branch_shfl(); });
    run("lockstep_shared_reduction", [] { test_lockstep_shared_reduction(); });
    run("lockstep_global_atomics", [] { test_lockstep_global_atomics(); });
    run("rtl_rv32m_and_copy_stalls", [] { test_rtl_rv32m_and_copy_stalls(); });
    run("rtl_faults_and_reset", [] { test_rtl_faults_and_reset(); });

    if (g_failures != 0) {
        std::fprintf(stderr, "TOTAL FAILURES [P=%u W=%u]: %d\n", kP, kW, g_failures);
        return 1;
    }
    std::printf("ALL RTL LOCKSTEP + FAULT/STALL TESTS PASSED [P=%u W=%u]\n", kP, kW);
    return 0;
}
