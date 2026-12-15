#include "tinygpu/arch.h"
#include "tinygpu/iss.h"
#include "tinygpu/runtime.h"
#include "tinygpu/trace.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

using namespace tinygpu;

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                         \
    do {                                                                                    \
        if (!(cond)) {                                                                      \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);            \
            ++g_failures;                                                                   \
            return;                                                                         \
        }                                                                                   \
    } while (0)

#define CHECK_EQ(a, b)                                                                      \
    do {                                                                                    \
        auto _va = (a);                                                                     \
        auto _vb = (b);                                                                     \
        if (!(_va == _vb)) {                                                                \
            std::fprintf(stderr, "FAIL %s:%d: %s != %s (0x%llx vs 0x%llx)\n",               \
                         __FILE__, __LINE__, #a, #b,                                        \
                         static_cast<unsigned long long>(_va),                              \
                         static_cast<unsigned long long>(_vb));                             \
            ++g_failures;                                                                   \
            return;                                                                         \
        }                                                                                   \
    } while (0)

// RV32 instruction encoders for targeted unit tests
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

constexpr uint32_t kInsnRet    = enc_i(0x67, 0, 0, 1, 0);        // jalr x0, 0(ra)
constexpr uint32_t kInsnEcall  = 0x00000073u;
constexpr uint32_t kInsnEbreak = 0x00100073u;
constexpr uint32_t kInsnJoin   = enc_r(0x0B, 0, 2, 0, 0, 0);
constexpr uint32_t kInsnBar    = enc_r(0x0B, 0, 3, 0, 0, 0);
constexpr uint32_t kInsnExit   = kExitStubWord;

uint32_t load_raw_program(Simulator &sim, const std::vector<uint32_t> &insns,
                          uint32_t entry = 0x80000010u) {
    sim.host_write_u32(kExitStubAddr, kExitStubWord);
    for (size_t i = 0; i < insns.size(); ++i) {
        sim.host_write_u32(entry + static_cast<uint32_t>(i * 4u), insns[i]);
    }
    return entry;
}

std::string kernel_path(const char *name) {
    return std::string(TINYGPU_KERNEL_DIR) + "/" + name + ".elf";
}

// -----------------------------------------------------------------------------
// Test 1: MMIO geometry, ArenaAllocator 64-bit bounds, and SparseMemory high addr
// -----------------------------------------------------------------------------
void test_mmio_and_arena() {
    MachineConfig cfg{};
    cfg.num_cores = 2;
    cfg.warps_per_core = 4;
    cfg.warp_width = 16;
    cfg.alus_per_core = 8;
    cfg.shared_capacity = 32768;
    Simulator sim(cfg);

    CHECK_EQ(sim.mmio_read(mmio::kAbiVersion), 1u);
    CHECK_EQ(sim.mmio_read(mmio::kFeatures), 0u);
    CHECK_EQ(sim.mmio_read(mmio::kGeometry), (2u) | (4u << 8) | (16u << 16) | (8u << 24));
    CHECK_EQ(sim.mmio_read(mmio::kSharedCap), 32768u);
    CHECK_EQ(sim.mmio_read(mmio::kHead), 0u);
    CHECK_EQ(sim.mmio_read(mmio::kTail), 0u);
    CHECK_EQ(sim.mmio_read(mmio::kStatus), 0u);

    // Sparse memory near top of arena without allocating 2 GiB
    const uint32_t high_addr = kArenaLimit - 3u;  // 0xFFFFFFBC
    const uint32_t magic = 0xCAFEBABEu;
    CHECK(sim.host_write_dram(high_addr, &magic, 4));
    uint32_t readback = 0;
    CHECK(sim.host_read_dram(high_addr, &readback, 4));
    CHECK_EQ(readback, magic);
    // Writing into guard sector fails
    CHECK(!sim.host_write_dram(kGuardBase, &magic, 4));

    // Arena allocator alignment and overflow checks
    ArenaAllocator arena;
    const uint32_t p0 = arena.alloc(13);
    const uint32_t p1 = arena.alloc(64);
    CHECK_EQ(p0, kArenaBase);
    CHECK_EQ(p1, kArenaBase + 64u);

    bool threw = false;
    try {
        (void)arena.alloc(0x80000000ULL);  // exceeds remaining arena
    } catch (const std::runtime_error &) {
        threw = true;
    }
    CHECK(threw);
}

// -----------------------------------------------------------------------------
// Test 2: vector_add kernel for W=8 and W=16 (with partial tail warps + trace)
// -----------------------------------------------------------------------------
void test_vector_add(uint32_t W) {
    MachineConfig cfg{};
    cfg.num_cores = 1;
    cfg.warps_per_core = 4;
    cfg.warp_width = W;
    cfg.alus_per_core = 8;
    Simulator sim(cfg);
    HostRuntime rt(sim);

    uint64_t trace_count = 0;
    std::string sample_jsonl;
    sim.set_retire_callback([&](const RetireRecord &rec) {
        ++trace_count;
        if (trace_count == 1) {
            sample_jsonl = format_retire_jsonl(rec);
        }
    });

    const LoadedElf elf = rt.load_kernel_elf(kernel_path("vector_add"));
    const uint32_t N = 53;  // deliberately not a multiple of 8 or 16
    const uint32_t block_threads = (W == 8) ? 21u : 29u;  // partial tail warp per block
    const uint32_t grid_x = (N + block_threads - 1u) / block_threads;

    std::vector<int32_t> h_a(N), h_b(N), h_out(N, -1);
    for (uint32_t i = 0; i < N; ++i) {
        h_a[i] = static_cast<int32_t>(i * 7) - 100;
        h_b[i] = static_cast<int32_t>(i * 13) + 5;
    }

    const uint32_t d_a   = rt.arena().alloc(N * sizeof(int32_t));
    const uint32_t d_b   = rt.arena().alloc(N * sizeof(int32_t));
    const uint32_t d_out = rt.arena().alloc(N * sizeof(int32_t));
    rt.copy_to_device(d_a, h_a.data(), N * sizeof(int32_t));
    rt.copy_to_device(d_b, h_b.data(), N * sizeof(int32_t));

    struct VecAddArgs {
        uint32_t a, b, out, n;
    } args{d_a, d_b, d_out, N};
    const uint32_t d_args = rt.upload_args(&args, sizeof(args));

    LaunchParams lp{};
    lp.entry_pc   = elf.symbol_addr("vector_add_kernel");
    lp.args_ptr   = d_args;
    lp.args_bytes = sizeof(args);
    lp.grid_x     = grid_x;
    lp.block_x    = block_threads;
    rt.submit_launch(lp);
    CHECK(rt.wait_idle());
    CHECK_EQ(sim.mmio_read(mmio::kHead), 1u);
    CHECK(trace_count > 0);
    CHECK(sample_jsonl.find("\"seq\":1") != std::string::npos);

    rt.copy_from_device(h_out.data(), d_out, N * sizeof(int32_t));
    for (uint32_t i = 0; i < N; ++i) {
        CHECK_EQ(h_out[i], h_a[i] + h_b[i]);
    }
}

// -----------------------------------------------------------------------------
// Test 3: divergent_branch_shfl kernel for W=8 and W=16
// -----------------------------------------------------------------------------
void test_divergent_branch_shfl(uint32_t W) {
    MachineConfig cfg{};
    cfg.num_cores = 1;
    cfg.warps_per_core = 4;
    cfg.warp_width = W;
    cfg.alus_per_core = 8;
    Simulator sim(cfg);
    HostRuntime rt(sim);

    const LoadedElf elf = rt.load_kernel_elf(kernel_path("divergent_branch_shfl"));
    const uint32_t N = W + (W / 2u) + 1u;  // 1 full warp + 1 partial tail warp

    std::vector<int32_t> h_in(N);
    for (uint32_t i = 0; i < N; ++i) {
        h_in[i] = static_cast<int32_t>(i) - 4;  // mix of <=0 and >0 for ballot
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
    rt.submit_launch(lp);
    CHECK(rt.wait_idle());

    std::vector<int32_t> h_branch(N), h_shfl(N);
    std::vector<uint32_t> h_smask(N), h_ballot(N);
    rt.copy_from_device(h_branch.data(), d_branch, N * 4u);
    rt.copy_from_device(h_smask.data(), d_smask, N * 4u);
    rt.copy_from_device(h_ballot.data(), d_ballot, N * 4u);
    rt.copy_from_device(h_shfl.data(), d_shfl, N * 4u);

    for (uint32_t tid = 0; tid < N; ++tid) {
        const uint32_t warp = tid / W;
        const uint32_t lane = tid % W;
        const uint32_t warp_start = warp * W;
        const uint32_t warp_lanes = std::min(W, N - warp_start);
        const uint32_t vmask = (warp_lanes == 32) ? 0xFFFFFFFFu : ((1u << warp_lanes) - 1u);

        const int32_t x = h_in[tid];
        const int32_t bres = ((lane & 1u) == 0u)
                                 ? ((x * 3 + 7) ^ 0x55)
                                 : ((x - 11) * 5 + 19);
        const bool pred_split = (lane < (W / 2u));
        const int32_t exp_branch = pred_split ? (bres + 100) : (bres - 100);
        CHECK_EQ(h_branch[tid], exp_branch);

        const uint32_t lo_mask = ((1u << (W / 2u)) - 1u) & vmask;
        const uint32_t hi_mask = (~lo_mask) & vmask;
        const uint32_t exp_smask = pred_split ? lo_mask : hi_mask;
        CHECK_EQ(h_smask[tid], exp_smask);

        uint32_t exp_ballot = 0;
        for (uint32_t l = 0; l < warp_lanes; ++l) {
            if (h_in[warp_start + l] > 0) {
                exp_ballot |= (1u << l);
            }
        }
        CHECK_EQ(h_ballot[tid], exp_ballot);

        const uint32_t partner = lane ^ 1u;
        const int32_t exp_shfl = (partner < warp_lanes) ? h_in[warp_start + partner] : 0;
        CHECK_EQ(h_shfl[tid], exp_shfl);
    }
}

// -----------------------------------------------------------------------------
// Test 4: shared_reduction kernel for W=8 and W=16 (multi-warp, partial tail)
// -----------------------------------------------------------------------------
void test_shared_reduction(uint32_t W) {
    MachineConfig cfg{};
    cfg.num_cores = 1;
    cfg.warps_per_core = 4;
    cfg.warp_width = W;
    cfg.alus_per_core = 8;
    Simulator sim(cfg);
    HostRuntime rt(sim);

    const LoadedElf elf = rt.load_kernel_elf(kernel_path("shared_reduction"));
    const uint32_t block_threads = (W == 8) ? 27u : 51u;  // 4 warps with partial tail
    const uint32_t grid_x = 3;
    const uint32_t N = block_threads * grid_x - 5u;

    std::vector<int32_t> h_in(N);
    for (uint32_t i = 0; i < N; ++i) {
        h_in[i] = static_cast<int32_t>((i * 19) % 41) - 17;
    }

    const uint32_t d_in   = rt.arena().alloc(N * 4u);
    const uint32_t d_sums = rt.arena().alloc(grid_x * 4u);
    rt.copy_to_device(d_in, h_in.data(), N * 4u);

    struct SharedRedArgs {
        uint32_t in, block_sums, n;
    } args{d_in, d_sums, N};
    const uint32_t d_args = rt.upload_args(&args, sizeof(args));

    LaunchParams lp{};
    lp.entry_pc     = elf.symbol_addr("shared_reduction_kernel");
    lp.args_ptr     = d_args;
    lp.args_bytes   = sizeof(args);
    lp.grid_x       = grid_x;
    lp.block_x      = block_threads;
    lp.shared_bytes = ((block_threads * 4u + 15u) & ~15u);
    rt.submit_launch(lp);
    CHECK(rt.wait_idle());

    std::vector<int32_t> h_sums(grid_x, 0);
    rt.copy_from_device(h_sums.data(), d_sums, grid_x * 4u);
    for (uint32_t b = 0; b < grid_x; ++b) {
        int32_t expected = 0;
        for (uint32_t t = 0; t < block_threads; ++t) {
            const uint32_t gid = b * block_threads + t;
            if (gid < N) {
                expected += h_in[gid];
            }
        }
        CHECK_EQ(h_sums[b], expected);
    }
}

// -----------------------------------------------------------------------------
// Test 5: global_atomics kernel for W=8 and W=16 (multi-core contention)
// -----------------------------------------------------------------------------
void test_global_atomics(uint32_t W) {
    MachineConfig cfg{};
    cfg.num_cores = 2;
    cfg.warps_per_core = 4;
    cfg.warp_width = W;
    cfg.alus_per_core = 8;
    Simulator sim(cfg);
    HostRuntime rt(sim);

    const LoadedElf elf = rt.load_kernel_elf(kernel_path("global_atomics"));
    const uint32_t block_threads = (W == 8) ? 20u : 37u;
    const uint32_t grid_x = 3;
    const uint32_t total_threads = block_threads * grid_x;
    const uint32_t iters = 4;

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
    rt.submit_launch(lp);
    CHECK(rt.wait_idle());

    uint32_t final_sum = 0;
    uint32_t final_swap = 0;
    std::vector<uint32_t> old_swaps(total_threads, 0);
    std::vector<uint32_t> shared_sums(grid_x, 0);
    rt.copy_from_device(&final_sum, d_gsum, 4);
    rt.copy_from_device(&final_swap, d_gswap, 4);
    rt.copy_from_device(old_swaps.data(), d_oldswp, total_threads * 4u);
    rt.copy_from_device(shared_sums.data(), d_ssum, grid_x * 4u);

    const uint32_t exp_sum = iters * (total_threads * (total_threads + 1u) / 2u);
    CHECK_EQ(final_sum, exp_sum);

    // Swap permutation check: {old_swaps} U {final_swap} == {init_swap} U {100..100+total_threads-1}
    std::set<uint32_t> observed(old_swaps.begin(), old_swaps.end());
    observed.insert(final_swap);
    std::set<uint32_t> expected;
    expected.insert(init_swap);
    for (uint32_t g = 0; g < total_threads; ++g) {
        expected.insert(100u + g);
    }
    CHECK(observed == expected);

    for (uint32_t b = 0; b < grid_x; ++b) {
        CHECK_EQ(shared_sums[b], block_threads * iters);
    }
}

// -----------------------------------------------------------------------------
// Test 6: RV32M multiply/divide/remainder corner cases (div-by-0, INT_MIN / -1)
// -----------------------------------------------------------------------------
void test_rv32m_corner_cases() {
    Simulator sim;
    HostRuntime rt(sim);

    const uint32_t d_in  = rt.arena().alloc(64);
    const uint32_t d_out = rt.arena().alloc(64);

    // Input array: [a, b] pairs at offsets 0, 8, 16, 24
    const uint32_t inputs[8] = {
        0x80000000u, 0xFFFFFFFFu,  // INT_MIN, -1
        0x12345678u, 0x00000000u,  // positive, 0
        0xFFFFFFF0u, 0x00000003u,  // -16, 3
        0x80000000u, 0x80000000u,  // INT_MIN, INT_MIN (for MULH/MULHSU/MULHU)
    };
    rt.copy_to_device(d_in, inputs, sizeof(inputs));

    // Program: a0 = arg slab containing {d_in, d_out}
    // Load base pointers into s0 (x8) = d_in, s1 (x9) = d_out
    std::vector<uint32_t> prog = {
        enc_i(0x03, 8, 2, 10, 0),   // lw x8, 0(a0)   -> d_in
        enc_i(0x03, 9, 2, 10, 4),   // lw x9, 4(a0)   -> d_out

        // Pair 0: INT_MIN, -1 -> DIV=INT_MIN, REM=0, DIVU=0, REMU=INT_MIN
        enc_i(0x03, 5, 2, 8, 0),    // lw t0, 0(x8)
        enc_i(0x03, 6, 2, 8, 4),    // lw t1, 4(x8)
        enc_r(0x33, 7, 4, 5, 6, 1), // div  t2, t0, t1
        enc_s(0x23, 2, 9, 7, 0),    // sw   t2, 0(x9)
        enc_r(0x33, 7, 6, 5, 6, 1), // rem  t2, t0, t1
        enc_s(0x23, 2, 9, 7, 4),    // sw   t2, 4(x9)
        enc_r(0x33, 7, 5, 5, 6, 1), // divu t2, t0, t1
        enc_s(0x23, 2, 9, 7, 8),    // sw   t2, 8(x9)
        enc_r(0x33, 7, 7, 5, 6, 1), // remu t2, t0, t1
        enc_s(0x23, 2, 9, 7, 12),   // sw   t2, 12(x9)

        // Pair 1: x / 0 -> DIV=-1, DIVU=-1, REM=x, REMU=x
        enc_i(0x03, 5, 2, 8, 8),
        enc_i(0x03, 6, 2, 8, 12),
        enc_r(0x33, 7, 4, 5, 6, 1),
        enc_s(0x23, 2, 9, 7, 16),
        enc_r(0x33, 7, 5, 5, 6, 1),
        enc_s(0x23, 2, 9, 7, 20),
        enc_r(0x33, 7, 6, 5, 6, 1),
        enc_s(0x23, 2, 9, 7, 24),
        enc_r(0x33, 7, 7, 5, 6, 1),
        enc_s(0x23, 2, 9, 7, 28),

        // Pair 2: -16, 3 -> DIV=-5, REM=-1
        enc_i(0x03, 5, 2, 8, 16),
        enc_i(0x03, 6, 2, 8, 20),
        enc_r(0x33, 7, 4, 5, 6, 1),
        enc_s(0x23, 2, 9, 7, 32),
        enc_r(0x33, 7, 6, 5, 6, 1),
        enc_s(0x23, 2, 9, 7, 36),

        // Pair 3: INT_MIN * INT_MIN -> MULH=0x40000000, MULHSU=0xC0000000, MULHU=0x40000000
        enc_i(0x03, 5, 2, 8, 24),
        enc_i(0x03, 6, 2, 8, 28),
        enc_r(0x33, 7, 1, 5, 6, 1), // mulh
        enc_s(0x23, 2, 9, 7, 40),
        enc_r(0x33, 7, 2, 5, 6, 1), // mulhsu
        enc_s(0x23, 2, 9, 7, 44),
        enc_r(0x33, 7, 3, 5, 6, 1), // mulhu
        enc_s(0x23, 2, 9, 7, 48),

        kInsnRet,
    };
    const uint32_t entry = load_raw_program(sim, prog);
    const uint32_t ptrs[2] = {d_in, d_out};
    const uint32_t d_args = rt.upload_args(ptrs, sizeof(ptrs));

    LaunchParams lp{};
    lp.entry_pc = entry;
    lp.args_ptr = d_args;
    lp.args_bytes = sizeof(ptrs);
    lp.grid_x = 1;
    lp.block_x = 1;
    rt.submit_launch(lp);
    CHECK(rt.wait_idle());

    uint32_t out[13] = {};
    rt.copy_from_device(out, d_out, sizeof(out));
    CHECK_EQ(out[0], 0x80000000u);  // INT_MIN / -1
    CHECK_EQ(out[1], 0x00000000u);  // INT_MIN % -1
    CHECK_EQ(out[2], 0x00000000u);  // 0x80000000u / 0xFFFFFFFFu
    CHECK_EQ(out[3], 0x80000000u);  // 0x80000000u % 0xFFFFFFFFu
    CHECK_EQ(out[4], 0xFFFFFFFFu);  // DIV by 0
    CHECK_EQ(out[5], 0xFFFFFFFFu);  // DIVU by 0
    CHECK_EQ(out[6], 0x12345678u);  // REM by 0
    CHECK_EQ(out[7], 0x12345678u);  // REMU by 0
    CHECK_EQ(out[8], static_cast<uint32_t>(-5));
    CHECK_EQ(out[9], static_cast<uint32_t>(-1));
    CHECK_EQ(out[10], 0x40000000u); // MULH(INT_MIN, INT_MIN)
    CHECK_EQ(out[11], 0xC0000000u); // MULHSU(INT_MIN, 0x80000000u)
    CHECK_EQ(out[12], 0x40000000u); // MULHU(0x80000000u, 0x80000000u)
}

// -----------------------------------------------------------------------------
// Test 7: COPY command (valid + overlapping/invalid rejection)
// -----------------------------------------------------------------------------
void test_copy_command() {
    Simulator sim;
    HostRuntime rt(sim);

    const uint32_t src = rt.arena().alloc(256);
    const uint32_t dst = rt.arena().alloc(256);
    std::vector<uint8_t> h_src(256), h_dst(256, 0);
    for (size_t i = 0; i < h_src.size(); ++i) {
        h_src[i] = static_cast<uint8_t>((i * 37 + 11) & 0xFFu);
    }
    rt.copy_to_device(src, h_src.data(), h_src.size());

    rt.submit_copy(dst, src, 256);
    CHECK(rt.wait_idle());
    CHECK_EQ(sim.mmio_read(mmio::kHead), 1u);

    rt.copy_from_device(h_dst.data(), dst, h_dst.size());
    CHECK(h_dst == h_src);

    // Overlapping COPY must fault with error = 1 (QueueDescriptor)
    rt.submit_copy(src + 16u, src, 64);
    CHECK(!rt.wait_idle());
    CHECK(sim.is_faulted());
    CHECK_EQ(sim.mmio_read(mmio::kError), static_cast<uint32_t>(ErrorCode::QueueDescriptor));
    CHECK_EQ(sim.mmio_read(mmio::kHead), 1u);  // HEAD left on failed command

    // Reset recovers cleanly
    rt.reset_device();
    CHECK(!sim.is_faulted());
    CHECK(!sim.is_busy());
    CHECK_EQ(sim.mmio_read(mmio::kHead), 0u);
    CHECK_EQ(sim.mmio_read(mmio::kTail), 0u);
    CHECK_EQ(sim.mmio_read(mmio::kError), 0u);
}

// -----------------------------------------------------------------------------
// Test 8: All 4 fault categories + reset recovery
// -----------------------------------------------------------------------------
void test_fault_categories_and_reset() {
    Simulator sim;
    HostRuntime rt(sim);

    // --- Category 1: Queue / descriptor faults ---
    // (1a) Unknown opcode
    {
        CommandDescriptor bad{};
        bad.words[0] = 99u;
        rt.submit_raw(bad);
        CHECK(!rt.wait_idle());
        CHECK_EQ(sim.mmio_read(mmio::kError), 1u);
        rt.reset_device();
    }
    // (1b) LAUNCH with block_threads > P * W (4 * 8 = 32)
    {
        const uint32_t entry = load_raw_program(sim, {kInsnRet});
        LaunchParams lp{};
        lp.entry_pc = entry;
        lp.grid_x = 1;
        lp.block_x = 33;
        rt.submit_launch(lp);
        CHECK(!rt.wait_idle());
        CHECK_EQ(sim.mmio_read(mmio::kError), 1u);
        rt.reset_device();
    }
    // (1c) LAUNCH requiring unavailable F feature
    {
        const uint32_t entry = load_raw_program(sim, {kInsnRet});
        LaunchParams lp{};
        lp.entry_pc = entry;
        lp.grid_x = 1;
        lp.block_x = 1;
        lp.req_features = kFeatureF;
        rt.submit_launch(lp);
        CHECK(!rt.wait_idle());
        CHECK_EQ(sim.mmio_read(mmio::kError), 1u);
        rt.reset_device();
    }

    // --- Category 2: Illegal instruction faults ---
    // (2a) ECALL / EBREAK
    for (uint32_t bad_insn : {kInsnEcall, kInsnEbreak,
                              enc_r(0x0B, 1, 0, 0, 0, 0),    // tg.exit with rd != 0
                              enc_i(0x73, 5, 1, 5, 0xCC0)})  // CSRRW write to RO CSR
    {
        const uint32_t entry = load_raw_program(sim, {bad_insn, kInsnRet});
        LaunchParams lp{};
        lp.entry_pc = entry;
        lp.grid_x = 1;
        lp.block_x = 4;
        rt.submit_launch(lp);
        CHECK(!rt.wait_idle());
        CHECK_EQ(sim.mmio_read(mmio::kError), 2u);
        CHECK_EQ(sim.mmio_read(mmio::kFaultPc), entry);
        CHECK_EQ(sim.mmio_read(mmio::kFaultBlock), 0u);
        rt.reset_device();
    }

    // --- Category 3: Address / alignment / protection / guard faults ---
    // (3a) Guard sector access (0xFFFFFFC0)
    {
        const uint32_t entry = load_raw_program(sim, {
            enc_i(0x13, 5, 0, 0, -64),   // addi t0, x0, -64 -> 0xFFFFFFC0
            enc_i(0x03, 6, 2, 5, 0),     // lw t1, 0(t0) -> FAULT
            kInsnRet,
        });
        LaunchParams lp{};
        lp.entry_pc = entry;
        lp.grid_x = 1;
        lp.block_x = 1;
        rt.submit_launch(lp);
        CHECK(!rt.wait_idle());
        CHECK_EQ(sim.mmio_read(mmio::kError), 3u);
        CHECK_EQ(sim.mmio_read(mmio::kFaultPc), entry + 4u);
        rt.reset_device();
    }
    // (3b) Unaligned LW (address = 0x83000002)
    {
        const uint32_t entry = load_raw_program(sim, {
            enc_u(0x37, 5, kArenaBase),  // lui t0, 0x83000
            enc_i(0x03, 6, 2, 5, 2),     // lw t1, 2(t0) -> misaligned FAULT
            kInsnRet,
        });
        LaunchParams lp{};
        lp.entry_pc = entry;
        lp.grid_x = 1;
        lp.block_x = 1;
        rt.submit_launch(lp);
        CHECK(!rt.wait_idle());
        CHECK_EQ(sim.mmio_read(mmio::kError), 3u);
        rt.reset_device();
    }
    // (3c) Write to read-only argument slab (0x81004000)
    {
        const uint32_t entry = load_raw_program(sim, {
            enc_u(0x37, 5, kArgSlabBase), // lui t0, 0x81004
            enc_s(0x23, 2, 5, 0, 0),      // sw x0, 0(t0) -> RO FAULT
            kInsnRet,
        });
        LaunchParams lp{};
        lp.entry_pc = entry;
        lp.grid_x = 1;
        lp.block_x = 1;
        rt.submit_launch(lp);
        CHECK(!rt.wait_idle());
        CHECK_EQ(sim.mmio_read(mmio::kError), 3u);
        rt.reset_device();
    }
    // (3d) Shared SRAM out-of-bounds (shared_bytes = 16, read offset 16)
    {
        const uint32_t entry = load_raw_program(sim, {
            enc_i(0x13, 5, 0, 0, 16),     // addi t0, x0, 16
            enc_r(0x0B, 6, 0, 5, 0, 1),   // tg.ld.s t1, t0, 0 -> OOB FAULT
            kInsnRet,
        });
        LaunchParams lp{};
        lp.entry_pc = entry;
        lp.grid_x = 1;
        lp.block_x = 1;
        lp.shared_bytes = 16;
        rt.submit_launch(lp);
        CHECK(!rt.wait_idle());
        CHECK_EQ(sim.mmio_read(mmio::kError), 3u);
        rt.reset_device();
    }

    // --- Category 4: Collective faults (mismatch, deadlock, non-uniform tg.split b) ---
    // (4a) Two lanes reach tg.bar at different PCs
    {
        // csrr t0, 0xCCC (lane)
        // beq  t0, x0, +8  -> lane 0 jumps to second tg.bar, others hit first tg.bar
        // tg.bar (PC+8)
        // ret    (PC+12)
        // tg.bar (PC+16)
        // ret    (PC+20)
        const uint32_t entry = load_raw_program(sim, {
            enc_i(0x73, 5, 2, 0, 0xCCC),
            enc_b(0, 5, 0, 12),   // if lane==0 jump to +12 (index 4)
            kInsnBar,             // index 2
            kInsnRet,             // index 3
            kInsnBar,             // index 4 (different PC!)
            kInsnRet,             // index 5
        });
        LaunchParams lp{};
        lp.entry_pc = entry;
        lp.grid_x = 1;
        lp.block_x = 4;
        rt.submit_launch(lp);
        CHECK(!rt.wait_idle());
        CHECK_EQ(sim.mmio_read(mmio::kError), 4u);
        rt.reset_device();
    }
    // (4b) Deadlock: lane 0 exits while other lanes park at tg.join
    {
        const uint32_t entry = load_raw_program(sim, {
            enc_i(0x73, 5, 2, 0, 0xCCC),  // csrr t0, lane
            enc_b(0, 5, 0, 12),           // lane 0 -> tg.exit
            kInsnJoin,
            kInsnRet,
            kInsnExit,
        });
        LaunchParams lp{};
        lp.entry_pc = entry;
        lp.grid_x = 1;
        lp.block_x = 4;
        rt.submit_launch(lp);
        CHECK(!rt.wait_idle());
        CHECK_EQ(sim.mmio_read(mmio::kError), 4u);
        rt.reset_device();
    }
    // (4c) Non-uniform target b in tg.split across active mask A
    {
        const uint32_t entry = load_raw_program(sim, {
            enc_i(0x73, 5, 2, 0, 0xCCC),   // t0 = lane (differs across lanes)
            enc_i(0x13, 6, 0, 0, 1),       // t1 = 1
            enc_r(0x0B, 7, 1, 6, 5, 0),    // tg.split t2, t1, t0 -> non-uniform b FAULT
            kInsnRet,
        });
        LaunchParams lp{};
        lp.entry_pc = entry;
        lp.grid_x = 1;
        lp.block_x = 4;
        rt.submit_launch(lp);
        CHECK(!rt.wait_idle());
        CHECK_EQ(sim.mmio_read(mmio::kError), 4u);
        rt.reset_device();
    }

    // Confirm valid kernel still executes cleanly after reset recovery
    {
        const uint32_t entry = load_raw_program(sim, {kInsnRet});
        LaunchParams lp{};
        lp.entry_pc = entry;
        lp.grid_x = 1;
        lp.block_x = 4;
        rt.submit_launch(lp);
        CHECK(rt.wait_idle());
        CHECK_EQ(sim.mmio_read(mmio::kHead), 1u);
        CHECK_EQ(sim.mmio_read(mmio::kError), 0u);
    }
}

}  // namespace

int main() {
    auto run = [](const char *name, auto fn) {
        const int before = g_failures;
        fn();
        if (g_failures == before) {
            std::printf("[PASS] %s\n", name);
        } else {
            std::printf("[FAIL] %s\n", name);
        }
    };

    run("mmio_and_arena", [] { test_mmio_and_arena(); });
    run("vector_add_W8", [] { test_vector_add(8); });
    run("vector_add_W16", [] { test_vector_add(16); });
    run("divergent_branch_shfl_W8", [] { test_divergent_branch_shfl(8); });
    run("divergent_branch_shfl_W16", [] { test_divergent_branch_shfl(16); });
    run("shared_reduction_W8", [] { test_shared_reduction(8); });
    run("shared_reduction_W16", [] { test_shared_reduction(16); });
    run("global_atomics_W8", [] { test_global_atomics(8); });
    run("global_atomics_W16", [] { test_global_atomics(16); });
    run("rv32m_corner_cases", [] { test_rv32m_corner_cases(); });
    run("copy_command", [] { test_copy_command(); });
    run("fault_categories_and_reset", [] { test_fault_categories_and_reset(); });

    if (g_failures != 0) {
        std::fprintf(stderr, "TOTAL FAILURES: %d\n", g_failures);
        return 1;
    }
    std::printf("ALL M1 ISS TESTS PASSED\n");
    return 0;
}
