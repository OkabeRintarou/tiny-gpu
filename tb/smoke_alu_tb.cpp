#include "Vsmoke_alu.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>

namespace {

constexpr int kW = 8;

uint32_t ref_alu(uint8_t op, uint32_t a, uint32_t b) {
    uint32_t shamt = b & 31U;
    switch (op & 7U) {
        case 0: return a + b;
        case 1: return a - b;
        case 2: return a & b;
        case 3: return a | b;
        case 4: return a ^ b;
        case 5: return a << shamt;
        case 6: return a >> shamt;
        case 7: return static_cast<uint32_t>(static_cast<int32_t>(a) >> shamt);
        default: return 0U;
    }
}

void tick(Vsmoke_alu *dut) {
    dut->clk = 0;
    dut->eval();
    dut->clk = 1;
    dut->eval();
}

}  // namespace

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    auto *dut = new Vsmoke_alu;

    // Reset
    dut->clk = 0;
    dut->rst_n = 0;
    dut->valid_i = 0;
    dut->mask_i = 0;
    dut->op_i = 0;
    for (int i = 0; i < kW; ++i) {
        dut->src_a_i[i] = 0;
        dut->src_b_i[i] = 0;
    }
    tick(dut);
    tick(dut);

    if (dut->valid_o != 0 || dut->mask_o != 0) {
        std::fprintf(stderr, "FAIL: reset outputs not zero\n");
        delete dut;
        return 1;
    }

    dut->rst_n = 1;

    uint32_t rng = 0x13579BDFu;
    auto next_u32 = [&]() -> uint32_t {
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        return rng;
    };

    int checks = 0;
    for (uint8_t op = 0; op < 8; ++op) {
        for (int trial = 0; trial < 8; ++trial) {
            uint8_t mask = static_cast<uint8_t>(next_u32() & 0xFFu);
            if (trial == 0) mask = 0xFFu;
            if (trial == 1) mask = 0x00u;

            uint32_t a[kW];
            uint32_t b[kW];
            for (int lane = 0; lane < kW; ++lane) {
                a[lane] = next_u32();
                b[lane] = next_u32();
                if (trial == 0 && lane == 0) {
                    a[lane] = 0x80000005u;  // test signed shift & overflow
                    b[lane] = 3U;
                }
                dut->src_a_i[lane] = a[lane];
                dut->src_b_i[lane] = b[lane];
            }

            dut->valid_i = 1;
            dut->mask_i = mask;
            dut->op_i = op;
            tick(dut);

            if (dut->valid_o != 1 || dut->mask_o != mask) {
                std::fprintf(stderr, "FAIL: control mismatch op=%u trial=%d\n", op, trial);
                delete dut;
                return 1;
            }
            for (int lane = 0; lane < kW; ++lane) {
                uint32_t expected = ((mask >> lane) & 1U) ? ref_alu(op, a[lane], b[lane]) : 0U;
                uint32_t got = dut->res_o[lane];
                if (got != expected) {
                    std::fprintf(
                        stderr,
                        "FAIL: op=%u trial=%d lane=%d a=0x%08x b=0x%08x expected=0x%08x got=0x%08x\n",
                        op, trial, lane, a[lane], b[lane], expected, got);
                    delete dut;
                    return 1;
                }
                ++checks;
            }
        }
    }

    // Idle cycle check: valid_o drops while res_o/mask_o hold previous value
    uint8_t prev_mask = dut->mask_o;
    uint32_t prev_lane0 = dut->res_o[0];
    dut->valid_i = 0;
    tick(dut);
    if (dut->valid_o != 0 || dut->mask_o != prev_mask || dut->res_o[0] != prev_lane0) {
        std::fprintf(stderr, "FAIL: idle hold mismatch\n");
        delete dut;
        return 1;
    }

    std::printf("[verilator] smoke_alu PASS (%d lane checks)\n", checks);
    delete dut;
    return 0;
}
