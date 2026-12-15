#!/usr/bin/env bash
# End-to-end 1-core integer RTL verification:
#   1. 3-tool IEEE 1800-2012 subset checks on tiny_gpu_top (W=8 and W=16):
#        - Verilator 5.020 --lint-only -Wall
#        - Icarus Verilog 12 -g2012 -Wall elaboration
#        - Yosys 0.33 read_verilog -sv; synth -top tiny_gpu_top (zero warnings/errors)
#   2. Build freestanding RV32IM_Zicsr kernels & C++ ISS library
#   3. Build & run Verilator C++ lockstep co-simulation + fault/stall suite (W=8 and W=16)

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

echo "=== [RTL 1/5] Activate toolchain & build kernels + ISS library ==="
./scripts/setup_tools.sh
# shellcheck source=scripts/env.sh
source "$ROOT_DIR/scripts/env.sh"

make -C "$ROOT_DIR/sw/kernels" all >/dev/null
cmake -S "$ROOT_DIR" -B "$ROOT_DIR/build/cmake" -DCMAKE_BUILD_TYPE=Release >/dev/null
cmake --build "$ROOT_DIR/build/cmake" -j --target tinygpu_sim >/dev/null

RTL_SRCS=(
    "$ROOT_DIR/rtl/tg_int_alu.sv"
    "$ROOT_DIR/rtl/tg_int_div.sv"
    "$ROOT_DIR/rtl/tg_decoder.sv"
    "$ROOT_DIR/rtl/tg_addr_check.sv"
    "$ROOT_DIR/rtl/tg_csr_read.sv"
    "$ROOT_DIR/rtl/tg_warp_sched.sv"
    "$ROOT_DIR/rtl/tg_desc_check.sv"
    "$ROOT_DIR/rtl/tg_regfile.sv"
    "$ROOT_DIR/rtl/tg_shared_sram.sv"
    "$ROOT_DIR/rtl/tiny_gpu_top.sv"
)

RTL_BUILD="$ROOT_DIR/build/rtl_verify"
rm -rf "$RTL_BUILD"
mkdir -p "$RTL_BUILD"

echo "=== [RTL 2/5] 3-tool SV checks (Verilator / Icarus / Yosys) ==="
# Verilator --lint-only -Wall for W=8 and W=16
verilator --lint-only -Wall --top-module tiny_gpu_top -GW=8 "${RTL_SRCS[@]}"
verilator --lint-only -Wall --top-module tiny_gpu_top -GW=16 "${RTL_SRCS[@]}"
echo "[verilator] tiny_gpu_top W=8 and W=16 lint PASS"

# Icarus -g2012 -Wall elaboration for W=8 and W=16
check_iverilog_log() {
    local log="$1"
    if grep -viE "constant selects in always_\* processes are not currently supported \(all bits will be included\)" "$log" \
        | grep -qiE "sorry|error|unimplemented|syntax|warning"; then
        echo "ERROR: unexpected Icarus diagnostic in $log:" >&2
        cat "$log" >&2
        exit 1
    fi
}

iverilog -g2012 -Wall -Ptiny_gpu_top.W=8 -s tiny_gpu_top \
    -o "$RTL_BUILD/tiny_gpu_top_w8.vvp" "${RTL_SRCS[@]}" 2>"$RTL_BUILD/ivl_w8.log"
check_iverilog_log "$RTL_BUILD/ivl_w8.log"

iverilog -g2012 -Wall -Ptiny_gpu_top.W=16 -s tiny_gpu_top \
    -o "$RTL_BUILD/tiny_gpu_top_w16.vvp" "${RTL_SRCS[@]}" 2>"$RTL_BUILD/ivl_w16.log"
check_iverilog_log "$RTL_BUILD/ivl_w16.log"
echo "[icarus] tiny_gpu_top W=8 and W=16 elaboration PASS"

# Yosys read_verilog -sv:
#   - Full default-config (32 KiB SRAM) elaboration + proc + check for W=8 and W=16
#   - Full gate-level synth -top tiny_gpu_top (with compact 256B SRAM to avoid
#     lowering 32 KiB SRAM into 262k discrete flip-flops in generic memory_map)
check_yosys_log() {
    local log="$1"
    if grep -qiE "^warning:|^error:|unimplemented" "$log"; then
        echo "ERROR: Yosys reported warning/error in $log:" >&2
        grep -iE "^warning:|^error:|unimplemented" "$log" >&2
        exit 1
    fi
}

yosys -p "read_verilog -sv ${RTL_SRCS[*]}; hierarchy -check -top tiny_gpu_top; proc; check -assert" \
    >"$RTL_BUILD/yosys_elab_w8.log" 2>&1
check_yosys_log "$RTL_BUILD/yosys_elab_w8.log"

yosys -p "read_verilog -sv ${RTL_SRCS[*]}; chparam -set W 16 tiny_gpu_top; hierarchy -check -top tiny_gpu_top; proc; check -assert" \
    >"$RTL_BUILD/yosys_elab_w16.log" 2>&1
check_yosys_log "$RTL_BUILD/yosys_elab_w16.log"

yosys -p "read_verilog -sv ${RTL_SRCS[*]}; chparam -set SHARED_CAPACITY 256 tiny_gpu_top; synth -top tiny_gpu_top; stat" \
    >"$RTL_BUILD/yosys_synth_w8.log" 2>&1
check_yosys_log "$RTL_BUILD/yosys_synth_w8.log"
echo "[yosys] tiny_gpu_top W=8/W=16 elaboration + W=8 gate-level synth PASS"

echo "=== [RTL 3/5] Verilator lockstep co-sim + fault/stall suite (P=4, W=8) ==="
mkdir -p "$RTL_BUILD/sim_w8"
verilator --cc --exe --build -j 0 -Wall \
    --Mdir "$RTL_BUILD/sim_w8" \
    --top-module tiny_gpu_top \
    -GW=8 \
    -CFLAGS "-std=c++20 -O2 -Wall -Wextra -I$ROOT_DIR/sim/include -DTG_W=8 -DTINYGPU_KERNEL_DIR=\\\"$ROOT_DIR/build/kernels\\\"" \
    -LDFLAGS "$ROOT_DIR/build/cmake/libtinygpu_sim.a" \
    "${RTL_SRCS[@]}" \
    "$ROOT_DIR/tb/tiny_gpu_lockstep_tb.cpp" \
    -o Vtiny_gpu_lockstep_w8 >/dev/null
"$RTL_BUILD/sim_w8/Vtiny_gpu_lockstep_w8"

echo "=== [RTL 4/5] Verilator lockstep co-sim + fault/stall suite (P=4, W=16) ==="
mkdir -p "$RTL_BUILD/sim_w16"
verilator --cc --exe --build -j 0 -Wall \
    --Mdir "$RTL_BUILD/sim_w16" \
    --top-module tiny_gpu_top \
    -GP=4 -GW=16 \
    -CFLAGS "-std=c++20 -O2 -Wall -Wextra -I$ROOT_DIR/sim/include -DTG_P=4 -DTG_W=16 -DTINYGPU_KERNEL_DIR=\\\"$ROOT_DIR/build/kernels\\\"" \
    -LDFLAGS "$ROOT_DIR/build/cmake/libtinygpu_sim.a" \
    "${RTL_SRCS[@]}" \
    "$ROOT_DIR/tb/tiny_gpu_lockstep_tb.cpp" \
    -o Vtiny_gpu_lockstep_w16 >/dev/null
"$RTL_BUILD/sim_w16/Vtiny_gpu_lockstep_w16"

echo "=== [RTL 5/5] Verilator lockstep co-sim + full-block capacity (P=16, W=8, N=128) ==="
mkdir -p "$RTL_BUILD/sim_p16_w8"
verilator --cc --exe --build -j 0 -Wall \
    --Mdir "$RTL_BUILD/sim_p16_w8" \
    --top-module tiny_gpu_top \
    -GP=16 -GW=8 \
    -CFLAGS "-std=c++20 -O2 -Wall -Wextra -I$ROOT_DIR/sim/include -DTG_P=16 -DTG_W=8 -DTINYGPU_KERNEL_DIR=\\\"$ROOT_DIR/build/kernels\\\"" \
    -LDFLAGS "$ROOT_DIR/build/cmake/libtinygpu_sim.a" \
    "${RTL_SRCS[@]}" \
    "$ROOT_DIR/tb/tiny_gpu_lockstep_tb.cpp" \
    -o Vtiny_gpu_lockstep_p16_w8 >/dev/null
"$RTL_BUILD/sim_p16_w8/Vtiny_gpu_lockstep_p16_w8"

echo "=== [RTL] All RTL 3-tool + lockstep + fault/stall checks PASSED ==="
