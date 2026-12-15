#!/usr/bin/env bash
# End-to-end toolchain verification gate (docs/architecture.md Section 5):
#   1. Ensure user-space EDA & LLD tools are installed and activated
#   2. Verify pinned tool versions and uv CPU PyTorch environment
#   3. Build & disassemble freestanding RV32IMF+Zicsr+SIMT custom-word ELF (-O0 & -O2)
#   4. Run 3-tool SystemVerilog DUT checks:
#        - Verilator 5.020 --lint-only + C++ simulation
#        - Icarus Verilog 12 -g2012 elaboration + vvp simulation
#        - Yosys 0.33 read_verilog -sv + synth -top smoke_alu
#      (rejecting unimplemented constructs / unexpected warnings)

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

echo "=== [toolchain 1/5] Setup & activate user-space toolchain ==="
./scripts/setup_tools.sh
# shellcheck source=scripts/env.sh
source "$ROOT_DIR/scripts/env.sh"

for cmd in clang ld.lld-18 llvm-objdump-18 llvm-readelf-18 verilator iverilog vvp yosys uv; do
    if ! command -v "$cmd" >/dev/null 2>&1; then
        echo "ERROR: required command '$cmd' not found on PATH" >&2
        exit 1
    fi
done

verilator --version
(iverilog -V 2>/dev/null | head -n 1) || true
yosys -V
(clang --version | head -n 1) || true
ld.lld-18 --version
(llvm-objdump-18 --version | head -n 2) || true

echo "=== [toolchain 2/5] Verify uv Python venv + CPU PyTorch ==="
uv sync --frozen
uv run pytest -q tests/test_env.py

echo "=== [toolchain 3/5] Freestanding RV32IMF+Zicsr+SIMT custom-word ELF smoke ==="
make -C "$ROOT_DIR/sw/smoke" clean check

echo "=== [toolchain 4/5] 3-tool SystemVerilog DUT smoke (Verilator / Icarus / Yosys) ==="
RTL_BUILD="$ROOT_DIR/build/rtl_smoke"
rm -rf "$RTL_BUILD"
mkdir -p "$RTL_BUILD"

# Verilator lint (W=8 and W=16)
verilator --lint-only -Wall --top-module smoke_alu "$ROOT_DIR/rtl/smoke_alu.sv"
verilator --lint-only -Wall --top-module smoke_alu -GW=16 "$ROOT_DIR/rtl/smoke_alu.sv"

# Verilator C++ build & simulation
verilator --cc --exe --build -j 0 -Wall \
    --Mdir "$RTL_BUILD/verilator" \
    --top-module smoke_alu \
    "$ROOT_DIR/rtl/smoke_alu.sv" \
    "$ROOT_DIR/tb/smoke_alu_tb.cpp" \
    -o Vsmoke_alu >/dev/null
"$RTL_BUILD/verilator/Vsmoke_alu"

# Icarus elaboration check (DUT only for W=8 and W=16)
# Note per docs/architecture.md Section 5: Icarus "constant selects in always_*
# processes ... (all bits will be included)" is conservative and allowed; reject
# any other sorry/error/unimplemented diagnostic.
check_iverilog_log() {
    local log="$1"
    if grep -viE "constant selects in always_\* processes are not currently supported \(all bits will be included\)" "$log" \
        | grep -qiE "sorry|error|unimplemented|syntax"; then
        echo "ERROR: unexpected Icarus diagnostic in $log:" >&2
        cat "$log" >&2
        exit 1
    fi
}

iverilog -g2012 -Wall -s smoke_alu -o "$RTL_BUILD/smoke_alu_w8.vvp" \
    "$ROOT_DIR/rtl/smoke_alu.sv" 2>"$RTL_BUILD/ivl_w8.log"
check_iverilog_log "$RTL_BUILD/ivl_w8.log"

iverilog -g2012 -Wall -Psmoke_alu.W=16 -s smoke_alu -o "$RTL_BUILD/smoke_alu_w16.vvp" \
    "$ROOT_DIR/rtl/smoke_alu.sv" 2>"$RTL_BUILD/ivl_w16.log"
check_iverilog_log "$RTL_BUILD/ivl_w16.log"

# Icarus TB simulation
iverilog -g2012 -Wall -s smoke_alu_tb -o "$RTL_BUILD/smoke_alu_tb.vvp" \
    "$ROOT_DIR/rtl/smoke_alu.sv" "$ROOT_DIR/tb/smoke_alu_tb.sv" 2>"$RTL_BUILD/ivl_tb.log"
check_iverilog_log "$RTL_BUILD/ivl_tb.log"
vvp "$RTL_BUILD/smoke_alu_tb.vvp"

# Yosys synthesis smoke (W=8 and W=16)
yosys -p "read_verilog -sv $ROOT_DIR/rtl/smoke_alu.sv; synth -top smoke_alu; stat" \
    >"$RTL_BUILD/yosys_w8.log" 2>&1
if grep -qiE "warning|error|unimplemented" "$RTL_BUILD/yosys_w8.log"; then
    echo "ERROR: Yosys W=8 reported warning/error:" >&2
    grep -iE "warning|error|unimplemented" "$RTL_BUILD/yosys_w8.log" >&2
    exit 1
fi

yosys -p "read_verilog -sv $ROOT_DIR/rtl/smoke_alu.sv; chparam -set W 16 smoke_alu; synth -top smoke_alu; stat" \
    >"$RTL_BUILD/yosys_w16.log" 2>&1
if grep -qiE "warning|error|unimplemented" "$RTL_BUILD/yosys_w16.log"; then
    echo "ERROR: Yosys W=16 reported warning/error:" >&2
    grep -iE "warning|error|unimplemented" "$RTL_BUILD/yosys_w16.log" >&2
    exit 1
fi
echo "[yosys] smoke_alu W=8 and W=16 synth PASS"

echo "=== [toolchain 5/5] All toolchain verification checks PASSED ==="
