#!/usr/bin/env bash
# End-to-end Milestone M1 Part A (C++ Functional ISS + Runtime + M1 C Kernels) verification.

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

echo "=== [M1-ISS 1/3] Activate toolchain & build M1 freestanding RV32IM_Zicsr kernels ==="
./scripts/setup_tools.sh
# shellcheck source=scripts/env.sh
source "$ROOT_DIR/scripts/env.sh"

make -C "$ROOT_DIR/sw/kernels/m1" clean check

echo "=== [M1-ISS 2/3] Configure & build C++ ISS + runtime + tests (-std=c++20 -Wall -Wextra -Werror) ==="
cmake -S "$ROOT_DIR" -B "$ROOT_DIR/build/cmake" -DCMAKE_BUILD_TYPE=Release
cmake --build "$ROOT_DIR/build/cmake" -j

echo "=== [M1-ISS 3/3] Run M1 ISS CTest suite ==="
ctest --test-dir "$ROOT_DIR/build/cmake" --output-on-failure

echo "=== [M1-ISS] All M1 Part A ISS checks PASSED ==="
