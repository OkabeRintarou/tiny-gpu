#!/usr/bin/env bash
# End-to-end functional ISS, runtime, and device kernel verification.

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

echo "=== [ISS 1/3] Activate toolchain & build freestanding RV32IM_Zicsr kernels ==="
./scripts/setup_tools.sh
# shellcheck source=scripts/env.sh
source "$ROOT_DIR/scripts/env.sh"

make -C "$ROOT_DIR/sw/kernels" clean check

echo "=== [ISS 2/3] Configure & build C++ ISS + runtime + tests (-std=c++20 -Wall -Wextra -Werror) ==="
cmake -S "$ROOT_DIR" -B "$ROOT_DIR/build/cmake" -DCMAKE_BUILD_TYPE=Release
cmake --build "$ROOT_DIR/build/cmake" -j

echo "=== [ISS 3/3] Run ISS CTest suite ==="
ctest --test-dir "$ROOT_DIR/build/cmake" --output-on-failure

echo "=== [ISS] All ISS verification checks PASSED ==="
