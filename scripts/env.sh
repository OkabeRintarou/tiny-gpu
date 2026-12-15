# Source this file to activate tiny-gpu user-space EDA/LLVM tools and .venv:
#   source scripts/env.sh

_tiny_gpu_env_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export TINY_GPU_ROOT="$_tiny_gpu_env_root"
export TINY_GPU_TOOLS_DIR="${TINY_GPU_TOOLS_DIR:-$HOME/.local/share/tiny-gpu-eda}"

if [[ -d "$TINY_GPU_TOOLS_DIR" ]]; then
    if [[ -d "$TINY_GPU_TOOLS_DIR/usr/share/verilator" ]]; then
        export VERILATOR_ROOT="$TINY_GPU_TOOLS_DIR/usr/share/verilator"
    fi
    _tg_new_path=""
    for _d in \
        "$TINY_GPU_TOOLS_DIR/wrappers" \
        "$TINY_GPU_TOOLS_DIR/usr/bin" \
        "$TINY_GPU_TOOLS_DIR/usr/lib/llvm-18/bin"; do
        if [[ -d "$_d" && ":$PATH:" != *":$_d:"* ]]; then
            _tg_new_path="${_tg_new_path:+$_tg_new_path:}$_d"
        fi
    done
    if [[ -n "$_tg_new_path" ]]; then
        export PATH="$_tg_new_path:$PATH"
    fi

    _tg_new_ld=""
    for _d in \
        "$TINY_GPU_TOOLS_DIR/usr/lib/x86_64-linux-gnu" \
        "$TINY_GPU_TOOLS_DIR/usr/lib/llvm-18/lib" \
        "$TINY_GPU_TOOLS_DIR/usr/lib"; do
        if [[ -d "$_d" && ":${LD_LIBRARY_PATH:-}:" != *":$_d:"* ]]; then
            _tg_new_ld="${_tg_new_ld:+$_tg_new_ld:}$_d"
        fi
    done
    if [[ -n "$_tg_new_ld" ]]; then
        export LD_LIBRARY_PATH="${_tg_new_ld}${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    fi
    unset _tg_new_path _tg_new_ld _d
fi

if [[ -d "$TINY_GPU_ROOT/.venv/bin" && ":$PATH:" != *":$TINY_GPU_ROOT/.venv/bin:"* ]]; then
    export PATH="$TINY_GPU_ROOT/.venv/bin:$PATH"
fi

unset _tiny_gpu_env_root
