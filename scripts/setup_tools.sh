#!/usr/bin/env bash
# Idempotent user-space setup for tiny-gpu M0 EDA and LLVM linker tools.
# Downloads Ubuntu packages with apt-get download and extracts them into
# $TINY_GPU_TOOLS_DIR (default: ~/.local/share/tiny-gpu-eda) without sudo.

set -euo pipefail

TOOLS_DIR="${TINY_GPU_TOOLS_DIR:-$HOME/.local/share/tiny-gpu-eda}"
STAMP_FILE="$TOOLS_DIR/.installed-m0-v1"
PACKAGES=(
    verilator
    iverilog
    yosys
    yosys-abc
    lld-18
)

if [[ -f "$STAMP_FILE" ]]; then
    echo "[setup_tools] Tools already installed in $TOOLS_DIR (stamp found)."
    exit 0
fi

mkdir -p "$TOOLS_DIR"
TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT

echo "[setup_tools] Downloading packages into temporary cache..."
(
    cd "$TMP_DIR"
    apt-get download "${PACKAGES[@]}"
)

echo "[setup_tools] Extracting packages into $TOOLS_DIR..."
for deb in "$TMP_DIR"/*.deb; do
    dpkg-deb -x "$deb" "$TOOLS_DIR"
done

# Create wrapper directory for tools that hardcode /usr paths when extracted
# to a non-root prefix (e.g. iverilog -> /usr/lib/x86_64-linux-gnu/ivl,
# verilator -> VERILATOR_ROOT, yosys -> share/yosys).
WRAP_DIR="$TOOLS_DIR/wrappers"
mkdir -p "$WRAP_DIR"

# Find iverilog's ivl library directory (multiarch or /usr/lib/ivl)
IVL_DIR=""
for cand in \
    "$TOOLS_DIR/usr/lib/x86_64-linux-gnu/ivl" \
    "$TOOLS_DIR/usr/lib/ivl"; do
    if [[ -d "$cand" ]]; then
        IVL_DIR="$cand"
        break
    fi
done
if [[ -z "$IVL_DIR" ]]; then
    IVL_DIR="$(find "$TOOLS_DIR/usr/lib" -maxdepth 3 -type d -name ivl | head -n 1 || true)"
fi
if [[ -z "$IVL_DIR" ]]; then
    echo "[setup_tools] ERROR: could not locate ivl library directory under $TOOLS_DIR" >&2
    exit 1
fi

# Wrapper for iverilog: pass -B <ivl_dir> unless caller explicitly passed -B
cat > "$WRAP_DIR/iverilog" <<EOF
#!/usr/bin/env bash
set -euo pipefail
has_B=0
for arg in "\$@"; do
    if [[ "\$arg" == "-B" || "\$arg" == -B* ]]; then
        has_B=1
        break
    fi
done
if [[ "\$has_B" -eq 1 ]]; then
    exec "$TOOLS_DIR/usr/bin/iverilog" "\$@"
else
    exec "$TOOLS_DIR/usr/bin/iverilog" -B "$IVL_DIR" "\$@"
fi
EOF
chmod +x "$WRAP_DIR/iverilog"

# Wrapper for vvp: pass -M <ivl_dir> unless caller explicitly passed -M
cat > "$WRAP_DIR/vvp" <<EOF
#!/usr/bin/env bash
set -euo pipefail
has_M=0
for arg in "\$@"; do
    if [[ "\$arg" == "-M" || "\$arg" == -M* ]]; then
        has_M=1
        break
    fi
done
if [[ "\$has_M" -eq 1 ]]; then
    exec "$TOOLS_DIR/usr/bin/vvp" "\$@"
else
    exec "$TOOLS_DIR/usr/bin/vvp" -M "$IVL_DIR" "\$@"
fi
EOF
chmod +x "$WRAP_DIR/vvp"

# Wrapper for verilator: ensure VERILATOR_ROOT points into extracted tree
VERILATOR_ROOT_DIR="$TOOLS_DIR/usr/share/verilator"
if [[ ! -d "$VERILATOR_ROOT_DIR" ]]; then
    echo "[setup_tools] ERROR: missing $VERILATOR_ROOT_DIR" >&2
    exit 1
fi
# Ensure bin/verilator_bin exists inside VERILATOR_ROOT or is reachable
mkdir -p "$VERILATOR_ROOT_DIR/bin"
for vb in verilator_bin verilator_bin_dbg verilator_coverage_bin_dbg; do
    if [[ -x "$TOOLS_DIR/usr/bin/$vb" && ! -e "$VERILATOR_ROOT_DIR/bin/$vb" ]]; then
        ln -sf "$TOOLS_DIR/usr/bin/$vb" "$VERILATOR_ROOT_DIR/bin/$vb"
    fi
done

cat > "$WRAP_DIR/verilator" <<EOF
#!/usr/bin/env bash
set -euo pipefail
export VERILATOR_ROOT="$VERILATOR_ROOT_DIR"
export PATH="$TOOLS_DIR/usr/bin:\$PATH"
exec "$TOOLS_DIR/usr/bin/verilator" "\$@"
EOF
chmod +x "$WRAP_DIR/verilator"

# Wrapper for yosys: ensure yosys-abc is on PATH and datdir is resolved
YOSYS_SHARE="$TOOLS_DIR/usr/share/yosys"
cat > "$WRAP_DIR/yosys" <<EOF
#!/usr/bin/env bash
set -euo pipefail
export PATH="$TOOLS_DIR/usr/bin:\$PATH"
exec "$TOOLS_DIR/usr/bin/yosys" "\$@"
EOF
chmod +x "$WRAP_DIR/yosys"

# Convenience symlinks for unversioned LLVM tools if absent from system PATH
if [[ -x "$TOOLS_DIR/usr/bin/ld.lld-18" ]]; then
    ln -sf "$TOOLS_DIR/usr/bin/ld.lld-18" "$WRAP_DIR/ld.lld-18"
    ln -sf "$TOOLS_DIR/usr/bin/ld.lld-18" "$WRAP_DIR/ld.lld"
fi
if command -v llvm-objdump-18 >/dev/null 2>&1; then
    ln -sf "$(command -v llvm-objdump-18)" "$WRAP_DIR/llvm-objdump"
fi
if command -v llvm-readelf-18 >/dev/null 2>&1; then
    ln -sf "$(command -v llvm-readelf-18)" "$WRAP_DIR/llvm-readelf"
fi

# Record installed package metadata in stamp file
{
    echo "installed_at=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
    for deb in "$TMP_DIR"/*.deb; do
        basename "$deb"
    done
} > "$STAMP_FILE"

echo "[setup_tools] Done. Source scripts/env.sh to activate tools."
