#!/usr/bin/env bash
# Portable aarch64-unknown-linux-gnu linker wrapper:
# Uses `aarch64-linux-gnu-gcc` when it has a glibc sysroot (Ubuntu/Debian/CI),
# and falls back to `zig cc -target aarch64-linux-gnu.2.28` on hosts whose
# cross-gcc lacks user-space glibc (e.g. Fedora).
set -euo pipefail

if command -v aarch64-linux-gnu-gcc >/dev/null 2>&1; then
    crti="$(aarch64-linux-gnu-gcc -print-file-name=crti.o 2>/dev/null || true)"
    if [ -n "$crti" ] && [ "$crti" != "crti.o" ] && [ -e "$crti" ]; then
        exec aarch64-linux-gnu-gcc "$@"
    fi
fi

if command -v zig >/dev/null 2>&1; then
    export ZIG_LOCAL_CACHE_DIR="${CARGO_TARGET_DIR:-/tmp}/zig-cache"
    export ZIG_GLOBAL_CACHE_DIR="${CARGO_TARGET_DIR:-/tmp}/zig-global-cache"
    args=()
    for arg in "$@"; do
        case "$arg" in
            -Wl,--fix-cortex-a53-843419|-fuse-ld=*|-B*gcc-ld) continue ;;
            *) args+=("$arg") ;;
        esac
    done
    exec zig cc -target aarch64-linux-gnu.2.28 "${args[@]}"
fi

echo "aarch64-linker.sh: need either aarch64-linux-gnu-gcc (with glibc sysroot) or zig" >&2
exit 1
