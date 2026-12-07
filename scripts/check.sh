#!/usr/bin/env bash
# Full PDLib local & CI verification script:
#   - cargo fmt, clippy (-D warnings), Rust workspace tests, pdlib-gen --check
#   - release build of libpdlib.so for host (x86_64) & SystemCore ARM64 (aarch64-unknown-linux-gnu)
#   - live execution of Rust, C11, C++20, Java JNI, and Python ctypes smoke tests against real libpdlib.so
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

TARGET_DIR="${CARGO_TARGET_DIR:-$ROOT/target}"
SCRATCH="$TARGET_DIR/smoke"
mkdir -p "$SCRATCH"

echo "=== 1. Rust fmt, clippy, workspace tests, pdlib-gen --check ==="
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cargo run -p pdlib-gen -- --check
cargo run -p pdlib --example quickstart

echo "=== 2. Build release libpdlib.so (host) ==="
cargo build --release -p pdlib-ffi
HOST_SO="$TARGET_DIR/release/libpdlib.so"
ls -lh "$HOST_SO"
stat -c "host libpdlib.so bytes: %s" "$HOST_SO"

echo "=== 3. C11 smoke test ==="
gcc -std=c11 -Wall -Wextra -Werror \
    -I"$ROOT/bindings/c/include" \
    "$ROOT/examples/c/smoke.c" \
    -L"$TARGET_DIR/release" -Wl,-rpath,"$TARGET_DIR/release" -lpdlib -lm \
    -o "$SCRATCH/c_smoke"
"$SCRATCH/c_smoke"

echo "=== 4. C++20 smoke test ==="
g++ -std=c++20 -Wall -Wextra -Werror \
    -I"$ROOT/bindings/cpp/include" -I"$ROOT/bindings/c/include" \
    "$ROOT/examples/cpp/smoke.cpp" \
    -L"$TARGET_DIR/release" -Wl,-rpath,"$TARGET_DIR/release" -lpdlib -lm \
    -o "$SCRATCH/cpp_smoke"
"$SCRATCH/cpp_smoke"

echo "=== 5. Python ctypes smoke test ==="
PYTHONPATH="$ROOT/bindings/python" PDLIB_LIB_PATH="$HOST_SO" \
    python3 "$ROOT/examples/python/smoke.py"

echo "=== 6. Java JNI smoke test ==="
if command -v javac >/dev/null 2>&1 && command -v java >/dev/null 2>&1; then
    JAVA_OUT="$SCRATCH/java-classes"
    rm -rf "$JAVA_OUT" && mkdir -p "$JAVA_OUT"
    javac -d "$JAVA_OUT" \
        $(find "$ROOT/bindings/java/pdlib-core/src/main/java" -name '*.java') \
        "$ROOT/examples/java/SmokeTest.java"
    java -Dpdlib.library.path="$HOST_SO" -cp "$JAVA_OUT" SmokeTest
else
    echo "SKIP: javac/java not installed"
fi

echo "=== 7. Cross-compile release libpdlib.so for SystemCore ARM64 (aarch64-unknown-linux-gnu) ==="
export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER="$ROOT/scripts/aarch64-linker.sh"
cargo build --release -p pdlib-ffi --target aarch64-unknown-linux-gnu
ARM64_SO="$TARGET_DIR/aarch64-unknown-linux-gnu/release/libpdlib.so"
ls -lh "$ARM64_SO"
stat -c "aarch64 libpdlib.so bytes: %s" "$ARM64_SO"
file "$ARM64_SO"

echo "=== ALL CHECKS PASSED ==="
