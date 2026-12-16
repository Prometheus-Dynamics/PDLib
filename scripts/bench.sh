#!/usr/bin/env bash
# End-to-end PDLib microbenchmark runner:
#   - Rust core (`orion_worker` packet ingest, decode, `Signal<T>`) + C ABI with exact allocation counts
#   - C11 (-O3), C++20 (-O3), Python ctypes, and Java JNI against release `libpdlib.so`
#   - Release `libpdlib.so` binary size report
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

TARGET_DIR="${CARGO_TARGET_DIR:-$ROOT/target}"
BENCH_DIR="$TARGET_DIR/bench"
mkdir -p "$BENCH_DIR"

echo "=== 1. Rust Core + Orion Ingest + C ABI (with CountingAlloc) ==="
cargo test --release -p pdlib-ffi --features bench-alloc --lib run_perf_benchmarks -- --nocapture

echo "=== 2. Build release libpdlib.so (host) ==="
cargo build --release -p pdlib-ffi
HOST_SO="$TARGET_DIR/release/libpdlib.so"
stat -c "host libpdlib.so bytes: %s" "$HOST_SO"

echo "=== 3. C11 -O3 benchmark ==="
gcc -O3 -std=c11 -Wall -Wextra -Werror \
    -I"$ROOT/bindings/c/include" \
    "$ROOT/benches/c_bench.c" \
    -L"$TARGET_DIR/release" -Wl,-rpath,"$TARGET_DIR/release" -lpdlib -lm \
    -o "$BENCH_DIR/c_bench"
"$BENCH_DIR/c_bench"

echo "=== 4. C++20 -O3 benchmark ==="
g++ -O3 -std=c++20 -Wall -Wextra -Werror \
    -I"$ROOT/bindings/cpp/include" -I"$ROOT/bindings/c/include" \
    "$ROOT/benches/cpp_bench.cpp" \
    -L"$TARGET_DIR/release" -Wl,-rpath,"$TARGET_DIR/release" -lpdlib -lm \
    -o "$BENCH_DIR/cpp_bench"
"$BENCH_DIR/cpp_bench"

echo "=== 5. Python ctypes benchmark ==="
PYTHONPATH="$ROOT/bindings/python" PDLIB_LIB_PATH="$HOST_SO" \
    python3 "$ROOT/benches/py_bench.py"

echo "=== 6. Java JNI benchmark ==="
if command -v javac >/dev/null 2>&1 && command -v java >/dev/null 2>&1; then
    JAVA_CORE="$BENCH_DIR/java-core"
    JAVA_BENCH="$BENCH_DIR/java-bench"
    rm -rf "$JAVA_CORE" "$JAVA_BENCH" && mkdir -p "$JAVA_CORE" "$JAVA_BENCH"
    javac --release 17 -d "$JAVA_CORE" \
        $(find "$ROOT/bindings/java/pdlib-core/src/main/java" -name '*.java')
    javac --release 17 -cp "$JAVA_CORE" -d "$JAVA_BENCH" "$ROOT/benches/JniBench.java"
    java --enable-native-access=ALL-UNNAMED \
        -Dpdlib.library.path="$HOST_SO" \
        -cp "$JAVA_CORE:$JAVA_BENCH" JniBench
fi
