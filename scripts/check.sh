#!/usr/bin/env bash
# Full PDLib local & CI verification script:
#   - cargo fmt, clippy (-D warnings), Rust workspace tests, pdlib-gen --check
#   - release build of libpdlib.so for host (x86_64) & SystemCore ARM64 (aarch64-unknown-linux-gnu)
#   - live execution of Rust, C11, C++20, Python ctypes, and Java JNI smoke tests against real libpdlib.so
#   - CMake install + downstream find_package(PDLib REQUIRED) / PDLib::pdlib consumer verification
#   - Java pdlib-core.jar bundled native loader verification (+ Gradle :pdlib-core:jar :pdlib-wpilib:jar when gradle is present)
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

TARGET_DIR="${CARGO_TARGET_DIR:-$ROOT/target}"
SCRATCH="$TARGET_DIR/smoke"
mkdir -p "$SCRATCH"

echo "=== 1. Rust fmt, clippy, unused-crate-dependencies, workspace tests, pdlib-gen --check ==="
cargo fmt --all -- --check
RUSTFLAGS="${RUSTFLAGS:-} -D unused-crate-dependencies" cargo check --workspace --lib --bins
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cargo run -p pdlib-gen -- --check
cargo run -p pdlib --example quickstart
cargo run -p pdlib --example sim_camera
cargo run -p pdlib --example apriltag_and_localization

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

echo "=== 4. C++20 smoke test & CMake PDLib::pdlib package test ==="
g++ -std=c++20 -Wall -Wextra -Werror \
    -I"$ROOT/bindings/cpp/include" -I"$ROOT/bindings/c/include" \
    "$ROOT/examples/cpp/smoke.cpp" \
    -L"$TARGET_DIR/release" -Wl,-rpath,"$TARGET_DIR/release" -lpdlib -lm \
    -o "$SCRATCH/cpp_smoke"
"$SCRATCH/cpp_smoke"

for cpp_ex in \
    "$ROOT/examples/frc/cpp/custom_pipeline_and_ml_example.cpp" \
    "$ROOT/examples/frc/cpp/imu_led_and_sensors_example.cpp" \
    "$ROOT/examples/frc/cpp/offline_unit_test_example.cpp"; do
    out_bin="$SCRATCH/$(basename "${cpp_ex%.cpp}")"
    g++ -std=c++20 -Wall -Wextra -Werror \
        -I"$ROOT/bindings/cpp/include" -I"$ROOT/bindings/c/include" \
        "$cpp_ex" \
        -L"$TARGET_DIR/release" -Wl,-rpath,"$TARGET_DIR/release" -lpdlib -lm \
        -o "$out_bin"
    if [[ "$(basename "$out_bin")" == "offline_unit_test_example" ]]; then
        "$out_bin"
    fi
done

if command -v cmake >/dev/null 2>&1; then
    CMAKE_BUILD="$SCRATCH/cmake-pkg-build"
    CMAKE_PREFIX="$SCRATCH/cmake-pkg-install"
    CMAKE_CONSUMER_SRC="$SCRATCH/cmake-consumer-src"
    CMAKE_CONSUMER_BUILD="$SCRATCH/cmake-consumer-build"
    rm -rf "$CMAKE_BUILD" "$CMAKE_PREFIX" "$CMAKE_CONSUMER_SRC" "$CMAKE_CONSUMER_BUILD"
    mkdir -p "$CMAKE_CONSUMER_SRC"

    cmake -S "$ROOT/bindings/cpp" -B "$CMAKE_BUILD" \
        -DCMAKE_INSTALL_PREFIX="$CMAKE_PREFIX" \
        -DPDLIB_LIB_DIR="$TARGET_DIR/release"
    cmake --install "$CMAKE_BUILD"

    cat > "$CMAKE_CONSUMER_SRC/CMakeLists.txt" <<'EOF'
cmake_minimum_required(VERSION 3.20)
project(pdlib_consumer LANGUAGES CXX)
find_package(PDLib REQUIRED)
add_executable(consumer_smoke "${SMOKE_CPP}")
target_link_libraries(consumer_smoke PRIVATE PDLib::pdlib)
EOF
    cmake -S "$CMAKE_CONSUMER_SRC" -B "$CMAKE_CONSUMER_BUILD" \
        -DCMAKE_PREFIX_PATH="$CMAKE_PREFIX" \
        -DSMOKE_CPP="$ROOT/examples/cpp/smoke.cpp" \
        -DCMAKE_BUILD_RPATH="$TARGET_DIR/release"
    cmake --build "$CMAKE_CONSUMER_BUILD"
    "$CMAKE_CONSUMER_BUILD/consumer_smoke"
fi

echo "=== 5. Python ctypes smoke test + FRC example syntax check ==="
PYTHONPATH="$ROOT/bindings/python" PDLIB_LIB_PATH="$HOST_SO" \
    python3 "$ROOT/examples/python/smoke.py"
PYTHONPATH="$ROOT/bindings/python" PDLIB_LIB_PATH="$HOST_SO" \
    python3 "$ROOT/examples/frc/python/offline_unit_test_example.py"
for py_ex in "$ROOT"/examples/frc/python/*.py; do
    python3 -m py_compile "$py_ex"
done

echo "=== 6. Java JNI smoke test + bundled pdlib-core.jar native loader test ==="
if command -v javac >/dev/null 2>&1 && command -v java >/dev/null 2>&1; then
    JAVA_CORE="$SCRATCH/java-core"
    JAVA_SMOKE="$SCRATCH/java-smoke"
    rm -rf "$JAVA_CORE" "$JAVA_SMOKE" && mkdir -p "$JAVA_CORE/native/linuxx86-64" "$JAVA_SMOKE"
    javac --release 17 -d "$JAVA_CORE" \
        $(find "$ROOT/bindings/java/pdlib-core/src/main/java" -name '*.java')
    cp "$HOST_SO" "$JAVA_CORE/native/linuxx86-64/libpdlib.so"
    jar cf "$SCRATCH/pdlib-core-bundled.jar" -C "$JAVA_CORE" .
    javac --release 17 -cp "$SCRATCH/pdlib-core-bundled.jar" -d "$JAVA_SMOKE" \
        "$ROOT/examples/java/SmokeTest.java"
    # Run WITHOUT -Dpdlib.library.path or -Djava.library.path to verify bundled JAR native extraction!
    java -cp "$SCRATCH/pdlib-core-bundled.jar:$JAVA_SMOKE" SmokeTest

    JAVA_FRC_CORE="$SCRATCH/java-frc-core"
    rm -rf "$JAVA_FRC_CORE" && mkdir -p "$JAVA_FRC_CORE"
    javac --release 17 -cp "$SCRATCH/pdlib-core-bundled.jar" -d "$JAVA_FRC_CORE" \
        "$ROOT/examples/frc/java/CustomPipelineAndMlExample.java" \
        "$ROOT/examples/frc/java/ImuLedAndSensorsExample.java" \
        "$ROOT/examples/frc/java/OfflineUnitTestExample.java"
    java -cp "$SCRATCH/pdlib-core-bundled.jar:$JAVA_FRC_CORE" frc.robot.OfflineUnitTestExample

    if command -v gradle >/dev/null 2>&1; then
        echo "=== 6b. Gradle :pdlib-core:jar + :pdlib-wpilib:jar (against WPILib wpimath-java) ==="
        gradle --no-daemon -p "$ROOT/bindings/java" :pdlib-core:jar :pdlib-wpilib:jar
        ls -lh "$ROOT/bindings/java/pdlib-core/build/libs/pdlib-core.jar" \
               "$ROOT/bindings/java/pdlib-wpilib/build/libs/pdlib-wpilib.jar"
    fi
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
