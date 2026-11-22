#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
echo "[test] Rust workspace tests"
cargo test --workspace
echo "[test] C++ native tests"
cmake -S cpp -B target/cpp-tests -DA320_BUILD_CPP_TESTS=ON >/dev/null
cmake --build target/cpp-tests -j4 >/dev/null
ctest --test-dir target/cpp-tests --output-on-failure
