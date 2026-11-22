#!/usr/bin/env bash
# Principal-architect acceptance gate. Run after integrating subagent modules.
set -euo pipefail
cd "$(dirname "$0")/.."

echo "[acceptance] 1/4 workspace build"
cargo build --workspace

echo "[acceptance] 2/4 workspace tests"
cargo test --workspace

echo "[acceptance] 3/4 C++ native tests"
cmake -S cpp -B target/cpp-acceptance -DA320_BUILD_CPP_TESTS=ON >/dev/null
cmake --build target/cpp-acceptance -j4 >/dev/null
ctest --test-dir target/cpp-acceptance --output-on-failure

echo "[acceptance] 4/4 headless flight scenarios"
for scenario in parked start takeoff cruise; do
  echo "--- scenario: $scenario ---"
  cargo run -q -p a320-sim -- run --scenario "$scenario" --seconds 40 | tail -2
done

echo "[acceptance] 5/5 integrated subsystem scenarios"
for mode in cold powered flight; do
  echo "--- integrated: $mode ---"
  cargo run -q -p a320-sim -- fly --scenario "$mode" --seconds 20 \
    2>/dev/null | grep '# integrated flight: OK'
done
echo "--- integrated: ready (takeoff demo) ---"
cargo run -q -p a320-sim -- fly --scenario ready --seconds 40 \
  --demo-takeoff 2>/dev/null | grep '# integrated flight: OK'

echo "[acceptance] PASS"
