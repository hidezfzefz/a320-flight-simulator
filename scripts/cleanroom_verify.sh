#!/usr/bin/env bash
# Cleanroom verification: clone THIS repository at its current HEAD into a
# temporary directory and run the full gate sequence there, with no build
# artifacts or uncommitted working-tree changes carried over. Reports every
# stage result and exits 0 only when all four stages pass.
#
# Stages (in order):
#   1. cargo build --workspace
#   2. cargo test  --workspace
#   3. CTest (cmake configure + build + ctest, as in scripts/acceptance.sh)
#   4. ./scripts/acceptance_phase4.sh (all Phase 4 gates A-L)
#
# Usage: ./scripts/cleanroom_verify.sh
# Logs and the clean checkout are kept in the printed temporary directory so a
# failure can be inspected; nothing in the source repository is modified.

set -uo pipefail

SRC="$(cd "$(dirname "$0")/.." && pwd)" || exit 2
HEAD_SHA="$(git -C "$SRC" rev-parse HEAD)" || exit 2

TMPROOT="${TMPDIR:-/tmp}"
if [[ -d /tmp/opencode ]]; then
    TMPROOT=/tmp/opencode
fi
WORK="$(mktemp -d "$TMPROOT/a320-cleanroom.XXXXXX")" || exit 2
REPO="$WORK/repo"

printf 'Cleanroom verify: source=%s head=%s\n' "$SRC" "$HEAD_SHA"
printf 'Clean checkout: %s\n' "$WORK"

# --no-hardlinks keeps this working when the source .git and the temporary
# directory live on different filesystems (common in CI and sandboxes).
if ! git clone --quiet --local --no-hardlinks "$SRC" "$REPO"; then
    printf 'FAIL clone: could not clone %s\n' "$SRC"
    printf 'Logs: %s\n' "$WORK"
    exit 1
fi
if ! git -C "$REPO" checkout --quiet --detach "$HEAD_SHA"; then
    printf 'FAIL clone: could not check out HEAD %s\n' "$HEAD_SHA"
    printf 'Logs: %s\n' "$WORK"
    exit 1
fi

FAILURES=0
declare -a STAGE_NAMES=() STAGE_RESULTS=()

# Run one stage inside the clean checkout, capturing real output and exit code.
run_stage() {
    local name="$1" label="$2"
    shift 2
    local log="$WORK/${name}.log"
    printf '\n=== %s: %s ===\n' "$name" "$label"
    printf '$ %s\n' "$*"
    ( cd "$REPO" && "$@" ) > "$log" 2>&1
    local rc=$?
    STAGE_NAMES+=("$name")
    if [[ $rc -eq 0 ]]; then
        STAGE_RESULTS+=("PASS")
        printf 'RESULT %s: PASS (exit=0; log=%s)\n' "$name" "$log"
    else
        STAGE_RESULTS+=("FAIL")
        FAILURES=$((FAILURES + 1))
        printf 'RESULT %s: FAIL (exit=%d; log=%s)\n' "$name" "$rc" "$log"
        tail -40 "$log"
    fi
    return 0
}

stage_ctest() {
    cmake -S cpp -B target/cpp-acceptance -DA320_BUILD_CPP_TESTS=ON \
        && cmake --build target/cpp-acceptance -j4 \
        && ctest --test-dir target/cpp-acceptance --output-on-failure
}

run_stage cargo_build "cargo build --workspace" cargo build --workspace
run_stage cargo_test "cargo test --workspace" cargo test --workspace
run_stage ctest "cmake configure/build + ctest" stage_ctest
run_stage acceptance "./scripts/acceptance_phase4.sh (all Phase 4 gates)" ./scripts/acceptance_phase4.sh

printf '\n=== Cleanroom summary ===\n'
for i in "${!STAGE_NAMES[@]}"; do
    printf '  %-12s %s\n' "${STAGE_NAMES[$i]}" "${STAGE_RESULTS[$i]}"
done
printf 'Clean checkout: %s (HEAD %s)\n' "$WORK" "$HEAD_SHA"
printf 'Logs: %s/*.log\n' "$WORK"
if [[ $FAILURES -eq 0 ]]; then
    printf 'CLEANROOM VERIFY: PASS\n'
    exit 0
fi
printf 'CLEANROOM VERIFY: FAIL (%d stage(s) failed)\n' "$FAILURES"
exit 1
