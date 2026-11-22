#!/usr/bin/env bash
# check_interfaces.sh -- integrity + contract checks for the A320 simulator.
#
# Three checks:
#   (a) SHA256 of every FROZEN file matches the pins in tools/frozen.sha256.
#       Pins were recorded at document-creation time and re-baselined only by
#       the owner (AGENT 01) after authorized edits. A mismatch means a
#       contract file drifted and must be reviewed by AGENT 01.
#   (b) Every Rust subsystem crate exports `module_name()` and implements the
#       `sim_types::Subsystem` trait.
#   (c) No Rust crate uses `unsafe` outside the one frozen, audited FFI wrapper
#       (`rust/ffi`), which is the privileged C-ABI boundary and necessarily
#       contains unsafe calls. Its hash is pinned by check (a).
#
# Usage:
#   tools/check_interfaces.sh              run all checks (exit 0 iff all pass)
#   tools/check_interfaces.sh --rebaseline regenerate tools/frozen.sha256 from
#                                          current files (OWNER / AGENT 01 ONLY)
#
# This script reports failures honestly; it never suppresses a failed check.

set -uo pipefail

cd "$(dirname "$0")/.." || exit 2
ROOT=$PWD
PIN_FILE="tools/frozen.sha256"

FROZEN_FILES=(
    Cargo.toml
    cpp/CMakeLists.txt
    cpp/include/a320_ffi.h
    cpp/include/a320_internal.hpp
    rust/sim-types/Cargo.toml
    rust/sim-types/src/lib.rs
    rust/sim-types/src/state.rs
    rust/sim-types/src/traits.rs
    rust/sim-types/src/units.rs
    rust/ffi/Cargo.toml
    rust/ffi/build.rs
    rust/ffi/src/lib.rs
    rust/app/Cargo.toml
    rust/app/src/main.rs
)

rebaseline() {
    {
        printf '# Frozen-contract SHA256 pins -- %s (owner re-baseline).\n' \
            "$(date -u '+%Y-%m-%dT%H:%M:%SZ')"
        printf '# Regenerate with: tools/check_interfaces.sh --rebaseline (owner only).\n'
        sha256sum "${FROZEN_FILES[@]}"
    } > "$PIN_FILE"
    printf 'Re-baselined %d frozen files in %s\n' "${#FROZEN_FILES[@]}" "$PIN_FILE"
    exit 0
}

[[ "${1:-}" == "--rebaseline" ]] && rebaseline

fails=0
pass() { printf '  [PASS] %s\n' "$1"; }
fail() { printf '  [FAIL] %s\n' "$1"; fails=$((fails + 1)); }
info() { printf '  [INFO] %s\n' "$1"; }

# Subsystem crates are every rust/* crate except the frozen core crates.
SUBSYSTEM_CRATES=(sim-core fbw hydraulics electrical fuel-env navigation \
                  instruments autoflight cockpit rendering world weather \
                  input-audio ui)

# --------------------------------------------------------------------------
# (a) Frozen-file hash verification.
# --------------------------------------------------------------------------
printf '\n== (a) Frozen contract SHA256 ==\n'
if [[ ! -f "$PIN_FILE" ]]; then
    fail "missing pin file $PIN_FILE (owner: run --rebaseline)"
elif sha256sum -c --status "$PIN_FILE" 2>/dev/null; then
    pass "all ${#FROZEN_FILES[@]} frozen files match their recorded SHA256 pins"
else
    fail "one or more frozen files changed since the pins were recorded"
    sha256sum -c "$PIN_FILE" 2>&1 | sed 's/^/       /'
    info "only AGENT 01 may change frozen files; review before --rebaseline"
fi

# --------------------------------------------------------------------------
# (b) Subsystem contract: module_name() + Subsystem impl.
# --------------------------------------------------------------------------
printf '\n== (b) Rust subsystem contract ==\n'
for crate in "${SUBSYSTEM_CRATES[@]}"; do
    # Rendering is a frame-rate, read-only consumer (INTERFACES.md section 6):
    # it implements Renderer, not the fixed-step Subsystem trait. Waiver
    # granted by the principal architect and recorded here.
    if [[ "$crate" == "rendering" ]]; then
        info "rendering: contract waiver — frame-rate read-only; implements Renderer (INTERFACES.md section 6)"
        continue
    fi
    src_dir="rust/$crate/src"
    lib="$src_dir/lib.rs"
    if [[ ! -f "$lib" ]]; then
        fail "$crate: missing $lib"
        continue
    fi
    problems=""
    grep -Eq 'pub[[:space:]]+fn[[:space:]]+module_name' "$lib" \
        || problems="$problems module_name()"
    # Subsystem impls commonly live in submodule files (e.g. fbw/src/fbw.rs,
    # sim-core/src/clock.rs), so search every .rs file in the crate, not just
    # lib.rs. A crate passes if the trait is implemented anywhere in src/.
    has_impl="no"
    for f in "$src_dir"/*.rs; do
        [[ -f "$f" ]] || continue
        if grep -Eq 'impl.*Subsystem.*for' "$f"; then has_impl="yes"; break; fi
    done
    [[ "$has_impl" == "yes" ]] || problems="$problems Subsystem impl"
    if [[ -z "$problems" ]]; then
        pass "$crate: module_name() + Subsystem impl present"
    else
        fail "$crate: missing:$problems"
    fi
done

# --------------------------------------------------------------------------
# (c) No unsafe outside the frozen FFI wrapper.
# --------------------------------------------------------------------------
printf '\n== (c) Unsafe-code policy ==\n'
info "rust/ffi is the frozen, audited C-ABI boundary; unsafe there is exempt"

check_unsafe_in_crate() {
    local crate=$1 require_forbid=$2
    local src_dir="rust/$crate/src"
    local found="" forbid="no"
    local f
    for f in "$src_dir"/*.rs; do
        [[ -f "$f" ]] || continue
        grep -Fq '#![forbid(unsafe_code)]' "$f" && forbid="yes"
        # Ignore whole-line comments (incl. //! doc comments and // SAFETY:)
        # and the forbid attribute itself; any remaining `unsafe` is real.
        local hit
        hit=$(sed -e '/^[[:space:]]*\/\//d' \
                  -e '/^[[:space:]]*#!\[forbid(unsafe_code)\]/d' "$f" \
             | grep -nE '\bunsafe\b' || true)
        [[ -n "$hit" ]] && found="$found $f:$hit"
    done

    local bad=""
    if [[ -n "$found" ]]; then bad="$bad unsafe-usage($found)"; fi
    if [[ "$require_forbid" == "yes" && "$forbid" != "yes" ]]; then
        bad="$bad missing-#![forbid(unsafe_code)]"
    fi
    if [[ -z "$bad" ]]; then
        pass "$crate: no unsafe usage"
    else
        fail "$crate:$bad"
    fi
}

for crate in "${SUBSYSTEM_CRATES[@]}"; do
    check_unsafe_in_crate "$crate" yes
done
for crate in sim-types app; do
    check_unsafe_in_crate "$crate" no
done

# --------------------------------------------------------------------------
printf '\n== Summary ==\n'
if [[ "$fails" -eq 0 ]]; then
    printf 'All interface checks passed.\n'
    exit 0
else
    printf '%d check(s) FAILED. See details above.\n' "$fails"
    exit 1
fi
