//! Gate G — previous tests still exist and have not been weakened.
//!
//! TEAM E / ROLE 1. The authoritative "all previous tests still pass" check
//! is `./scripts/acceptance.sh` plus `tools/check_interfaces.sh`, invoked by
//! `scripts/acceptance_phase4.sh` as `gate_g_baseline` and `gate_g_interfaces`.
//! This test is the in-suite guard: it proves the baseline test inventory was
//! not deleted, renamed into irrelevance or silently hollowed out while Phase
//! 4 agents edited adjacent code. It never edits or relaxes an old test.

mod gates_common;

use std::path::PathBuf;

fn repo_file(rel: &str) -> PathBuf {
    gates_common::repo_root().join(rel)
}

fn read(rel: &str) -> String {
    let path = repo_file(rel);
    std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("missing baseline file {}: {e}", path.display()))
}

/// Every baseline test function, grouped by its original file. If a future
/// agent legitimately extends a file, these names must still be present.
const BASELINE_TESTS: &[(&str, &[&str])] = &[
    (
        "rust/app/tests/ffi_contract.rs",
        &[
            "abi_version_is_one",
            "version_string_is_available",
            "default_config_is_sane",
            "physics_state_layout_matches_frozen_c_struct",
            "invalid_dt_is_rejected",
            "engine_control_rejects_out_of_range_index",
            "step_requires_reset",
        ],
    ),
    (
        "rust/app/tests/physics_behavior.rs",
        &[
            "parked_state_is_finite_after_200_steps",
            "engine_start_and_full_throttle_increase_speed",
            "deterministic_replay_is_bit_identical",
            "state_copy_and_restore_is_exact",
            "no_nans_under_aggressive_control_inputs",
        ],
    ),
    (
        "rust/app/tests/performance.rs",
        &["average_step_time_is_under_50_microseconds"],
    ),
];

#[test]
fn gate_g_baseline_test_inventory_is_preserved() {
    let mut found = 0usize;
    for (file, names) in BASELINE_TESTS {
        let src = read(file);
        for name in *names {
            let needle = format!("fn {name}()");
            assert!(
                src.contains(&needle),
                "{file} lost or renamed baseline test {name}"
            );
            // The test body must still contain at least one assertion; an
            // empty stub is not a preserved test.
            let start = src.find(&needle).expect("needle was found above");
            let rest = &src[start..];
            let end = rest.find("\n}").unwrap_or(rest.len());
            let body = &rest[..end];
            assert!(
                body.contains("assert!") || body.contains("assert_eq!")
                    || body.contains("expect(") || body.contains(".unwrap()"),
                "{file}::{name} has no assertion -- a weakened test"
            );
            found += 1;
        }
    }
    assert!(found >= 13, "expected at least 13 baseline integration tests, found {found}");
}

#[test]
fn gate_g_baseline_suite_script_and_interface_pins_are_intact() {
    let acceptance = read("scripts/acceptance.sh");
    for required in [
        "cargo build --workspace",
        "cargo test --workspace",
        "ctest --test-dir target/cpp-acceptance --output-on-failure",
        "fly --scenario ready",
    ] {
        assert!(acceptance.contains(required), "acceptance.sh lost: {required}");
    }

    let pins = read("tools/frozen.sha256");
    assert!(pins.starts_with("# Frozen-contract SHA256 pins"), "frozen pin header changed");
    // The frozen set must still contain every contract file from the baseline.
    for required in [
        "Cargo.toml",
        "rust/sim-types/src/state.rs",
        "rust/ffi/src/lib.rs",
        "rust/app/src/main.rs",
        "cpp/include/a320_ffi.h",
    ] {
        assert!(pins.contains(required), "frozen pin set lost {required}");
    }
}

#[test]
fn gate_g_no_gate_test_is_silently_ignored_except_the_documented_window_test() {
    // Keep the honesty rule machine-checkable: the only `#[ignore]` allowed in
    // the gate suite is the GPU window test, with an explicit reason string.
    let mut ignores = 0usize;
    let dir = gates_common::repo_root().join("rust/app/tests");
    for entry in std::fs::read_dir(&dir).expect("read tests dir") {
        let path = entry.expect("dir entry").path();
        let name = path.file_name().and_then(|s| s.to_str()).unwrap_or("");
        // This file contains the search strings themselves; scanning it would
        // count its own source, so exclude it explicitly.
        if name == "gates_g_regression.rs"
            || !name.starts_with("gates_")
            || path.extension().and_then(|s| s.to_str()) != Some("rs")
        {
            continue;
        }
        let src = std::fs::read_to_string(&path).expect("read gate source");
        let count = src
            .lines()
            .filter(|line| line.trim_start().starts_with("#[ignore"))
            .count();
        if count > 0 {
            assert_eq!(name, "gates_d_renderer.rs", "unexpected ignored gate in {name}");
            assert!(src.contains("requires an interactive display"), "ignore reason missing");
        }
        ignores += count;
    }
    assert_eq!(ignores, 1, "exactly one documented ignored gate expected, got {ignores}");
}
