# Test suite overview

This directory is the documentation entry point for the repository's QA suite.
The tests themselves live in two places:

- `cpp/tests/*.cpp` — native C++ tests, one CTest executable per file, built
  by `cpp/CMakeLists.txt`.
- `rust/app/tests/*.rs` — Rust integration tests for a320-sim, using the real
  `a320_ffi` and `sim-types` crates.

Run everything with:

```bash
cargo build --workspace
cargo test --workspace
./scripts/test.sh      # Rust tests + CMake/CTest native tests
```

See [docs/development/TESTING.md](../docs/development/TESTING.md) for the full
description of every test, what it proves, and the known untested areas.

Owner: AGENT 19 (Quality Assurance & Performance).
