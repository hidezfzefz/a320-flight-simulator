# Troubleshooting

Start with the exact command that failed and the full error output. Most build
problems come from the CMake/Rust boundary or from an unfinished subsystem
crate. When reporting an issue, include `rustc --version`, `cargo --version`,
`cmake --version`, your OS and the failing command.

## CMake / C++ build failures

**`failed to invoke cmake (is CMake installed?)`**
`rust/ffi/build.rs` shells out to `cmake`. Install CMake 3.20+ and make sure it
is on `PATH`. Confirm with `cmake --version`.

**`cmake configure failed` / `cmake build failed`**
Run the configure step manually to see the real diagnostic:

```bash
cmake -S cpp -B /tmp/a320-cpp-debug -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/a320-cpp-debug -j4
```

Check that the compiler supports C++17. If CMake picks the wrong compiler, set
`CXX=g++` (or `CXX=clang++`) in the environment before rebuilding, and remove
the stale build directory:

```bash
cargo clean -p a320-ffi && cargo build --workspace
```

**`CMake Error: Could not find compiler` / missing Make or Ninja**
Install `build-essential` (or `ninja-build`) and retry. The generator is chosen
by CMake; either Make or Ninja is sufficient.

**Linker error `cannot find -la320_physics`**
The static library lives in Cargo's `OUT_DIR/cpp_build`, which is added by
`build.rs` as a link search path. A stale or partially built target can break
this. Run `cargo clean -p a320-ffi && cargo build --workspace`. Do not move or
edit `cpp/include/a320_ffi.h`; it is a frozen ABI contract.

**Undefined C++ symbols at link time (e.g. `std::...`, `__cxa_...`)**
`build.rs` links `stdc++` explicitly. This is a GCC-oriented assumption; on a
Clang/libc++ toolchain the link flags may need local adjustment by the owner of
`rust/ffi`, not by other agents. Report it rather than editing frozen files.

## Rust build failures

**`lock file version 4 requires -Znext-lockfile-bump` or similar**
Your Cargo is too old. Upgrade with `rustup update stable`; Cargo 1.83+ reads
`Cargo.lock` v4. Do not regenerate the lockfile just to downgrade it.

**`Blocking waiting for file lock on build directory`**
Another `cargo` process (often another agent or a parallel `cargo test`) is
using `target/`. Wait for it; do not delete `target/` while it runs.

**`package ... has no matching package named ...` / `--locked` fails in
`package.sh`**
`Cargo.toml` and `Cargo.lock` are out of sync, usually because a newly added
dependency was not recorded. The workspace manifest is frozen; report this to
AGENT 01. For local diagnosis only, `cargo metadata --locked` will reproduce
the mismatch without building.

**Compilation errors in another subsystem crate**
Many crates are developed in parallel. If `cargo build --workspace` fails in a
crate you do not own, capture the error and notify its owner. Do not edit
`rust/sim-types`, `rust/ffi`, `rust/app`, `cpp/include`, the workspace
`Cargo.toml` or `cpp/CMakeLists.txt` to work around it.

**`cargo test -p ui` fails on determinism/labels**
The UI tests compare exact strings and fixed defaults. A failure means a
behaviour change in `rust/ui` (screen table, labels or defaults), not a flaky
test. Re-run with `cargo test -p ui -- --nocapture` and inspect the assertion.

**`error[E0596]: cannot borrow as mutable` in `Ui::update` tests**
Call `update` on a mutable `Ui`. The subsystem trait takes `&mut self` even
though this implementation leaves `AircraftState` unchanged.

## Runtime failures

**`unknown command` / `unknown scenario`**
Use `cargo run -p a320-sim -- help`. Valid scenarios are `parked`, `start`,
`takeoff` and `cruise`.

**`simulation failed: ...` or `ERROR: non-finite state at step N`**
The headless runner aborts when position, velocity or N1 become non-finite.
Try a shorter `--seconds`, a different scenario, or lower `--verbose` output
volume; then report the scenario and step number to the flight-dynamics owner.
This indicates a physics/model issue, not a UI issue.

**`simulation failed: Internal` immediately after start**
The C++ model rejected a control/reset call. Check the printed ABI version with
`a320-sim info` against `cpp/include/a320_ffi.h` and rebuild so the Rust and C++
sides match.

**No window appears / no controls respond**
Expected in the current build: the simulator is headless. There is no GUI
toolkit, no event loop and no active keybindings. The `ui` crate models screens
and stores binding *data* but does not render widgets or read devices. The CLI
only runs scenarios and prints telemetry.

**Telemetry columns look unfamiliar**
See the "Reading telemetry" section in `docs/USER_GUIDE.md`.

## Packaging failures

**`permission denied: ./scripts/package.sh`**
Run `chmod +x scripts/*.sh`. The script itself sets `set -euo pipefail` and
refuses unsafe output paths.

**`sha256sum: command not found`**
Install GNU coreutils (`sudo apt-get install coreutils`) or provide an
equivalent `sha256sum` on `PATH`.

**Release directory is missing `data/` or `assets/`**
`package.sh` only copies those directories when they exist in the repository.
An empty source directory is skipped; this is not an error.

**`sha256sum -c SHA256SUMS` reports failures**
The release tree changed after packaging. Rebuild the package and do not add
or edit files inside the release directory after generation. `SHA256SUMS`
deliberately does not list itself.
