# A320 Flight Simulator (engineering build)

A Rust-orchestrated, C++-computed Airbus A320-200 (CFM56-5B) desktop flight
simulator. **Status: Phase 0–3 integrated foundation; Phase 4–6 incomplete.**
This is a non-certified software simulation; it is not an aircraft,
flight-control system, or substitute for qualified aviation training.

## Build & test

```bash
cd a320-flight-simulator
./scripts/build.sh
./scripts/test.sh          # 260 Rust tests + 6 C++ CTest cases
bash tools/check_interfaces.sh
./scripts/acceptance.sh    # full build/test/scenario gate
```

Requirements: Rust (nightly or stable 1.75+), CMake 3.20+, C++17 compiler.
The default build needs no external crates: the C++ static library is built by
CMake from `build.rs`, and every Rust subsystem is `std`-only.

## Run

```bash
# Fully integrated loop (all aircraft systems + C++ physics):
cargo run -p a320-sim -- fly --scenario cold   --seconds 10
cargo run -p a320-sim -- fly --scenario powered --seconds 10
cargo run -p a320-sim -- fly --scenario ready  --seconds 60 --demo-takeoff --verbose
cargo run -p a320-sim -- fly --scenario flight --seconds 60 --verbose

# Physics-only regression harness (lower-level, retained for FFI tests):
cargo run -p a320-sim -- run --scenario parked --seconds 10
cargo run -p a320-sim -- info

# Interactive 3D window (real wgpu-30/winit-0.30 backend; requires GPU feature):
cargo run -p a320-sim --features gpu -- gui
```

The window opens on the real menu; mouse clicks drive `AppFlow` through
aircraft/runway/weather/start-mode selection before physics starts. On Linux
with both Wayland and X11 available, the renderer explicitly selects the X11
backend so hosts whose Vulkan driver only implements `VK_KHR_xcb_surface` can
present (verified here: the window opened and stayed alive until the test
timeout). If neither backend can create a surface, the error is reported
honestly rather than replaced with an ASCII fallback.

`--verbose` prints the ASCII PFD with a developer/debug overlay. The renderer
is deliberately a **software HUD**, not a 3D view (see `docs/LIMITATIONS.md`).

## Architecture

- **Rust** owns the application, simulation loop, aircraft systems, avionics,
  input/audio model, UI state model and rendering integration.
- **C++** owns the numerically intensive flight dynamics, aerodynamics,
  engines, atmosphere and ground physics, exposed through a versioned C ABI.
- Frozen contracts: `docs/architecture/INTERFACES.md`,
  `cpp/include/a320_ffi.h`, `cpp/include/a320_internal.hpp`,
  `rust/sim-types/`, `rust/ffi/`.

## Documentation

- `docs/architecture/ARCHITECTURE.md` — module map and data flow
- `docs/architecture/INTERFACES.md` — binding contract (read first)
- `docs/architecture/STATE_OWNERSHIP.md` — single-writer state ownership
- `docs/architecture/INTEGRATION_PLAN.md` — how subsystems are wired
- `docs/MILESTONES.md` — integrated/tested milestone board
- `docs/FLIGHT_REPORT.md` — measured scenario results
- `docs/data-sources/` — provenance and licensing
- `docs/LIMITATIONS.md` — honest current limitations
- `docs/development/TESTING.md` — how to run every test suite

## Licence

MIT. See `LICENSE`.
