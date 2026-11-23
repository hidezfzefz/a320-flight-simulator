# Phase 4 integration contract (principal architect)

Read this alongside `INTERFACES.md`. It prevents disconnected prototypes.

## Ownership (hard boundaries)
- **Principal only**: root `Cargo.toml`, `rust/app/src/main.rs`, frozen files
  (`rust/sim-types/**`, `rust/ffi/**`, `cpp/include/**`, `cpp/CMakeLists.txt`,
  `Cargo.toml`). Do NOT edit these. New modules go inside your owned crate;
  the principal wires them into `main.rs`.
- **No new workspace crates** without principal approval. Add modules to an
  existing crate. Report the exact public API in your final message.

## Stable public entry points (recommended names)
| Area | Public API to expose |
|---|---|
| Rendering backend (A1) | `rendering::gpu::GpuApp::new()`, `run(&mut self, state_fn: impl FnMut() -> FrameDataOwned)` or equivalent; must compile behind feature `gpu`; keep `SoftwareRenderer` working. |
| Scene (A2) | `rendering::scene::Scene::from_airport(&World, &AircraftState) -> Scene` and `Scene::draw_commands(&self) -> &[DrawCommand]`. |
| Displays (B1) | `cockpit::pfd::PfdView::new()`, `render(&InstrumentData) -> DisplayList`; same pattern for `nd::NdView`, `ecam::EcamView`. |
| UI flow (B2) | `ui::flow::AppFlow` with `navigate(Screen)`, `setup() -> &FlightSetup`; cockpit interactions produce `CockpitAction` values only. |
| Input (C1) | `input_audio::device_input::InputHub` with `poll() -> Vec<CockpitAction>`, `load_config(path)`, `save_config(path)`. |
| Manual flight (C2) | `app::manual_flight::ManualScenario` with `step(&mut Simulator)`, `telemetry() -> Vec<TelemetrySample>`; inputs via `CockpitAction` only. |
| Landing (D1) | `app::approach::ApproachController` with `command(&AircraftState) -> CockpitAction`; no direct physics writes. |
| Environment visuals (D2) | `world::visual::AirportVisual::from_json(&str)`, `runway_patches()`, `building_patches()`. |
| Gates (E1) | `rust/app/tests/gates_*.rs`; scripts must call `./scripts/acceptance.sh` plus new gates. |
| Perf/docs (E2) | measured numbers + docs; never mark a feature complete without a passing test. |

## Mandatory invariants
1. Everything rendering/display-facing is read-only from `AircraftState`.
2. Every user interaction enters through `CockpitAction` -> `CockpitControls` ->
   owning subsystem setter -> FBW -> C++ physics. Never write physics state
   directly from input/UI code.
3. Scripted demonstrators, temporary controllers and the experimental AP must
   be named as such in code, docs and telemetry. No silent autopilot.
4. `cargo build --workspace`, `cargo test --workspace`, and
   `./scripts/acceptance.sh` must remain green at every integration point.
5. Report root cause evidence for the roll/yaw instability; do not tune gains
   blindly or conceal it with an app-level hold.
