# User guide

## Scope and safety (read first)

This is a **non-certified engineering build**. It has a deterministic headless
CLI runner and an interactive wgpu/winit 3D window with a clickable menu,
cockpit displays and keyboard/mouse controls. Visual fidelity is procedural,
the autopilot is experimental, and APPR is a surrogate rather than a certified
ILS. It is not an aircraft, flight-control system or substitute for qualified
aviation training.

## Starting a flight

Build first (`docs/INSTALLATION.md`), then run from the repository root. The
interactive window needs the `gpu` feature; the CLI does not.

```bash
cargo run -p a320-sim --features gpu -- gui
```

The window opens on the real menu. Click through aircraft, airport (KSFO, EGLL,
LFPG or KSEA), runway, weather, time of day, start mode and speed factor; the
validated setup is applied and physics starts only after you enter the cockpit.
Menus are drawn from `ui::AppFlow`, the same state the tests exercise.

Headless alternatives:

```bash
cargo run -p a320-sim -- help
cargo run -p a320-sim -- info
cargo run -p a320-sim -- fly --scenario cold --seconds 10
cargo run -p a320-sim -- land --seconds 140
```

Available `fly` scenarios:

| Scenario | What it demonstrates |
|---|---|
| `cold` | Cold and dark start, then systems power-up. |
| `powered` | Powered aircraft with avionics available. |
| `ready` | Ready for takeoff; add `--demo-takeoff` to run the demonstrator roll. |
| `flight` | In-flight demonstrator near 3000 m. |

`run --scenario parked|start|takeoff|cruise` is the lower-level physics-only
harness retained for FFI regressions. `land` uses the production
`ApproachController` to fly a stabilised approach, flare, touch down and brake.
The `--demo-takeoff` and `run --scenario` control laws are labelled
demonstrators, **not** the aircraft autopilot or fly-by-wire system.

### Reading telemetry

Example line:

```
t=   10.00s  h=    0.0m  IAS=  0.0kt  alpha=  0.0deg  pitch=  0.0deg  bank=  0.0deg  hdg=  0.0deg  N1=[  0.0,  0.0]  g=1.00  grnd=1  qbar=     0.0Pa
```

| Column | Meaning |
|---|---|
| `t` | Simulated time in seconds. |
| `h` | Altitude above the datum in metres. |
| `IAS` | Indicated airspeed in knots. |
| `alpha` | Angle of attack in degrees. |
| `pitch` / `bank` / `hdg` | Attitude and heading in degrees. |
| `N1` | Low-pressure spool speed for engines 1 and 2 (%). |
| `g` | Vertical load factor. |
| `grnd` | Ground contact flag (`1` = on ground). |
| `qbar` | Dynamic pressure in pascals. |

## Controls

In the interactive window, mouse motion drives roll/pitch through the input
hub (there is a deadzone and the virtual stick recentres); the keyboard layout
below is the default. Bindings live in `ControlSettings` and can be changed
through the library API (`Settings::from_json` / `to_json`). Joystick axes and
buttons are supported by the same mapper (`InputMapper::joystick_layout`).

| Action | Default key |
|---|---|
| Pitch up / down | `W` / `S` |
| Roll left / right | `A` / `D` |
| Yaw left / right (rudder) | `Q` / `E` |
| Throttle 1 up / down | `T` / `G` |
| Throttle 2 up / down | `Y` / `H` |
| Brake | `B` |
| Parking brake | `P` |
| Gear up / down | `U` / `J` |
| Flaps up / down | `I` / `K` |
| Autopilot toggle (experimental) | `M` |
| Next camera / view | `V` |
| Pause | `Space` |
| Engine start / stop | `C` / `X` |
| Reset | `R` |

Every input exits through `CockpitAction` into the owning subsystem; the input
layer never writes `AircraftState` directly. The autopilot is experimental and
uncertified, and APPR is a NavState surrogate, not a certified ILS.

## UI screens (live in the GUI)

`rust/ui` defines eight screens and a fixed transition table:

| From | You can go to |
|---|---|
| Main Menu | Aircraft Selection, Control Configuration, Graphics Settings |
| Aircraft Selection | Main Menu, Flight Setup |
| Flight Setup | Aircraft Selection, Simulation |
| Control Configuration | Main Menu |
| Graphics Settings | Main Menu |
| Simulation | Pause Menu, Debriefing |
| Pause Menu | Simulation, Main Menu |
| Debriefing | Main Menu, Flight Setup |

Rules: selecting the same screen is a no-op; `Flight Setup → Simulation`
requires a valid setup (four-letter ICAO, runway with optional `L`/`C`/`R`,
speed factor 0.1–10.0); every other jump is rejected without changing state.
`UiState::back()` walks a bounded history.

`render_menu(&UiState)` produces deterministic plain text that the same state
machine can render either as the window HUD or on the CLI. The window routes
normalised mouse clicks through `AppFlow::handle_click`, so the clickable menu
and the state-machine tests share one implementation.

## Developer mode

- `./scripts/build.sh` — build the Rust workspace and C++ library.
- `./scripts/test.sh` — run Rust workspace tests and native C++ CTest suite.
- `./scripts/acceptance_phase4.sh` — Phase 4 gates A–L, including the real
  bounded GPU window on a display.
- `./scripts/cleanroom_verify.sh` — clone at HEAD and run build, tests, CTest
  and the Phase 4 gates in isolation.
- `cargo test -p ui` — UI state machine, validation, settings, JSON and menu
  tests (deterministic; no clock or RNG).
- `cargo run -p a320-sim --features gpu -- gui` — interactive 3D window.
- `cargo run -p a320-sim -- info` — print ABI and timestep information.
- `cargo run -p a320-sim -- fly --scenario NAME --seconds N --verbose` —
  telemetry every five seconds for debugging.
- `./scripts/package.sh` — build a release directory with binaries, data,
  assets, docs, licence and `SHA256SUMS`.
- `rust/ui/README.md` and `rust/rendering/src/scene/README.md` — module
  contracts and explicit limitations.
- `docs/TROUBLESHOOTING.md` — build/runtime diagnostics.

The `GraphicsSettings::show_debug_hud` flag drives the debug overlay in the
window. `Debriefing` is still a screen state only; no flight log, score or
analysis is produced. Night aerodrome lighting is emissive and scales with
time of day; shadows are a single directional pass, not a full cascade.

All simulation values are engineering approximations; no performance figure in
this repository should be treated as verified aircraft data.
