# ui — user-experience model

Owner: AGENT 20. See `docs/architecture/INTERFACES.md` for the frozen contract.

## What this crate actually provides

- `Screen` + `UiState`: an eight-screen state machine with a documented,
  closed transition table, bounded back-history and a flight-setup validity
  guard before entering `Simulation`.
- `FlightSetup`: validated, normalising setters for airport ICAO, runway ID,
  weather, time of day, start mode and simulation speed, plus `validate()`.
- `Settings`, `ControlSettings`, `GraphicsSettings`: fixed sane defaults and
  strict, deterministic JSON helpers implemented with a small std-only reader
  and writer (no external crates, no network access at build time).
- `render_menu(&UiState) -> String`: a plain-text view a CLI can print.
- `Ui` implementing `sim_types::Subsystem`; its `update` is intentionally a
  no-op over `AircraftState` because UI owns no fields there and only reads
  state at frame rate (INTERFACES.md §5–§6).
- `module_name()`, `#![forbid(unsafe_code)]`, no global mutable state, no
  unseeded randomness and no wall-clock reads.

## No GUI toolkit

**There is no graphical user interface in this crate or in this repository at
present.** No window is opened, no pixels or widgets are drawn, no event loop
or GPU API is used, and no keyboard/mouse input is handled. `render_menu` is
pure string formatting for the headless CLI.

The UI model is toolkit-agnostic on purpose: a future `wgpu`/`egui` (or other)
backend can consume `UiState`, `FlightSetup` and `Settings` without changing
the state machine or validation rules. Nothing in this crate claims that such a
backend exists.

## Transition table

| From | Allowed targets |
|---|---|
| MainMenu | AircraftSelection, ControlConfiguration, GraphicsSettings |
| AircraftSelection | MainMenu, FlightSetup |
| FlightSetup | AircraftSelection, Simulation |
| ControlConfiguration | MainMenu |
| GraphicsSettings | MainMenu |
| Simulation | PauseMenu, Debriefing |
| PauseMenu | Simulation, MainMenu |
| Debriefing | MainMenu, FlightSetup |

Navigating to the current screen is an idempotent no-op. `FlightSetup →
Simulation` additionally requires `FlightSetup::validate()` to succeed. All
other transitions return `SimError::InvalidConfiguration` and leave the state
unchanged. The same table is exposed as `allowed_transitions()` /
`can_transition()` and by the `UiState::navigate()` rustdoc.

## Explicit approximations and limitations

- ICAO and runway validation checks **format only** (four ASCII letters;
  `01`–`36` with optional `L`/`C`/`R`). It does not verify that an airport or
  runway exists, and no `data/` dataset is consulted.
- Weather presets, time-of-day presets and start modes are *labels*. Mapping
  them to a world/weather simulation is future work owned by other modules.
- Default airport `LFPG` / runway `08L` is an example value, not a claim about
  loaded airport data.
- Control bindings are data describing plausible keys; they are **not** wired
  to an input handler and do not control the aircraft today.
- Graphics settings (resolution, VSync, quality, debug HUD) are stored values
  only; no renderer reads them yet.
- JSON support covers the types these structs need with `f64` numbers and
  last-wins duplicate keys; it is not a full RFC 8259 validator.
- `Debriefing` is a screen state only; no scoring or flight-log generation is
  implemented here.

## Tests

`cargo test -p ui` — 27 tests covering the full transition matrix, history,
validation (bad ICAO/runway/speed), defaults, JSON round trips, menu labels
and determinism, and the read-only `Subsystem::update`.
