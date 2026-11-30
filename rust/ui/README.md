# ui — user-experience model

Owner: AGENT 20. See `docs/architecture/INTERFACES.md` for the frozen contract.

## What this crate actually provides

- `Screen` + `UiState`: an eight-screen state machine with a documented,
  closed transition table, bounded back-history and a flight-setup validity
  guard before entering `Simulation`.
- `flow` (TEAM B / ROLE 2): guided, validated operations on `UiState` covering
  the full launch flow — main menu → **A320-only** aircraft selection →
  airport/runway selection → weather/time/start-mode → cockpit → pause/debrief.
  `launch_default()` runs the whole flow with conservative defaults.
- `AppFlow` (`ui::AppFlow`, also re-exported at the crate root): the stable B2
  entry point required by `docs/architecture/PHASE4_INTERFACES.md`. It owns a
  `UiState`, exposes `navigate(Screen)` and `setup() -> &FlightSetup`, and adds
  `validated_setup()` / `into_setup()` which return an owned, catalogue-checked
  `FlightSetup` — the result the principal hands to `Simulator::configure`.
- `hit_test` (`ui::hit_test`): deterministic, normalized `[0, 1]` menu
  hit-testing. `menu_regions(&UiState) -> Vec<MenuRegion>` is the draw/click
  map; `hit_test(state, x, y) -> Option<MenuAction>` is a pure lookup.
  `AppFlow::handle_click(x, y) -> Result<bool, SimError>` resolves a pointer
  position and applies the action through the validated guided steps —
  `handle_clicks`, `regions`, `region_for_action` and `apply_menu_action` are
  the batching/introspection counterparts. No clock, randomness or
  `AircraftState` write is involved.
- `aircraft`: a one-entry catalogue with an explicit "Airbus A320 (CFM56-5B)"
  label. Every other aircraft name is rejected; no other airframe is
  selectable.
- `airport`: a small demonstration catalogue of four ICAO airports and their
  runways. `select_airport` / `select_runway` validate against it, and
  `enter_cockpit` re-checks the pair before allowing `Simulation`.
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
or GPU API is used, and no OS mouse/keyboard events are read. `handle_click`
accepts an *abstract* normalised `(x, y)` from a future backend; the backend
still owns event capture and re-mapping screen pixels into `[0, 1]`.
`render_menu` is pure string formatting for the headless CLI.

The UI model is toolkit-agnostic on purpose: a future `wgpu`/`egui` (or other)
backend can consume `UiState`, `FlightSetup`, `Settings` and `MenuRegion`
rectangles without changing the state machine or validation rules. Nothing in
this crate claims that such a backend exists.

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

The guided flow adds stricter, opt-in checks without changing `navigate()`:

| Flow method | Screen | Validation |
|---|---|---|
| `select_a320()` | AircraftSelection | only the labelled A320 is accepted |
| `select_airport(icao)` | FlightSetup | ICAO must be in `AIRPORTS`; runway resets to that airport's first entry |
| `select_runway(id)` | FlightSetup | runway must belong to the selected airport |
| `configure_weather/time/start_mode/speed` | FlightSetup | delegates to `FlightSetup` setters |
| `enter_cockpit()` | FlightSetup | requires selected A320, valid setup and a known airport/runway pair |
| `pause()/resume()/debrief()/exit_to_menu()/restart_flight()` | Simulation/PauseMenu/Debriefing | table-checked |
| `launch_default()` | MainMenu | runs the entire flow with KSFO/28R, clear, day, cold and dark |

Every rejected step leaves `UiState` byte-for-byte unchanged.

## Hand-off to `Simulator::configure` (integration)

The GUI owns no copy of the setup: it drives `AppFlow` and takes the validated
result at the end. This crate cannot depend on `a320-sim`, so the principal
wires the last line in `rust/app/src/main.rs` / `rust/app/src/gui.rs`:

```rust
let mut flow = ui::AppFlow::new();
flow.navigate(ui::Screen::AircraftSelection)?;
flow.select_a320()?;
flow.navigate(ui::Screen::FlightSetup)?;
flow.select_airport("KSFO")?;
flow.select_runway("28R")?;
flow.configure_weather(ui::WeatherPreset::Clear)?;
flow.configure_time(ui::TimeOfDay::Day)?;
flow.configure_start_mode(ui::StartMode::ColdAndDark)?;
flow.enter_cockpit()?;                 // screen == Simulation

let setup = flow.validated_setup()?;   // owned ui::FlightSetup, fully validated
sim.configure(setup)?;                 // or: gui::run(setup)?
```

`validated_setup()` re-checks the A320 selection, every `FlightSetup` field and
the airport/runway catalogue membership, so a half-built form can never reach
the simulator. `setup()` remains available for read-only previews. Pause and
debrief are ordinary flow states (`pause()`, `resume()`, `debrief()`,
`exit_to_menu()`, `restart_flight()`); the simulator is paused/resumed by the
principal when those transitions occur — this crate only reports the state.

The same result can be reached from pointer input. A backend draws
`flow.regions()` and forwards each click in normalised coordinates:

```rust
for region in flow.regions() { /* draw region.rect + region.label */ }
let (x, y) = /* event position rescaled into [0, 1] */;
if flow.handle_click(x, y)? { /* a hotspot was applied */ }
```

`MenuAction::Navigate(Screen::Simulation)` on the setup screen calls
`enter_cockpit()`, so the click path uses the same A320/catalogue gates as the
named methods. A miss is `Ok(false)`; a rejected action is `Err` with no state
change.

## Explicit approximations and limitations

- `FlightSetup` ICAO and runway validation checks **format only** (four ASCII
  letters; `01`–`36` with optional `L`/`C`/`R`). It does not verify that an
  airport or runway exists, and no `data/` dataset is consulted. The guided
  flow's `select_airport` / `select_runway` / `enter_cockpit` add catalogue
  membership checks, but direct mutation of `FlightSetup` followed by
  `navigate(Simulation)` still uses the format-only rule.
- The aircraft catalogue contains exactly one airframe. The A320 label names a
  CFM56-5B *class* engine model; no certified performance data is implied.
- The airport catalogue is a fixed demonstration list. Only KSFO's runway ids
  are cross-checked against the shipped `data/airports/ksfo.json`; the other
  three entries are placeholders, not navigation data. Runway headings and
  lengths are display hints only.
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
- The click layout is a **fixed normalised grid**, not a measurement of the
  text produced by `render_menu`. The navigation buttons follow the same order
  as the rendered "Available:" list, but a GUI must draw from `MenuRegion`
  rectangles (or rescale its own widget positions into `[0, 1]`) for clicks to
  land where they look. Airports and runways are individual buttons; weather,
  time, start mode and speed use four to five discrete presets, not free-form
  text entry.

## Tests

`cargo test -p ui` — 56 tests: the full transition matrix, history, validation
(bad ICAO/runway/speed), defaults, JSON round trips, menu labels and
determinism, the read-only `Subsystem::update`, A320-only selection,
airport/runway catalogue validation, guided-flow gates, condition recording,
pause/debrief/restart coverage, and the public-API `AppFlow` menu-to-flight /
configure hand-off tests (`rust/ui/tests/app_flow.rs`). The full-lifecycle
adapter tests (`rust/ui/tests/b2_adapter_flow.rs`) add two complete flight
cycles on one `AppFlow`, purity of `validated_setup()` in valid and invalid
states, and out-of-context pause/debrief guard checks. The menu click tests
(`rust/ui/src/hit_test.rs`, `rust/ui/tests/menu_click_flow.rs`) cover
deterministic/non-overlapping regions, centre-to-action round trips, invalid
coordinates, a full click sequence that yields a validated `FlightSetup`,
pause/debrief/restart by click, and harmless misses/rejections.

## Ownership

Owned by TEAM B / ROLE 2: `rust/ui/**`. No frozen file was edited. The cockpit
interaction counterpart lives in `rust/cockpit/src/interaction/**` and
`rust/cockpit/src/layout.rs`.
