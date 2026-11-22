# User guide

## Scope and safety (read first)

This is a **non-certified engineering build**. It is a deterministic, headless
simulator with a command-line runner; **there is no graphical cockpit, no
rendered aircraft, no interactive menu and no working keyboard or joystick
controls yet**. It is not an aircraft, flight-control system or substitute for
qualified aviation training.

The `ui` crate models screens and settings and can print a text menu, but the
CLI does not yet instantiate it. Everything below describes what exists today
and what is only modelled for a future backend.

## Starting a flight (headless CLI)

Build first (`docs/INSTALLATION.md`), then run from the repository root:

```bash
cargo run -p a320-sim -- help
cargo run -p a320-sim -- info
cargo run -p a320-sim -- run --scenario parked --seconds 10
```

Available scenarios:

| Scenario | What it demonstrates |
|---|---|
| `parked` | Stationary starting state, zero thrust. |
| `start` (`engine_start`) | Engine start sequence, then thrust idle. |
| `takeoff` (`takeoff_roll`) | Full throttle, rotate above 125 kt (demonstrator control law). |
| `cruise` (`flight`) | Level-flight demonstrator holding about 3000 m. |

Options:

- `--scenario NAME` — scenario to run (default `parked`).
- `--seconds N` — simulated seconds (default 10). Steps are 1/120 s.
- `--verbose` / `-v` — print telemetry every 5 simulated seconds.

The control law in `rust/app` is a demonstrator outside the aircraft systems;
it is **not** the A320 autopilot or fly-by-wire system.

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

## Controls (data only — not active)

These are the default bindings stored in `ControlSettings`. They describe a
planned input mapping; **pressing these keys does not currently control the
simulator**, because no input backend reads them.

| Action | Default key |
|---|---|
| Pitch up / down | `W` / `S` |
| Roll left / right | `A` / `D` |
| Yaw left / right | `Q` / `E` |
| Throttle increase / decrease | `ShiftLeft` / `ControlLeft` |
| Toggle pause | `Escape` |
| Toggle gear | `G` |

Bindings are stored as an action-to-key map in settings JSON and can be changed
through the library API (`Settings::from_json` / `to_json`). The CLI does not
load or apply settings files today.

## UI screens (library model)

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
requires a valid setup (four-letter ICAO, runway `01`–`36` with optional
`L`/`C`/`R`, speed factor 0.1–10.0); every other jump is rejected without
changing state. `UiState::back()` walks a bounded history.

`render_menu(&UiState)` produces deterministic plain text like:

```
A320 Flight Simulator - Main Menu

Available:
  1. Aircraft Selection
  2. Control Configuration
  3. Graphics Settings

Aircraft: (none selected)
Flight setup:
  Airport     : LFPG
  Runway      : 08L
  Weather     : Clear
  Time of day : Day
  Start       : Cold and dark
  Speed       : 1.00x

Enter a number to navigate, or 'q' to quit.
```

This text is a formatted view, not an interactive menu. No GUI toolkit is
used; a future `wgpu`/`egui` backend can consume the same state.

## Developer mode

- `./scripts/build.sh` — build the Rust workspace and C++ library.
- `./scripts/test.sh` — run Rust workspace tests and native C++ CTest suite.
- `cargo test -p ui` — UI state machine, validation, settings, JSON and menu
  tests (deterministic; no clock or RNG).
- `cargo run -p a320-sim -- info` — print ABI and timestep information.
- `cargo run -p a320-sim -- run --scenario NAME --seconds N --verbose` —
  telemetry every five seconds for debugging.
- `./scripts/package.sh` — build a release directory with binaries, data,
  assets, docs, licence and `SHA256SUMS`.
- `rust/ui/README.md` — module contract and explicit limitations.
- `docs/TROUBLESHOOTING.md` — build/runtime diagnostics.

The `GraphicsSettings::show_debug_hud` flag is a stored option only; there is
no HUD or renderer that reads it. `Debriefing` is a screen state only; no
flight log, score or analysis is produced.

All simulation values are engineering approximations; no performance figure in
this repository should be treated as verified aircraft data.
