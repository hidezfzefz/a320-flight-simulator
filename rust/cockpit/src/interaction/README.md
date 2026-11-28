# cockpit::interaction — clickable cockpit wiring (TEAM B / ROLE 2)

Owner: Team B / Role 2. Files owned here plus `rust/cockpit/src/layout.rs`.
**Frozen contracts are not edited** (`Cargo.toml`, `sim-types`, `ffi`, `app/src/main.rs`,
`cpp/include/**`, `cpp/CMakeLists.txt`).

## What this module provides

- `dispatch::Interaction` — a deterministic click/action dispatcher. `click(panel, x, y)`
  resolves a normalised pointer position through `hit_test` and applies the action
  through `Cockpit::apply_action`; `press(action)` is the keyboard/scripted entry
  point. Both write only `CockpitControls` and append to an action log.
- `setters::SETTER_TABLE` / `setter_for(action)` — the total, documented
  `CockpitAction` → owner-setter map. Each row is `Wired`, `Presentation` or a
  `Gap` with a written explanation. `forward_controls(&CockpitControls)` emits
  the control-derived `SetterCall`s that the app orchestrator performs.
  `setters::setter_table_markdown()` renders the same table as Markdown so the
  documentation cannot drift from the code.
- `sequence::COLD_START_ACTIONS` — a cold-and-dark start consisting **only** of
  cockpit actions, plus `cold_start_clicks()` which performs the same start
  through declared hotspot coordinates.

## Fidelity and approximations

- This is an **interaction and documentation layer**, not aircraft physics and
  not a rendered 3D cockpit. It opens no window and draws no pixels.
- It never writes `AircraftState`. The only real control → state path is
  `rust/app/src/simulation.rs::Simulator::forward_controls`; this module mirrors
  its control-derived portion for documentation and tests. The app's private
  14 s starter hold and engine-fuel latch cannot be derived from
  `CockpitControls` and are explicitly *not* reproduced here.
- Sidestick, rudder and brake hotspots are discrete full-deflection commands;
  real axes are analogue. Throttle detents are approximate panel positions;
  their values are the documented `[0, 1]` control range, not thrust settings.
- Flap/slat angles are the same engineering estimates the app uses
  (0/10/15/20/35 deg handle detents, 0.7 slat factor); they are **not** Airbus
  aerodynamic data.
- Both engine-start selectors step `Off → Crank → Start → Ignition` on each
  click. This is a deliberate simplification of the real mode selector.
- Hit testing is deterministic: static tables, no clock, no randomness, no
  hidden state; later-declared overlapping hotspots win (topmost painter order).

## No decorative-only switches

A test iterates every declared switch and asserts it has a documented binding;
another asserts that every control family named in the task resolves to `Wired`.
Presentation-only and unfilled bindings are not hidden — they are reported by
`documented_gaps()` and asserted to carry an explanation.

## Known gaps (not_fixed here; owner actions required)

| Action family | Status | Reason / owner action |
|---|---|---|
| `BatteryMaster` | Gap | electrical has no `set_battery_master`; add one there |
| `HydraulicPump` (4) | Gap | hydraulics has no pump setter |
| `FuelPump` centre/APU | Gap | fuel-env models only one aggregate `set_pumps` |
| `AirConditioning` pack 2 / recirc / APU bleed | Gap | no matching setters; app derives APU bleed from electrical state |
| `SpeedbrakeArm` | Gap | only extension is forwarded to `physics.spoiler` |
| FCU `Expedite`, `Loc`, `VerticalSpeed`, `SpeedMach` | Gap / Presentation | no autoflight mode setter for expedite/LOC; VS setter exists but is not forwarded; SPD/MACH is a display toggle |
| `McduKey` | Gap | scratchpad is a UI buffer; no FMS commit setter |
| `Light` | Presentation | renderer-only, no `AircraftState` field |

`Camera` is wired to `rendering::CameraRig::set_mode` by the app.

## Integration need

The module is declared from `layout.rs` with an explicit `#[path]` so no
crate-root file outside this role's ownership was touched. The final integrator
should add `pub use layout::interaction::...;` (or `pub mod interaction;`) to
`rust/cockpit/src/lib.rs` to expose it publicly. `#[allow(dead_code)]` on the
declaration suppresses warnings until that re-export exists.

## Tests

`cargo test -p cockpit` runs the module tests (map totality, no undocumented
switches, deterministic clicks, new panel hit tests, action-only cold start,
click-only cold start equivalence and direct-control forwarding).

End with: files changed, tests run/passed, known limitations, integration needs —
see the final agent report for those.
