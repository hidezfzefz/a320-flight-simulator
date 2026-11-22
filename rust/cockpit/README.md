# cockpit — interaction model and panel layout data (AGENT 14)

## Scope — read this first

This crate implements **the interaction model and the panel layout *data*** that
a rendering agent consumes. It contains:

- the `CockpitAction` vocabulary (every user intent the simulator accepts),
- `CockpitControls`, the raw pilot-input values the application forwards to
  subsystem setters,
- `Switch` / `Panel` layout tables (`PANELS`) in normalised panel coordinates,
- `hit_test(panel, x, y) -> Option<CockpitAction>`,
- a deterministic `Subsystem` implementation (`Cockpit`).

It explicitly does **not** contain:

- any 3D mesh, texture, material or other visual asset;
- any `wgpu` code or other rendering backend;
- a rendered 3D cockpit or a visual mockup.

`PANELS` is a description of where interactive hotspots live so the rendering
agent can place its own geometry over them. The displays (PFD, ND, ECAM) are
drawn and fed by the instruments/rendering agents; the only interactive data
this crate attaches to them is camera-selection hotspots.

Ownership rules followed here (see `docs/architecture/INTERFACES.md` §5):
`#![forbid(unsafe_code)]`, no global mutable state, no unseeded randomness, no
wall-clock reads, deterministic `update`, and — critically — **no writes to
`AircraftState`**.

## API at a glance

```rust
use cockpit::{Cockpit, CockpitAction, CockpitControls, CameraId, hit_test};

let mut cockpit = Cockpit::new();
let mut state = sim_types::AircraftState::default(); // read-only here
let mut controls = CockpitControls::new();

// A pointer event at normalised (0.12, 0.10) on the overhead panel:
if let Some(action) = hit_test("overhead", 0.12, 0.10) {
    cockpit.apply_action(action, &mut state, &mut controls).unwrap();
    assert!(controls.switches.battery_master);
}
```

`apply_action` mutates only (a) the passed `CockpitControls`, and (b) this
`Cockpit`'s own telemetry counters. `state` is accepted for interface symmetry
and read-only context; it is **never** written. Non-finite or out-of-range
payloads are sanitised by clamping rather than rejected, so input handling
cannot panic; the `Result` is currently always `Ok` and is reserved for future
validation.

## Normalised coordinate space

Each `Panel` covers `[0, 1] × [0, 1]`, with `(0, 0)` at its top-left and
`(1, 1)` at its bottom-right, independent of pixel size. Each `Switch` has a
centre `(x, y)` and full-extent `(width, height)` in the same units.
`hit_test` returns `None` for unknown panels, NaN/infinite coordinates,
coordinates outside `[0, 1]`, and points in empty space. If hotspots overlap,
the **last declared** one wins (topmost-painter order). Panel ids are
case-insensitive and tolerate a leading `/`.

Declared panels: `pfd`, `nd`, `ecam`, `fcu`, `overhead`, `pedestal`, plus an
extra `mcdu` panel so MCDU keys are reachable from pointer input too.

## Control-channel contract (the important part)

`CockpitControls` is the **only** output of this crate. It is a set of *requests*,
not a mirror of `AircraftState`. The application must copy these values into the
owning subsystems' setters at the start of the next fixed step (INTERFACES.md
§6: input changes are queued as events and consumed before the update order).
The cockpit never writes `physics.*`, `electrical.*`, `fuel.*`, `hydraulic.*`,
`gear.*`, `autoflight.*`, `nav.*`, `warnings` or `failure_active` itself.

| `CockpitControls` field(s) | Populated by `CockpitAction` | Forwarded to (owner) | State ultimately affected (written by the owner, not by cockpit) |
|---|---|---|---|
| `sidestick_roll`, `sidestick_pitch` | `Sidestick` | `fbw` / sim-core physics inputs | `physics.elevator_rad`, `physics.aileron_rad` |
| `rudder_pedal` | `RudderPedal` | `fbw` / sim-core | `physics.rudder_rad` |
| `brake_pedal_left`, `brake_pedal_right` | `BrakePedals` | hydraulics (08) / sim-core | `physics.brake[2]`, `gear.brakes` |
| `throttle_levers[2]` | `ThrottleLever` | sim-core → FFI `set_engine_control` | `physics.throttle`, `engines[]` summaries |
| `gear_lever` | `GearLever` | hydraulics (08) gear setter | `gear.position`, `gear.down_and_locked`, `physics.gear_position` |
| `flap_handle` | `FlapHandle` | fbw / sim-core flap target | `physics.flap_rad`, `physics.slat_rad` |
| `speedbrake_armed`, `speedbrake_extension` | `SpeedbrakeArm`, `SpeedbrakeExtension` | fbw / sim-core | `physics.spoiler` |
| `parking_brake_set` | `ParkingBrake` | hydraulics (08) / sim-core | `gear.parking_brake`, `physics.parking_brake` |
| `switches.battery_master`, `external_power` | `BatteryMaster`, `ExternalPower` | electrical (09) | `electrical.*` buses |
| `switches.apu_master`, `apu_start` | `ApuMaster`, `ApuStart` | electrical (09) / engines (via sim-core) | `electrical.apu_running`, `electrical.apu_gen_on` |
| `switches.engine_start_modes[2]` | `EngineStartSelector` | sim-core → FFI engine control | `engines[].starter`, `engines[].igniter`, `engines[].running` |
| `switches.main_fuel_pumps`, `center_fuel_pumps`, `apu_fuel_pump` | `FuelPump` | fuel-env (10) | `fuel.pumps_on` |
| `switches.hydraulic_pumps[4]` | `HydraulicPump` | hydraulics (08) | `hydraulic.pressure_pa` |
| `switches.air_conditioning[6]` | `AirConditioning` | fuel-env (10) pneumatics / electrical (09) | `weather`/pneumatic and bus load inputs |
| `switches.lights[12]` | `Light` | rendering / UI (read-only presentation) | none (no `AircraftState` field) |
| `fcu.selected_heading_deg`, `selected_altitude_ft`, `selected_speed_kt` | `FcuKnob` | autoflight (13) | `autoflight.selected_*` |
| `fcu.ap1_engaged`, `ap2_engaged`, `flight_director_on`, `auto_thrust_armed` and mode latches | `FcuButton` | autoflight (13) | `autoflight.engaged`, `flight_director_on`, `auto_thrust`, mode fields |
| `mcdu.scratchpad`, `active_page`, `last_key`, `last_lsk`, `pending_delete` | `McduKey` | navigation (11) / autoflight (13) FMS | `nav.route_len`, `nav.active_waypoint`, `autoflight.*` on commit |
| `active_camera` | `Camera` | rendering / UI (read-only presentation) | none |

Notes on the channel:

1. **Read-only consumers.** Lighting and camera values never mutate
   `AircraftState`; they are inputs to the renderer/UI only.
2. **MCDU commit is a no-op here.** `scratchpad` is a UI buffer. `Enter` clears
   it; the navigation/autoflight subsystem decides what a committed entry
   means. The cockpit does not cache a mutated copy of FMS state.
3. **FCU values are request values.** Defaults (`0°`, `0 ft`, `100 kt`) are
   neutral placeholders, not aircraft state. The app should seed them from
   `state.autoflight` on start if it wants a synchronized display; this crate
   never reads-and-caches that field during `apply_action`.
4. **AP1/AP2 are mutually exclusive** when selected through `FcuButton`.
5. **Hydraulic engine-driven pumps are exposed as switches** as a deliberate
   simplification; the owning hydraulics subsystem may ignore the request when
   its engine is not running.

## Valid ranges and detents (clamped on input)

- Sidestick / rudder pedal: `[-1, 1]`. Brake pedals / throttle levers / speedbrake
  extension: `[0, 1]`.
- Gear lever: `Up` or `Down` only.
- Flap handle: `D0`, `D1`, `D2`, `D3`, `Full` only; `next()`/`prev()` saturate.
  These are handle detents, **not** verified aerodynamic flap angles.
- Engine start selector: `Off → Crank → Start → Ignition`, saturating at ends.
- FCU: heading `[0, 359]°` (1° per step), altitude `[0, 41 000] ft` (100 ft per
  step), speed `[100, 400] kt` (1 kt per step).
- MCDU line-select keys clamp to `1..=6`; scratchpad holds at most 24 chars.

## Fidelity and limitations

- This is an **abstract interaction layer**. There are no Cockpit airframe
  dimensions, no calibration of real switch forces, and no visual assets.
- Panel hotspot positions are approximate layout conveniences for the renderer,
  not an exact A320 panel drawing. They are data and can be re-skinned without
  touching the interaction model.
- The light state (`Off`/`Dim`/`Bright`) is a switch position, not a photometric
  model.
- The `Subsystem::update` implementation only advances a deterministic tick
  counter: the cockpit is an event/input source and has no time-based dynamics.
- No performance numbers are claimed or invented.

## Tests

`cargo test -p cockpit` covers: hit testing at every declared hotspot centre,
invalid coordinate handling, layout-table well-formedness, all switch toggles,
flap detents, gear transitions, FCU knob clamping (including `i32::MIN/MAX` and
NaN), FCU button latching/exclusivity, MCDU scratchpad/page keys, camera
switching, direct-control clamping, the "never writes `AircraftState`"
invariant, and extreme-payload no-panic guarantees.
