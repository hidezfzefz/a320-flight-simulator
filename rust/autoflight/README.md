# autoflight (Agent 13)

Flight director (FD), autopilot (AP), autothrust (A/THR), FMA mode arming and a
minimal FMS for the A320 simulator. Rust-only, `#![forbid(unsafe_code)]`,
`std`-only, no global state, no wall-clock reads, no randomness. Deterministic
and safe at a fixed 1/120 s step.

## Contract

- Owns `state.autoflight` (`sim_types::ApState`) and writes only that struct.
- Reads `state.electrical`, `state.physics`, `state.nav`.
- Called in step 6 of the mandatory update order (after electrical/FBW,
  before navigation). `nav.*` therefore reflects the previous step.
- `Subsystem::update` recomputes effective engagement and mode transitions,
  caches the guidance outputs for telemetry and writes the `ApState` summary.
- The control path calls `Autoflight::guidance(state)` for
  `(target_roll_rad, target_pitch_rad, target_throttle)` and applies it
  according to `state.autoflight.engaged`. Target attitudes are turned into
  FBW rate-demand sticks by the public, disclosed adapter
  `autoflight::attitude_to_fbw_stick(state, target_roll_rad, target_pitch_rad)`
  (returns `(pitch_stick, roll_stick)`, bounded to `AP_STICK_LIMIT`).
- FCU mode buttons are forwarded through `apply_fcu_latches(FcuModeLatches)`;
  see the mode-latch contract below.

## Mode-latch contract (C2 APPR integration)

`cockpit::CockpitControls::fcu` holds the FCU mode buttons as **level latches**.
A held `heading_mode` / `altitude_hold` therefore reads `true` on *every* step:
calling a selector from the level would repeatedly re-select HDG / ALT and
silently kick out a captured `LOC` / `G/S`. The contract enforced by this crate
is:

1. **Rising edges only.** Forward latch *levels* once per step via
   `Autoflight::apply_fcu_latches(FcuModeLatches { .. })`. It applies a mode on
   the `false -> true` edge; a held latch returns `LatchOutcome::NoEdge`. The
   previous latch word is stored inside `Autoflight` (no global state).
2. **Captured approach axes are sticky.** A rising HDG latch cannot replace a
   captured `LOC`; a rising ALT latch cannot replace captured `G/S` / `FLARE`.
   `apply_fcu_latches` reports `LatchOutcome::SuppressedByApproachCapture`.
   As defence in depth, the raw `select_heading()` / `select_alt_hold()`
   selectors also return `false` without changing state when their axis is
   captured, so naive level forwarding cannot undo a capture either.
3. **Leaving approach is deliberate.** `Autoflight::release_approach()` clears
   captured and armed approach modes; a subsequent FCU rising edge can then
   select HDG / ALT. Falling `APPR` / `LOC` latches only cancel *arms*
   (`cancel_approach`), never a captured mode.
4. **Other modes unchanged.** `NAV`, `V/S` and the value knobs keep their
   existing explicit-selector semantics. Non-latch cockpit actions must still
   go through `CockpitAction -> CockpitControls -> Autoflight` setter.

Integration mapping for the principal (`Simulator::forward_controls`):

```rust
let fcu = self.controls.fcu;
self.autoflight.request_ap(fcu.ap1_engaged || fcu.ap2_engaged);
self.autoflight.request_fd(fcu.flight_director_on);
let _ = self.autoflight.set_selected_heading_deg(fcu.selected_heading_deg);
let _ = self.autoflight.set_selected_altitude_ft(fcu.selected_altitude_ft);
let _ = self.autoflight.set_selected_speed_kt(fcu.selected_speed_kt);
let _outcome = self.autoflight.apply_fcu_latches(autoflight::FcuModeLatches {
    heading_mode: fcu.heading_mode,
    altitude_hold: fcu.altitude_hold,
    nav_mode: fcu.nav_mode,
    approach_armed: fcu.approach_armed,
    loc_armed: fcu.loc_armed, // app does not forward LOC yet
});
```

The frozen `rust/app/src/simulation.rs` currently uses its own `prev_fcu_*`
edge flags and an inline copy of the stick adapter; this contract is the
documented API those two pieces should call when the principal integrates it.

## Experimental APPR demo entry point (C2)

`Autoflight::approach_summary(&AircraftState) -> autoflight::ApproachSummary`
is the read-only telemetry entry point for an APPR demonstration. It returns,
in one snapshot: the mandatory `APPR_DEMO_LABEL`
(`"EXPERIMENTAL APPR DEMO (surrogate; no ILS/RA)"`), AP engagement, active and
armed modes, `loc_captured` / `gs_captured`, whether the surrogate would capture
now, the exact `ApproachSurrogate` inputs, altitude/AGL/vertical speed/ground
speed and the last AP attitude/throttle targets. `ApproachSummary::captured()`,
`fma_parts()` and `is_experimental_demo()` are display helpers. The method
writes nothing, so it is safe at frame rate; callers must show `label` next to
the data so the surrogate is never presented as an ILS approach
(`PHASE4_INTERFACES.md` §3).

`rust/autoflight/tests/appr_demo.rs` contains
`experimental_appr_demo_holds_captured_loc_gs_for_five_minutes`: 36 000 fixed
steps (300 s) with held HDG/ALT latches, asserting `LOC` + `G/S` capture and
consistent telemetry throughout. It uses the **existing** route-based 3°
surrogate and a documented test-only kinematic plant (constant ground speed,
first-order vertical response); 100 kt and a 14 NM start keep the surrogate
airborne for five minutes. This is a mode/telemetry regression, **not** a flight
test, an ILS approach or a performance claim. The full C++ closed-loop capture
tests remain the short (20–40 s) ones in `tests/approach_fbw_loop.rs`.

## Engagement rules

- **AP** engages only with electrical power, a finite/normalized attitude with
  bounded roll/pitch, and not on the ground. This matches the A320 restriction
  that the AP cannot be engaged on the ground (documented deviation: unlike
  some implementations, no on-ground AP engagement exception is provided).
- **FD** requires electrical power but is permitted on the ground.
- **A/THR** requires electrical power; it may run with the AP off.
- Loss of any AP prerequisite drops all active and armed modes immediately.

## Modes

Lateral: `HDG`, `NAV`, `LOC`, `APPR` (armed). Vertical: `ALT`, `V/S`, `ALT*`
(FCU altitude capture), `G/S` (glide), `FLARE`. Codes are stable `u8` values
exported as `LAT_*` / `VERT_*`; `lateral_mode_name` / `vertical_mode_name`
decode them for instruments. `Autoflight::fma()` returns e.g. `NAV ALT*`.

Explicit armed → active transitions implemented:

- `FcuButton::Approach` → `select_approach()` arms `APPR` (LOC) laterally and
  `G/S` vertically. Captures are **independent**: each mode moves from armed
  to active in `update_modes` on a later step. Selectors are idempotent while
  the cockpit latch is on, so a captured mode is not silently re-armed.
- `FcuButton::Loc` → `select_loc()` arms LOC **only** (no G/S). The setter is
  exposed here; the app's FCU forwarding does not yet include the LOC button
  (see integration needs in the final report).
- `NAV` arms on selection and activates once a valid active waypoint exists.
- `V/S` climbing/descending toward the FCU altitude triggers `ALT*` when the
  aircraft will cross the target within a 6 s look-ahead (min 30 ft), then
  `ALT` hold inside 20 ft and 150 ft/min.
- `FLARE` arms at 50 ft AGL on `G/S` and activates at 20 ft AGL.

`HDG` and `ALT` select directly to active (no arming delay), as on the FCU,
unless their axis is captured by an approach mode — see the mode-latch contract
above. `ApproachSurrogate::evaluate()` (see `src/approach.rs`) is a read-only helper
that exposes the exact capture inputs for telemetry and tests; it never writes
state.

## APPR / LOC / G-S capture surrogate (no ILS state exists)

`sim_types::NavState` has no localizer/glideslope deviation, and
`AircraftState` has no ILS receiver or radio altimeter. The capture path uses
these explicitly documented, simulator-only surrogates:

| Quantity | Surrogate | Constants |
|---|---|---|
| LOC course | FCU selected heading; error measured against `nav.track_deg` when moving (>30 kt), else `nav.heading_true_deg`, else quaternion heading | capture ≤ 15° |
| G/S geometry (preferred) | Active FMS waypoint = threshold surrogate. `nav.latitude_deg/longitude_deg` give range; altitude minus `physics.ground_elevation_m` gives AGL height; path angle = `atan(height / (range × 6076.1155 ft/NM))` compared with 3° | range 0.5–15 NM, bearing within 45°, path within ±2° of 3°, descending |
| G/S fallback (no route leg) | Descending within 1500 ft of the FCU selected altitude | ≤ 1500 ft |

This is **not** an ILS approach: there is no deviation needle, no intercept
geometry, no localizer width, no glideslope capture from below/above logic and
no autoland. When G/S is active, vertical guidance keeps the documented
3° ground-speed feed-forward; the geometry surrogate is used for
arming/capture and telemetry, not as a deviation correction. LOC guidance uses
the same course surrogate with the existing `K_BANK_LOC` gain and 20° bank
limit.

## Guidance and gains

All gains live in `src/guidance.rs` with units in their names/comments.

- Roll = clamp(`K` × heading/bearing error − roll-rate damping, ±25° / ±20° for
  LOC). `K = 1.5` (HDG), `1.8` (NAV), `2.0` (LOC), rad/rad.
- Pitch = clamp(flight-path feed-forward + `6e-5` rad per ft/min of vertical
  speed error + flare bias − pitch-rate damping, ±10° / ±5° in flare).
- ALT hold requests ±2000 ft/min; ALT* limits capture to ±800 ft/min.
- A/THR = clamp(`0.55 + 0.008 × (V_target − V) [kt]`, idle 0.05, thrust limit).
  Below-target speed increases throttle; invalid targets are rejected by the
  setters and non-finite inputs are mapped to safe values.

Outputs are finite and bounded; convergence tests run in closed loop to verify
no overshoot.

## FMS approximation

`NavState` only exposes a route length and an 8-byte active-waypoint id, not
coordinates. `Autoflight::set_route` therefore supplies this module's own
lightweight waypoint list; `active_waypoint[0]` is used as a zero-based index
(or the 8-byte id is matched as a fallback). NAV steers the initial great-circle
bearing to that waypoint. No ARINC 424 leg types, no fly-by/fly-over turns, no
offsets, no approach procedures.

## Explicit approximations / limitations

1. **No proprietary Airbus guidance laws.** Gains and capture logic are
   hand-tuned for this simulator and are not FMA-certified behaviour.
2. **No ILS receiver state** in `AircraftState`: LOC captures on course
   alignment with the FCU heading/NavState track surrogate; `G/S` captures on
   the documented route-geometry surrogate (or FCU-altitude fallback when no
   route is loaded) and uses a fixed 3° path with a ground-speed feed-forward.
   No real deviation, no glideslope intercept geometry and no autoland/roll-out.
3. **No radio altimeter** field: flare uses altitude minus
   `physics.ground_elevation_m` as AGL. The threshold elevation is therefore
   also a surrogate, not an ILS/radio-altimeter datum.
3a. The route surrogate needs an active waypoint supplied through
   `set_route()` *and* `NavState::active_waypoint/route_len` from navigation.
   The current integrated app does not load one, so in-app APPR uses the FCU
   altitude fallback. The closed-loop tests load the route explicitly.
4. **Thrust model is linear** in speed error; no N1 limiting, thrust
   derating/FLEX/TOGA scheduling, wind shear or gust protection.
5. **Elevator->vertical-speed plant** is not modelled here; the FBW/control
   path is responsible for turning commanded attitude into surface deflection.
6. **No speed protection / alpha protection / overspeed recovery** (FBW
   owns those). No FCU "managed speed" schedules.
7. Selected heading/altitude/speed values are authoritative inside this
   module and written into `ApState` every step.
8. The five-minute APPR demo uses a test-only kinematic plant, not the C++
   integrator; its 100 kt / 14 NM start is a demonstration setup, not
   performance data, and there is no autoland or touchdown phase.

## Tests

`cargo test -p autoflight` covers: AP power/attitude/ground guards, ALT* capture
then ALT hold with monotone altitude, HDG roll sign/magnitude/clamping,
overshoot-free closed-loop heading and altitude convergence, A/THR response and
limits, setter validation, FMA string/mode-code agreement, NAV bearing tracking
and bit-for-bit deterministic repeatability. New coverage:

- `src/approach.rs` unit tests: geometric 3° path capture, rejection when far
  from the path or pointing away from the threshold, and the FCU-altitude
  fallback when no route leg is active.
- `tests/approach_fbw_loop.rs`: **closed-loop** arm→capture tests through the
  real `fbw::FlyByWire` command path and the C++ `sim_core::PhysicsDriver`.
  Inputs enter as `CockpitAction` → `CockpitControls` → autoflight setters; the
  AP's target attitudes are converted to FBW rate-demand sticks by the
  disclosed `attitude_to_fbw_stick` adapter (same constants as the app). There
  are **no direct physics writes in the loop** — only FBW surface writes and
  the physics integrator. Tests assert arming, LOC/G/S capture order through
  FLARE, finite/bounded flight, LOC-only arm never capturing G/S, the
  no-route fallback, and that held HDG/ALT latches cannot override captured
  LOC/G/S through the full FBW + C++ loop.
- `src/latch.rs` unit tests: edge-only forwarding, suppression on captured
  axes, raw-selector defence in depth, deliberate release/reselect, falling
  edges cancelling arms only, and bit-for-bit determinism.
- `src/guidance.rs` unit tests: the exposed stick adapter matches the app's
  inline formula exactly, is bounded/damped and maps non-finite inputs to a
  centred stick.
- `src/approach.rs` demo-telemetry tests: `approach_summary()` is read-only,
  reports the experimental label and captured FMA on the geometric path, and
  reports the FCU-altitude fallback with no route leg.
- `tests/appr_demo.rs`: the **experimental five-minute demo** — 36 000 steps of
  captured LOC/G-S with held HDG/ALT latches, checked step-by-step against the
  telemetry snapshot and the route-based surrogate (test-only kinematic plant).

The AP is still **experimental**: these tests demonstrate capture and bounded
flight in this simulator, not a certified approach or a successful landing.
