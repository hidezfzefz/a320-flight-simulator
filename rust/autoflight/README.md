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
  according to `state.autoflight.engaged`.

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

- `APPR` selection arms `LOC` + `G/S`; each captures separately.
- `NAV` arms on selection and activates once a valid active waypoint exists.
- `V/S` climbing/descending toward the FCU altitude triggers `ALT*` when the
  aircraft will cross the target within a 6 s look-ahead (min 30 ft), then
  `ALT` hold inside 20 ft and 150 ft/min.
- `FLARE` arms at 50 ft AGL on `G/S` and activates at 20 ft AGL.

`HDG` and `ALT` select directly to active (no arming delay), as on the FCU.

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
   alignment with the FCU heading surrogate; `G/S` uses a fixed 3° path with a
   ground-speed feed-forward. No real deviation, no glideslope intercept
   geometry and no autoland/roll-out.
3. **No radio altimeter** field: flare uses altitude minus
   `physics.ground_elevation_m` as AGL.
4. **Thrust model is linear** in speed error; no N1 limiting, thrust
   derating/FLEX/TOGA scheduling, wind shear or gust protection.
5. **Elevator->vertical-speed plant** is not modelled here; the FBW/control
   path is responsible for turning commanded attitude into surface deflection.
6. **No speed protection / alpha protection / overspeed recovery** (FBW
   owns those). No FCU "managed speed" schedules.
7. Selected heading/altitude/speed values are authoritative inside this
   module and written into `ApState` every step.

## Tests

`cargo test -p autoflight` covers: AP power/attitude/ground guards, ALT* capture
then ALT hold with monotone altitude, HDG roll sign/magnitude/clamping,
overshoot-free closed-loop heading and altitude convergence, A/THR response and
limits, setter validation, FMA string/mode-code agreement, NAV bearing tracking
and bit-for-bit deterministic repeatability.
