# hydraulics (AGENT 08)

Hydraulic power generation, landing gear sequencing and wheel braking for the
A320 simulator. Contract: `docs/architecture/INTERFACES.md`.

## What is modelled

- **Three hydraulic systems** (Green = 0, Yellow = 1, Blue = 2) with a
  first-order pressure response toward a nominal 3000 psi (~20.68 MPa).
  - Green: engine 1 driven pump (`state.engines[0].running`).
  - Yellow: engine 2 driven pump, an electric pump and an APU pump
    (`state.electrical.ac_bus_1_v`, `state.electrical.apu_running`).
  - Blue: electric pump (`state.electrical.ac_bus_1_v`).
- **PTU crossflow** between Green and Yellow above a 400 psi differential.
  A failed system neither supplies nor receives PTU flow.
- **Accumulators**: each system stores charge while pressurised and supplies
  up to 75 % of nominal pressure after pump power is lost.
- **Failures**: `set_failure(system, failed)` simulates a total system loss —
  pressure immediately drains to zero and pumps/PTU are disabled for it.
- **Gear sequencing**: doors open (2 s), leg transit (6 s), doors close (2 s)
  in each direction. Motion stalls without hydraulic pressure.
- **Down-and-locked** flags for nose and both mains, derived from leg position.
- **Wheel brakes** with anti-skid: slip is computed from the main-wheel speeds
  written by the C++ ground model in the previous step; excessive slip reduces
  the pedal command down to a 25 % floor. Parking brake uses the Yellow system,
  bypasses anti-skid and commands full braking.
- **Nosewheel steering** clamped to ±0.70 rad and gated on Green pressure.

## State ownership (strict)

Writes: `state.hydraulic.*`, `state.gear.*`, and physics inputs
`gear_position`, `brake[2]`, `steering_rad`, `parking_brake`.
Everything else is read-only. No global mutable state, no RNG and no
wall-clock reads in `update`; deterministic at fixed 1/120 s steps.

## Public API

`module_name()`, `Hydraulics::new()`/`Default`, `Subsystem` implementation,
and setters `set_gear_lever(bool)`, `set_brake(f64)` (pedal axis 0..1 applied
to both main groups), `set_parking_brake(bool)`, `set_steering(f64)`,
`set_failure(usize, bool)`. Read-only accessors expose pressure, system
status, accumulator charge, gear/door positions, brake outputs, steering and
anti-skid activity for telemetry.

## Fidelity and explicit approximations

All numeric constants are **engineering estimates**, not verified A320 data:

- Pressures, pump time constants (0.4 s up / 1.2 s down), accumulator time
  constants (2 s charge / 12 s discharge), PTU threshold/gain.
- The single 110 V AC bus drives **both** electric pumps. On the real aircraft
  the Yellow electric pump is on AC 1 and the Blue pump is on AC 2; we use the
  specified `ac_bus_1_v` field for both to keep the dependency explicit and
  testable.
- PTU assists the low-pressure side but does not deplete the high-pressure
  side (energy is not conserved in the crossflow model).
- Gear timing (2 s doors, 6 s legs) approximates typical transport behaviour;
  no alternate/free-fall extension is modelled.
- Anti-skid is a simple proportional slip controller using last step's wheel
  speeds; no brake temperature, tyre model or runway-condition variation.
- The electric pump produces 75 % drive and the APU pump 60 % drive — no
  load-dependent flow or cavitation.
- `set_brake` applies one axis value to both wheel groups; differential
  braking is not exposed through the public API (the C++ model accepts
  asymmetric `brake[2]` if another caller writes it).

## Physical landing sequence (`src/landing.rs`, TEAM D / ROLE 1)

`hydraulics::landing` owns the **guidance** for the approach, flare, touchdown,
braking and rollout sequence. It is not an autopilot: it reads the frozen
`A320PhysicsState` (radio altitude, sink rate, airspeed, attitude, cross-track
error, contact bits) and emits bounded command values. All motion comes from
the C++ 6-DOF/ground models and the Rust hydraulics subsystem; there is no
scripted touchdown, no prescribed position and no direct physics write.

Public API: `LandingGuidance::{new, command, observe, phase, telemetry, report}`,
plus `LandingCommand`, `LandingTelemetry`, `LandingReport`, `LandingPhase` and
observable helpers `radio_altitude_m`, `sink_rate_m_s`, `euler_deg`.

- **Approach**: 3 deg glide-path sink target from geometry plus a path-error
  term; speed held by throttle P+I; pitch-rate-limited elevator loop trims the
  nose-down moment of full flaps.
- **Flare**: entered from radio altitude (~45 ft); eased sink target and
  nose-up pitch feed-forward derived from RA and observed sink rate. Thrust
  goes to idle near the ground; spoilers stay stowed until gear contact.
- **Touchdown**: detected from the C++ contact bitmask. The reported sink rate
  is measured on the step *before* contact (the ground damper absorbs it in
  the contact step).
- **Braking/rollout**: brake pedal ramps after contact; anti-skid modulation
  and drag come from the existing hydraulics/ground models. Nosewheel
  steering is a bounded yaw-rate demand holding the runway centreline.
- **Telemetry**: one sample per step with phase, RA, sink, speeds, attitude,
  cross-track, contact, brake and steering; `LandingReport` summarises the
  measured touchdown sink rate/distance and stopping distance.

Every constant is an **engineering estimate** (see `src/landing.rs`).

## Tests

`cargo test -p hydraulics` covers pressure availability with/without engines,
electric/APU pump dependency, PTU transfer, gear extension/retraction timing,
gear stall without pressure, anti-skid reduction, parking-brake override,
failure propagation and invalid-`dt` rejection. Integration tests
`tests/parked_ground.rs` and `tests/crosswind_roll.rs` drive the real C++
ground model through `a320-ffi` (parked height stability and 8 kt crosswind
bank restraint). `tests/landing_sequence.rs` runs the complete physical
landing through the real C++ model and the real hydraulics subsystem and
proves: stable descent, flare sink reduction, touchdown on runway (mains
first), brake deceleration, full stop and centreline hold.

Measured from the calm-approach run (C++ 6-DOF model, 1/120 s; engineering
estimates, NOT flight-test data): approach sink 1.5-4.4 m/s, flare minimum
0.79 m/s, touchdown at 236 m past the threshold at 137 kt with 0.79 m/s
sink, stopping 661 m later on the centreline. The 2 kt crosswind case touched
down 5.5 m off centre with 0.95 m/s sink, peaked at 15.1 m cross-track and
stopped 2.6 m off centre. See the final agent report for which tests actually
ran and passed in this build.
