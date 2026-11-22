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

## Tests

`cargo test -p hydraulics` covers pressure availability with/without engines,
electric/APU pump dependency, PTU transfer, gear extension/retraction timing,
gear stall without pressure, anti-skid reduction, parking-brake override,
failure propagation and invalid-`dt` rejection. Integration tests
`tests/parked_ground.rs` and `tests/crosswind_roll.rs` drive the real C++
ground model through `a320-ffi` (parked height stability and 8 kt crosswind
bank restraint). See the final agent report for which tests actually ran and
passed in this build.
