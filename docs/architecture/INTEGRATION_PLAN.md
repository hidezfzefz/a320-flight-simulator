# Integration plan (principal architect)

This file records how the finished subagent modules are wired into
`rust/app`. It is owned by the principal architect; subagents need only make
their public API stable and documented.

## Dependency direction

```
sim-types  <--  every Rust subsystem
     ^
     |
a320-ffi (links liba320_physics.a)
     ^
     |
  sim-core  (PhysicsDriver + clock)
     ^
     |
  rust/app  (orchestrator: owns subsystem instances)
```

`rust/app` may depend on all subsystem crates. Subsystem crates must not depend
on each other; cross-system effects go through `AircraftState` and the
`CockpitControls` channel described in `STATE_OWNERSHIP.md`.

## Per-step wiring (1/120 s)

1. Convert queued `CockpitAction`/`InputMapper` events into subsystem setters.
2. `weather.update(state, env)` -> writes atmosphere/wind inputs.
3. `world.elevation_at(current lat/lon)` -> `state.physics.ground_elevation_m`.
4. `electrical.update` -> bus power.
5. `fuel_env.update` -> fuel burn/CG; apply mass recommendation to physics.
6. `hydraulics.update` -> gear/brakes/steering inputs.
7. `fbw.update` -> effective control deflections.
8. `autoflight.update` -> AP modes; AP guidance forwarded to FBW inputs.
9. `navigation.update` -> lat/lon/track.
10. `PhysicsDriver::step` -> C++ `a320_step`, projects outputs into summaries.
11. `instruments.update` -> frame-rate read-only snapshot.
12. Warning aggregation from subsystem `HealthReport`s.

Frame-rate (independent of physics): `CameraRig`, `SoftwareRenderer`/future GPU
renderer, `UiState::render_menu`, `AudioEventQueue::drain`.

## Starting configurations

- **Cold & dark**: `parked()` state, all switches off, battery only.
- **Powered**: battery + GPU/APU gen on, engines off.
- **Ready for takeoff**: runway-aligned state, 14 s engine-start sequence
  completed, flaps/slats at takeoff setting, brakes held.
- **In flight**: altitude/speed/heading set, gear up, engines at idle/cruise;
  the start sequence must be completed before physics starts because the
  frozen FFI has no direct "set spool" call.

## Acceptance gate for integrating a module

- `cargo test -p <crate>` passes with real assertions.
- `module_name()` and, where applicable, `Subsystem` are implemented.
- No writes to state fields owned by another module.
- README states fidelity tier and approximations.
- `cargo build --workspace` and `cargo test --workspace` remain green.
