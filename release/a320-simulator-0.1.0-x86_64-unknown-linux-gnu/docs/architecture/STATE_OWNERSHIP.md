# State ownership (v1.0)

Companion to `INTERFACES.md`. Ownership is by **write authority**; any
subsystem may read any field.

## A320PhysicsState (the FFI transfer buffer)

Defined once in `cpp/include/a320_ffi.h` and mirrored byte-for-byte by
`sim_types::A320PhysicsState`. There is no second copy of the physics state.

| Block | Written by | When |
|---|---|---|
| Kinematics seed (position, velocity, uvw, quat, pqr) | sim-core, from Rust state | before `a320_step` |
| Mass / CG / inertia | fuel-env produces a recommendation, sim-core applies | before `a320_step` |
| Control deflections (elevator, aileron, rudder, spoiler, flap, slat) | fbw / autoflight via sim-core | before `a320_step` |
| Powerplant levers & gear/brake/steering | cockpit controls -> hydraulics/electrical -> sim-core | before `a320_step` |
| Environment (rho, T, p, a, wind, turbulence, ground elevation) | weather + world via sim-core | before `a320_step` |
| Integrated kinematics (position, velocity, quat, pqr) | C++ `a320_step` | during step |
| Derived aerodynamics (qbar, alpha, beta, tas, eas, mach, forces, moments) | C++ aerodynamics | during step |
| Engine outputs (N1, N2, EGT, fuel flow, thrust, oil, vibration, running) | C++ engine model | during step |
| Ground outputs (accel, compression, wheel speed, g-load, contact, on_ground) | C++ ground model | during step |

## AircraftState (Rust orchestration view)

`AircraftState.physics` **is** the FFI struct, not a copy. Summaries are
projections of C++ outputs for systems that should not reach across the FFI.

| Field | Write owner |
|---|---|
| `t` | sim-core clock |
| `engines[]` | sim-core (projects `physics.n1/n2/...`) |
| `electrical` | electrical (AGENT 09) |
| `fuel` | fuel-env (AGENT 10) |
| `hydraulic` | hydraulics (AGENT 08) |
| `gear` | hydraulics (AGENT 08) |
| `autoflight` | autoflight (AGENT 13) |
| `nav` | navigation (AGENT 11) |
| `weather` | weather (AGENT 17) |
| `warnings`, `failure_active` | sim-core aggregator |

## Control channel

`rust/cockpit` owns `CockpitControls`, a set of *user intents* (switch
positions, lever detents, knob values). It does not write system state
directly. The app forwards each intent to the owning subsystem's setter at the
start of the next fixed step:

```
CockpitControls -> electrical::set_apu_master / set_apu_start
                -> hydraulics::set_gear_lever / set_brake / set_parking_brake
                -> fbw::set_sidestick / set_rudder
                -> autoflight::set_selected_* / set_ap_engaged
                -> weather/world setters (through flight setup)
```

This keeps a single writer per state field and makes every interaction
testable without rendering.
