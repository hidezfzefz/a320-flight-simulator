# sim-core — deterministic simulation engine

Owner: AGENT 03. This crate implements the fixed-step engine, event bus,
replay hashing, flight persistence, and the Rust↔C++ physics bridge for the
A320 simulator. It owns only `rust/sim-core/**`.

## Contents

| Module | Purpose |
|---|---|
| `stepper` | `FixedStepper`, `TimeScale` — accumulator, pause, 0.25/0.5/1/2/4 time scales |
| `events` | `EventBus<T>`, timestamped `Event<T>`, `EngineControl` events |
| `replay` | `ReplayRecorder`, canonical FNV-1a state hashes, `verify_replay` |
| `persistence` | `SavedFlight` and std-only, bit-exact JSON save/load |
| `physics` | `PhysicsDriver` — owns `a320_ffi::FlightModel`, calls `a320_step` |
| `clock` | `ClockSubsystem` — optional deterministic `Subsystem` clock |

## Fidelity

**sim-core contains no flight-dynamics model of its own.** All forces,
moments, engine spool dynamics and ground contact come from the C++ library
through the frozen `a320_ffi` C ABI (ABI version 1). Its numeric values are
documented engineering estimates, not verified aircraft data; see
`cpp/include/a320_ffi.h`, `docs/data-sources/PERFORMANCE.md` and the README of
the C++ module owners. The seed integrator is semi-implicit Euler at 120 Hz
with clamped rates; that is a stability-oriented approximation, not a
certified flight model.

What sim-core adds is orchestration fidelity:

* Fixed physics step of **1/120 s** (`DEFAULT_DT`). `dt` validation enforces
  the C++ ABI limit `(0, 0.1]`.
* `PhysicsDriver` copies Rust-owned gear inputs into the C++ transfer buffer,
  calls `a320_step` exactly once per step, then mirrors engine and gear outputs
  back into `AircraftState`. Fuel/starter/igniter commands are forwarded
  through `a320_set_engine_control` and can arrive as `EngineControl` events.
* The subsystem order in INTERFACES.md §6 is the orchestrator's responsibility;
  sim-core supplies the step-9 bridge and the clock helper.

## Determinism guarantees

1. **No wall clock, no randomness, no global mutable state.** Every time value
   is supplied by the caller (`real_dt`, `env.dt`, `EventBus::set_time_s`).
2. **Fixed-point-style stepping:** the accumulator adds `real_dt * time_scale`
   and subtracts whole `dt` values one at a time. Identical input sequences
   produce identical per-call step counts and identical accumulated state.
   Step order is the order in which the caller's closure is invoked.
3. **Pause is lossless with respect to reproducibility** (though not time):
   while paused, `advance` returns 0 and discards the supplied `real_dt`. Two
   runs with the same pause commands behave identically.
4. **Time scales are exact** (0.25, 0.5, 1, 2, 4) and are discrete; unsupported
   values are rejected rather than rounded.
5. **Event delivery is ordered:** events FIFO by monotonic `seq`, subscribers
   in registration order. Timestamps are metadata and never reorder events.
6. **Save/load is bit-exact:** every `f64` is serialized as the 16 hex digits
   of `f64::to_bits()` and restored with `f64::from_bits()`. `-0.0`, subnormals,
   infinities and NaN payloads survive. The format is versioned
   (`schema_version = 1`).
7. **Replay hashes are bit-exact:** FNV-1a 64-bit over all state fields in
   declaration order, with every `f64` contributing its raw little-endian
   IEEE-754 bits. `verify_replay` compares step index, simulated time (as
   bits) and state hash for each frame.

The hash algorithm is fixed: FNV-1a offset basis `0xcbf29ce484222325`, prime
`0x100000001b3`, byte-wise XOR-then-multiply modulo 2^64. Changing the field
order or encoding is a format change and requires a schema/version bump.

## Limitations and explicit approximations

* **Replay is verification, not rewind.** `ReplayRecorder` stores hashes (and
  step/time metadata), not full states or input streams. It can prove that two
  runs with identical inputs diverged or matched bit-for-bit, but cannot
  reconstruct a historical state.
* **FNV-1a is not collision resistant** and is a diagnostic tool only. Do not
  use it for security or integrity guarantees.
* **Catch-up guard:** `FixedStepper` caps steps per `advance` call (default
  240). If a call hits the cap, leftover accumulator is clamped to one call's
  worth of time; extremely long stalls therefore drop simulation time. This
  is deterministic. Use `set_max_steps_per_advance(0)` to disable the cap.
* **`real_dt` accumulation is ordinary IEEE-754 arithmetic**, so splitting a
  second into different frame deltas can change the step count by ±1. Two runs
  feeding the *same* sequence are identical.
* **Engine controls are discrete estimates.** The current C++ engine model
  lights off after roughly 8 s of starter+fuel+igniter and then accelerates
  toward idle over ~18 s using first-order spool filters with estimated
  constants; no FADEC logic is modelled here.
* **Gear `down_and_locked`** is mirrored from the C++ `contact` bitmask only
  when contact is non-zero; hydraulics remains authoritative for gear geometry
  and may overwrite those flags on the next step.
* **PhysicsDriver does not write `AircraftState::t`.** Time ownership stays
  with the orchestrator (or the optional `ClockSubsystem`) to avoid multiple
  increments per step.
* **No threading:** `FlightModel` is not `Sync`; the driver is intended for a
  single simulation thread. No subsystem may cache a mutated copy of a field
  another subsystem owns (INTERFACES.md §5).

## Tests

Run with:

```sh
cargo test -p sim-core
```

Coverage includes accumulator determinism, pause/time-scale behaviour,
event ordering, bit-exact save/load and replay hashes, two identical physics
runs producing identical replay hashes, finite engine outputs after stepping,
and invalid-`dt` rejection. Physics tests link the C++ static library via
`a320-ffi`'s `build.rs`, so CMake and a C++17 toolchain are required.
