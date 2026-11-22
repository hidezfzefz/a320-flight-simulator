//! # sim-core
//!
//! Deterministic fixed-step engine for the A320 simulator. This crate owns the
//! master simulation clock, the event bus, replay hashing, flight save/load,
//! and the bridge to the C++ flight model (`PhysicsDriver`).
//!
//! ## What this crate guarantees
//!
//! * **Determinism:** no wall-clock, no randomness, no global mutable state.
//!   Given the same sequence of `real_dt` inputs and the same closure,
//!   [`stepper::FixedStepper`] executes exactly the same fixed steps in the same
//!   order on every run.
//! * **Fixed-step physics:** all physics runs at `1/120 s` by default
//!   ([`stepper::DEFAULT_DT`]), regardless of display frame rate or time scale.
//! * **Bit-exact persistence:** `f64` values are stored as their IEEE-754 bit
//!   patterns in JSON strings (see [`persistence`]), so `-0.0`, subnormals,
//!   infinities and NaN payloads survive a save/load round trip.
//! * **Reproducible replay:** one FNV-1a 64-bit hash over a canonical bit-level
//!   representation of the state is recorded per step (see [`replay`]).
//!
//! ## What this crate does *not* do
//!
//! * It does not own the fixed subsystem update order (see INTERFACES.md §6);
//!   the orchestrator in `rust/app` supplies that through the closure passed to
//!   [`stepper::FixedStepper::advance`].
//! * It does not interpolate or restore full historical states during replay;
//!   replay is verification of per-step hashes from a re-run with identical
//!   inputs, not a "rewind" facility.
//! * It does not model any aerodynamics itself: all forces come from the C++
//!   library through `a320_ffi`.

#![forbid(unsafe_code)]

pub mod clock;
pub mod events;
pub mod persistence;
pub mod physics;
pub mod replay;
pub mod stepper;

pub use clock::ClockSubsystem;
pub use events::{EngineControl, Event, EventBus, SubscriberId};
pub use persistence::{load_flight, save_flight, SavedFlight, SCHEMA_VERSION};
pub use physics::{physics_outputs_finite, ControlBits, PhysicsDriver};
pub use replay::{
    hash_aircraft_state, hash_f64, verify_replay, ReplayFrame, ReplayRecorder,
};
pub use stepper::{FixedStepper, TimeScale, DEFAULT_DT, MAX_TIME_SCALES};

/// Stable module identifier used by telemetry and diagnostics.
pub fn module_name() -> &'static str {
    "sim-core"
}
