//! # input-audio
//!
//! Input mapping and the sound-event architecture for the A320 simulator.
//!
//! **Scope / honesty note:** this crate does not read OS input devices and
//! does not play audio. It maps caller-supplied raw axes, buttons and keys into
//! an abstract [`ControlState`], and turns state/control transitions into
//! [`SoundEvent`]s that a mixer consumes. The only mixer implementation here is
//! [`NullAudio`], which records events in memory for tests and headless runs.
//! See `README.md` for the fidelity statement and the planned real backend.
//!
//! The design is deterministic and `std`-only: no randomness, no wall-clock
//! reads and no global mutable state.

#![forbid(unsafe_code)]

pub mod audio;
pub mod input;
mod json;

pub use audio::{AudioEventQueue, AudioMixer, AudioSystem, NullAudio, SoundEvent};
pub use input::{
    calibrate_axis, calibrate_throttle, deadzone, exponential, Action, AxisCalibration,
    AxisCalibration as Calibration, Binding, ControlState, InputMapper, InputSource,
    MOUSE_AXIS_COUNT, NOMINAL_DT, THROTTLE_RATE_PER_S,
};

use sim_types::{AircraftState, Environment, SimError, Subsystem};

/// Stable module identifier used by the application/telemetry layer.
pub fn module_name() -> &'static str {
    "input-audio"
}

/// Aggregates the input mapper and the audio event pipeline.
///
/// The application feeds input with [`InputAudio::apply_raw`], reads the
/// resulting [`ControlState`] with [`InputAudio::control_state`], and calls
/// `Subsystem::update` once per step (or at frame rate) to drain sound events.
pub struct InputAudio {
    mapper: InputMapper,
    audio: AudioSystem,
    control: ControlState,
}

impl Default for InputAudio {
    fn default() -> Self {
        Self::new()
    }
}

impl InputAudio {
    pub fn new() -> Self {
        Self {
            mapper: InputMapper::default(),
            audio: AudioSystem::default(),
            control: ControlState::default(),
        }
    }

    /// Build with a specific mixer backend.
    pub fn with_mixer(mixer: Box<dyn AudioMixer>) -> Self {
        let mut this = Self::new();
        this.audio = AudioSystem::new(mixer);
        this
    }

    pub fn mapper(&self) -> &InputMapper {
        &self.mapper
    }

    pub fn mapper_mut(&mut self) -> &mut InputMapper {
        &mut self.mapper
    }

    pub fn control_state(&self) -> &ControlState {
        &self.control
    }

    pub fn control_state_mut(&mut self) -> &mut ControlState {
        &mut self.control
    }

    pub fn audio(&self) -> &AudioSystem {
        &self.audio
    }

    pub fn audio_mut(&mut self) -> &mut AudioSystem {
        &mut self.audio
    }

    /// Apply one frame of raw input and queue any resulting one-shot cues.
    pub fn apply_raw(&mut self, axis_values: &[f64], buttons: &[bool], keys: &[char]) {
        let before = self.control;
        self.mapper
            .apply_raw(axis_values, buttons, keys, &mut self.control);
        self.audio.notify_control_changes(&before, &self.control);
    }
}

impl Subsystem for InputAudio {
    fn name(&self) -> &'static str {
        module_name()
    }

    /// Forward queued events to the mixer and clear consumed one-shot flags.
    /// Reads `state` only; never writes it.
    fn update(&mut self, state: &mut AircraftState, env: &Environment) -> Result<(), SimError> {
        let result = self.audio.update(state, env);
        self.control.clear_edges();
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn module_name_is_stable() {
        assert_eq!(module_name(), "input-audio");
        let mut unit = InputAudio::new();
        assert_eq!(Subsystem::name(&unit), "input-audio");
        let env = Environment {
            dt: 1.0 / 120.0,
            time_of_day_s: 0.0,
            sea_level_pressure_pa: 101325.0,
            sea_level_temperature_k: 288.15,
        };
        let mut state = AircraftState::default();
        assert!(unit.update(&mut state, &env).is_ok());
    }

    #[test]
    fn input_audio_queues_click_on_toggle_and_clears_edges() {
        let mut unit = InputAudio::new();
        unit.apply_raw(&[], &[], &['p']);
        assert!(unit.control_state().parking_brake);
        assert_eq!(unit.audio().queue().len(), 1); // click for parking brake toggle
        let env = Environment {
            dt: 1.0 / 60.0,
            time_of_day_s: 0.0,
            sea_level_pressure_pa: 101325.0,
            sea_level_temperature_k: 288.15,
        };
        let mut state = AircraftState::default();
        unit.update(&mut state, &env).unwrap();
        assert!(unit.control_state().parking_brake);
        assert!(unit.audio().queue().is_empty());
        // No further click if nothing changes.
        unit.apply_raw(&[], &[], &[]);
        assert!(unit.audio().queue().is_empty());
    }
}
