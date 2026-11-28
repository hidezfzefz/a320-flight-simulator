//! Sound-event architecture with a recording null backend and an optional
//! real cpal playback backend.
//!
//! The default build has **no audio assets, decoder, or OS device access**;
//! `NullAudio` only records events so higher layers and tests can verify the
//! event flow. Enable the `audio` feature to compile `CpalMixer`, a real cpal
//! 0.16 output stream fed by the deterministic [`Synth`](crate::synth::Synth).
//! Neither backend
//! changes the [`AudioMixer`] trait or the [`SoundEvent`] types.

use crate::input::ControlState;
use sim_types::{AircraftState, Environment, SimError};
use std::collections::VecDeque;

/// A discrete sound cue. Continuous sounds (engine, wind, stall) are started
/// and stopped on state transitions; short cues are one-shots.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum SoundEvent {
    EngineStart,
    EngineRunning,
    Stall,
    Overspeed,
    Warning,
    Caution,
    Click,
    Gear,
    Wind,
}

/// Backend interface kept deliberately tiny and object-safe.
pub trait AudioMixer {
    /// Start / trigger an event.
    fn play(&mut self, event: SoundEvent);
    /// Stop a continuous event. No-op by default for one-shot backends.
    fn stop(&mut self, event: SoundEvent) {
        let _ = event;
    }
    /// Set master gain in [0, 1]. No-op by default.
    fn set_master_gain(&mut self, gain: f64) {
        let _ = gain;
    }
}

/// Backend that records everything instead of producing sound.
///
/// Intended for tests and headless runs. `events` records `play` calls and
/// `stopped` records `stop` calls; both are exposed for assertions.
#[derive(Clone, Debug, Default)]
pub struct NullAudio {
    events: Vec<SoundEvent>,
    stopped: Vec<SoundEvent>,
    master_gain: f64,
}

impl NullAudio {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn events(&self) -> &[SoundEvent] {
        &self.events
    }

    pub fn stopped(&self) -> &[SoundEvent] {
        &self.stopped
    }

    pub fn master_gain(&self) -> f64 {
        self.master_gain
    }

    /// Remove and return all recorded play events.
    pub fn drain_events(&mut self) -> Vec<SoundEvent> {
        std::mem::take(&mut self.events)
    }

    pub fn clear(&mut self) {
        self.events.clear();
        self.stopped.clear();
    }
}

impl AudioMixer for NullAudio {
    fn play(&mut self, event: SoundEvent) {
        self.events.push(event);
    }

    fn stop(&mut self, event: SoundEvent) {
        self.stopped.push(event);
    }

    fn set_master_gain(&mut self, gain: f64) {
        if gain.is_finite() {
            self.master_gain = gain.clamp(0.0, 1.0);
        }
    }
}

/// FIFO of pending sound events. Events are pushed by input/state observers and
/// drained once per frame into a mixer.
#[derive(Clone, Debug, Default)]
pub struct AudioEventQueue {
    pending: VecDeque<SoundEvent>,
}

impl AudioEventQueue {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn push(&mut self, event: SoundEvent) {
        self.pending.push_back(event);
    }

    pub fn push_many<I: IntoIterator<Item = SoundEvent>>(&mut self, events: I) {
        self.pending.extend(events);
    }

    /// Remove all pending events and return them in insertion order.
    pub fn drain(&mut self) -> Vec<SoundEvent> {
        self.pending.drain(..).collect()
    }

    /// Remove all pending events and forward them to `mixer`. Returns the
    /// number of events forwarded.
    pub fn drain_into(&mut self, mixer: &mut dyn AudioMixer) -> usize {
        let mut count = 0;
        while let Some(event) = self.pending.pop_front() {
            mixer.play(event);
            count += 1;
        }
        count
    }

    pub fn len(&self) -> usize {
        self.pending.len()
    }

    pub fn is_empty(&self) -> bool {
        self.pending.is_empty()
    }

    pub fn clear(&mut self) {
        self.pending.clear();
    }
}

// Placeholder thresholds for event generation. These are approximate cues for
// UI feedback only; they are NOT aircraft limitations or certified alerts.
const STALL_ALPHA_RAD: f64 = 0.28; // ~16 deg
const STALL_MIN_EAS_M_S: f64 = 30.0;
const OVERSPEED_EAS_M_S: f64 = 185.0; // ~360 kt
const WIND_MIN_KT: f64 = 40.0;

/// Translates state transitions and control edges into queued sound events,
/// then drains them into a mixer. Only reads `AircraftState`.
pub struct AudioSystem {
    mixer: Box<dyn AudioMixer>,
    queue: AudioEventQueue,
    stall_active: bool,
    overspeed_active: bool,
    wind_active: bool,
    engine_running: [bool; 2],
    last_warnings: u64,
    last_failure: bool,
}

impl Default for AudioSystem {
    fn default() -> Self {
        Self::new(Box::new(NullAudio::new()))
    }
}

impl AudioSystem {
    pub fn new(mixer: Box<dyn AudioMixer>) -> Self {
        Self {
            mixer,
            queue: AudioEventQueue::new(),
            stall_active: false,
            overspeed_active: false,
            wind_active: false,
            engine_running: [false; 2],
            last_warnings: 0,
            last_failure: false,
        }
    }

    /// Open a real cpal output stream and return the audio system plus a
    /// cloneable control handle. The caller must keep calling
    /// `CpalHandle::update_from_state` once per frame to drive per-engine N1
    /// and wind intensity. Available only
    /// with the `audio` feature; default builds stay dependency-free.
    #[cfg(feature = "audio")]
    pub fn with_cpal(
    ) -> Result<(Self, crate::cpal_audio::CpalHandle), crate::cpal_audio::AudioInitError> {
        let mixer = crate::cpal_audio::CpalMixer::new()?;
        let handle = mixer.handle();
        Ok((Self::new(Box::new(mixer)), handle))
    }

    pub fn mixer(&self) -> &dyn AudioMixer {
        &*self.mixer
    }

    pub fn mixer_mut(&mut self) -> &mut dyn AudioMixer {
        &mut *self.mixer
    }

    pub fn replace_mixer(&mut self, mixer: Box<dyn AudioMixer>) {
        self.mixer = mixer;
    }

    pub fn queue(&self) -> &AudioEventQueue {
        &self.queue
    }

    pub fn queue_mut(&mut self) -> &mut AudioEventQueue {
        &mut self.queue
    }

    /// Convert one-shot control edges into queued UI cues. Intended to be
    /// called once when new input has been applied; one-shot flags should then
    /// be cleared with [`ControlState::clear_edges`].
    pub fn notify_control(&mut self, control: &ControlState) {
        if control.gear_up || control.gear_down {
            self.queue.push(SoundEvent::Gear);
            self.queue.push(SoundEvent::Click);
        }
        if control.flaps_up || control.flaps_down {
            self.queue.push(SoundEvent::Click);
        }
        if control.engine_start {
            self.queue.push(SoundEvent::EngineStart);
        }
        if control.engine_stop || control.reset {
            self.queue.push(SoundEvent::Click);
        }
    }

    /// Queue a click for toggle states that changed between two control
    /// snapshots (parking brake, autopilot, pause, view).
    pub fn notify_toggles(&mut self, before: &ControlState, after: &ControlState) {
        if before.parking_brake != after.parking_brake
            || before.autopilot_engaged != after.autopilot_engaged
            || before.paused != after.paused
            || before.view_index != after.view_index
        {
            self.queue.push(SoundEvent::Click);
        }
    }

    /// Convenience: queue all cues from an input transition.
    pub fn notify_control_changes(&mut self, before: &ControlState, after: &ControlState) {
        self.notify_control(after);
        self.notify_toggles(before, after);
    }

    /// Detect rising/falling conditions from state and forward queued events.
    ///
    /// Safe to call at frame rate; it never mutates `AircraftState` and never
    /// reads the wall clock.
    pub fn update(
        &mut self,
        state: &mut AircraftState,
        _env: &Environment,
    ) -> Result<(), SimError> {
        let physics = &state.physics;
        let stall =
            physics.alpha_rad.abs() > STALL_ALPHA_RAD && physics.eas_m_s > STALL_MIN_EAS_M_S;
        if stall && !self.stall_active {
            self.queue.push(SoundEvent::Stall);
        } else if !stall && self.stall_active {
            self.mixer.stop(SoundEvent::Stall);
        }
        self.stall_active = stall;

        let overspeed = physics.eas_m_s > OVERSPEED_EAS_M_S;
        if overspeed && !self.overspeed_active {
            self.queue.push(SoundEvent::Overspeed);
        } else if !overspeed && self.overspeed_active {
            self.mixer.stop(SoundEvent::Overspeed);
        }
        self.overspeed_active = overspeed;

        let wind = state.weather.wind_speed_kt > WIND_MIN_KT && physics.on_ground == 0;
        if wind && !self.wind_active {
            self.queue.push(SoundEvent::Wind);
        } else if !wind && self.wind_active {
            self.mixer.stop(SoundEvent::Wind);
        }
        self.wind_active = wind;

        if state.warnings != 0 && self.last_warnings == 0 {
            self.queue.push(SoundEvent::Warning);
        }
        self.last_warnings = state.warnings;
        if state.failure_active && !self.last_failure {
            self.queue.push(SoundEvent::Caution);
        }
        self.last_failure = state.failure_active;

        for i in 0..2 {
            let running = state.engines[i].running;
            if running && !self.engine_running[i] {
                self.queue.push(SoundEvent::EngineRunning);
            } else if !running && self.engine_running[i] {
                self.mixer.stop(SoundEvent::EngineRunning);
            }
            self.engine_running[i] = running;
        }

        self.queue.drain_into(&mut *self.mixer);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn null_audio_records_play_stop_and_gain() {
        let mut null = NullAudio::new();
        null.play(SoundEvent::Click);
        null.stop(SoundEvent::Wind);
        null.set_master_gain(2.0);
        assert_eq!(null.events(), &[SoundEvent::Click]);
        assert_eq!(null.stopped(), &[SoundEvent::Wind]);
        assert_eq!(null.master_gain(), 1.0);
        assert_eq!(null.drain_events(), vec![SoundEvent::Click]);
        assert!(null.events().is_empty());
    }

    #[test]
    fn queue_drains_once_in_order() {
        let mut queue = AudioEventQueue::new();
        queue.push(SoundEvent::Click);
        queue.push(SoundEvent::Gear);
        let mut null = NullAudio::new();
        assert_eq!(queue.len(), 2);
        assert_eq!(queue.drain_into(&mut null), 2);
        assert!(queue.is_empty());
        assert_eq!(null.events(), &[SoundEvent::Click, SoundEvent::Gear]);
        assert_eq!(queue.drain_into(&mut null), 0);
    }
}
