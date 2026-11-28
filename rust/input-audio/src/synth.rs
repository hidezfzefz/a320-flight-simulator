//! Deterministic, asset-free sound synthesis for [`SoundEvent`](crate::SoundEvent)s.
//!
//! This module is `std`-only and hardware-free. It produces a mono `f32`
//! stream at a caller-supplied sample rate; the optional `cpal` backend in
//! `cpal_audio` only copies that stream into an OS audio buffer.
//! Every oscillator, envelope and noise source is driven by sample counts and a
//! fixed-seed LCG: no wall clock, no unseeded randomness, no samples and no
//! global mutable state.
//!
//! **Fidelity:** these are recognisable cockpit-style cues, not recorded A320
//! sounds and not certified alerts. Fletcher-Munson weighting, real engine
//! spectra, spatialisation and alert priorities are deliberately out of scope.

use sim_types::AircraftState;
use std::f64::consts::PI;

/// Maximum number of simultaneous one-shot cues. Oldest cues are dropped when
/// the mixer is saturated, so a burst of warnings cannot grow without bound.
pub const MAX_ACTIVE_CUES: usize = 16;
const DEFAULT_SAMPLE_RATE: f32 = 48_000.0;
const ENGINE_GAIN: f32 = 0.11;
const WIND_GAIN: f32 = 0.14;
const CUE_GAIN: f32 = 0.22;
const SMOOTH_SECONDS: f32 = 0.12;
const CUE_FADE_SECONDS: f32 = 0.05;
const LCG_SEED: u64 = 0x2545_F491_4F6C_DD1D;

/// One-shot cue kinds. Continuous engine and wind voices are separate.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Cue {
    EngineStart,
    Warning,
    Caution,
    Click,
    Gear,
    Stall,
    Overspeed,
}

#[derive(Copy, Clone, Debug)]
struct ActiveCue {
    cue: Cue,
    elapsed: f64,
    duration: f64,
    fade: Option<f64>,
}

#[derive(Copy, Clone, Debug, PartialEq)]
/// Read-only snapshot of the synthesiser, for tests and diagnostics.
pub struct SynthSnapshot {
    pub sample_rate: f32,
    pub master_gain: f32,
    pub engine_running: [bool; 2],
    pub engine_level: [f32; 2],
    pub wind_active: bool,
    pub wind_level: f32,
    pub active_cues: usize,
    pub samples_rendered: u64,
}

/// Deterministic mono synthesiser. Safe to construct on any host, including
/// headless CI; creating it never touches an audio device.
#[derive(Debug)]
pub struct Synth {
    sample_rate: f32,
    master_gain: f32,
    engine_running: [bool; 2],
    engine_n1: [f32; 2],
    engine_level: [f32; 2],
    engine_phase: [f32; 2],
    engine_smoothing: f32,
    wind_enabled: bool,
    wind_speed_kt: f32,
    wind_level: f32,
    wind_lp: f32,
    rng: u64,
    cues: Vec<ActiveCue>,
    samples_rendered: u64,
}

impl Default for Synth {
    fn default() -> Self {
        Self::new(DEFAULT_SAMPLE_RATE)
    }
}

impl Synth {
    /// Create a synthesiser for `sample_rate` Hz. Non-finite or non-positive
    /// rates fall back to 48 kHz rather than producing NaNs.
    pub fn new(sample_rate: f32) -> Self {
        let sample_rate = if sample_rate.is_finite() && sample_rate > 0.0 {
            sample_rate
        } else {
            DEFAULT_SAMPLE_RATE
        };
        let smoothing = 1.0 - (-1.0f32 / (SMOOTH_SECONDS * sample_rate)).exp();
        Self {
            sample_rate,
            master_gain: 1.0,
            engine_running: [false; 2],
            engine_n1: [0.0; 2],
            engine_level: [0.0; 2],
            engine_phase: [0.0; 2],
            engine_smoothing: smoothing,
            wind_enabled: false,
            wind_speed_kt: 0.0,
            wind_level: 0.0,
            wind_lp: 0.0,
            rng: LCG_SEED,
            cues: Vec::new(),
            samples_rendered: 0,
        }
    }

    pub fn sample_rate(&self) -> f32 {
        self.sample_rate
    }

    /// Set master gain in `[0, 1]`. Invalid values are ignored.
    pub fn set_master_gain(&mut self, gain: f64) {
        if gain.is_finite() {
            self.master_gain = gain.clamp(0.0, 1.0) as f32;
        }
    }

    /// Force the running state of each engine voice. `CpalHandle` calls this
    /// from `AircraftState`; the event-driven `play`/`stop` path sets both
    /// engines together when no per-engine update is available.
    pub fn set_engine_running(&mut self, running: [bool; 2]) {
        self.engine_running = running;
    }

    /// Set N1 fraction (0..1) per engine. Drives engine tone pitch and level.
    pub fn set_engine_n1(&mut self, n1: [f64; 2]) {
        for (slot, value) in self.engine_n1.iter_mut().zip(n1.iter()) {
            *slot = if value.is_finite() {
                value.clamp(0.0, 1.0) as f32
            } else {
                0.0
            };
        }
    }

    /// Set wind speed in knots; non-finite/negative values become zero.
    pub fn set_wind_speed_kt(&mut self, speed_kt: f64) {
        self.wind_speed_kt = if speed_kt.is_finite() {
            speed_kt.clamp(0.0, 200.0) as f32
        } else {
            0.0
        };
    }

    /// Read the only fields audio is allowed to consume. Never writes state.
    pub fn update_from_state(&mut self, state: &AircraftState) {
        self.set_engine_running([state.engines[0].running, state.engines[1].running]);
        self.set_engine_n1([state.engines[0].n1, state.engines[1].n1]);
        // Wind noise is only generated airborne, matching the event generator
        // in AudioSystem::update.
        let wind_kt = if state.physics.on_ground == 0 {
            state.weather.wind_speed_kt
        } else {
            0.0
        };
        self.set_wind_speed_kt(wind_kt);
        self.wind_enabled = wind_kt > 0.0;
    }

    /// Start or trigger an event. Continuous states are idempotent: repeating
    /// `EngineRunning` does not restart the engine envelope.
    pub fn play(&mut self, event: crate::SoundEvent) {
        use crate::SoundEvent::*;
        match event {
            EngineStart => self.push_cue(Cue::EngineStart, 0.9),
            EngineRunning => {
                self.engine_running = [true, true];
            }
            Stall => self.push_cue(Cue::Stall, 1.0),
            Overspeed => self.push_cue(Cue::Overspeed, 1.0),
            Warning => self.push_cue(Cue::Warning, 1.0),
            Caution => self.push_cue(Cue::Caution, 0.6),
            Click => self.push_cue(Cue::Click, 0.05),
            Gear => self.push_cue(Cue::Gear, 0.45),
            Wind => {
                self.wind_enabled = true;
            }
        }
    }

    /// Stop a continuous event. One-shot cues are faded out over 50 ms;
    /// everything else is a no-op.
    pub fn stop(&mut self, event: crate::SoundEvent) {
        use crate::SoundEvent::*;
        match event {
            EngineRunning => self.engine_running = [false, false],
            Wind => self.wind_enabled = false,
            Stall => self.fade_cue(Cue::Stall),
            Overspeed => self.fade_cue(Cue::Overspeed),
            Warning => self.fade_cue(Cue::Warning),
            Caution => self.fade_cue(Cue::Caution),
            Click => self.fade_cue(Cue::Click),
            Gear => self.fade_cue(Cue::Gear),
            EngineStart => self.fade_cue(Cue::EngineStart),
        }
    }

    fn push_cue(&mut self, cue: Cue, duration: f64) {
        if self.cues.len() >= MAX_ACTIVE_CUES {
            self.cues.remove(0);
        }
        self.cues.push(ActiveCue {
            cue,
            elapsed: 0.0,
            duration,
            fade: None,
        });
    }

    fn fade_cue(&mut self, cue: Cue) {
        for active in self.cues.iter_mut().rev() {
            if active.cue == cue && active.fade.is_none() {
                active.fade = Some(0.0);
                break;
            }
        }
    }

    /// Deterministic uniform noise in `[-1, 1]` from a fixed-seed LCG.
    fn white_noise(&mut self) -> f32 {
        self.rng = self
            .rng
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        let bits = (self.rng >> 33) as u32;
        (bits as f64 / u32::MAX as f64 * 2.0 - 1.0) as f32
    }

    /// Render one mono sample. Purely a function of sample count and commands.
    pub fn next_sample(&mut self) -> f32 {
        let noise = self.white_noise();
        let dt = 1.0 / self.sample_rate;
        let mut out = 0.0f32;

        for i in 0..2 {
            let target = if self.engine_running[i] { 1.0 } else { 0.0 };
            self.engine_level[i] += (target - self.engine_level[i]) * self.engine_smoothing;
            if self.engine_level[i] > 1e-4 {
                let hz = 45.0 + 150.0 * self.engine_n1[i];
                self.engine_phase[i] = (self.engine_phase[i]
                    + (2.0 * PI * hz as f64 * dt as f64) as f32)
                    % (2.0 * PI as f32);
                let p = self.engine_phase[i] as f64;
                let tone = p.sin() * 0.6 + (2.0 * p).sin() * 0.25 + (3.0 * p).sin() * 0.1;
                let load = 0.5 + 0.5 * self.engine_n1[i] as f64;
                out += (ENGINE_GAIN as f64
                    * self.engine_level[i] as f64
                    * load
                    * (tone + noise as f64 * 0.12)) as f32;
            }
        }

        let wind_target = if self.wind_enabled {
            (self.wind_speed_kt / 70.0).clamp(0.2, 1.0)
        } else {
            0.0
        };
        self.wind_level += (wind_target - self.wind_level) * self.engine_smoothing;
        self.wind_lp += 0.06 * (noise - self.wind_lp);
        out += WIND_GAIN * self.wind_level * self.wind_lp;

        let mut index = 0;
        while index < self.cues.len() {
            let mut cue = self.cues[index];
            cue.elapsed += dt as f64;
            let mut keep = true;
            if let Some(fade) = cue.fade.as_mut() {
                *fade += dt as f64 / CUE_FADE_SECONDS as f64;
                if *fade >= 1.0 {
                    keep = false;
                }
            }
            if cue.elapsed >= cue.duration {
                keep = false;
            }
            if keep {
                let progress = cue.elapsed / cue.duration;
                let mut envelope = (1.0 - progress) * (1.0 - progress);
                // 5 ms attack prevents a DC step on the first sample.
                envelope *= (cue.elapsed / 0.005).min(1.0);
                if let Some(fade) = cue.fade {
                    envelope *= 1.0 - fade;
                }
                let value = cue_signal(cue.cue, cue.elapsed, noise as f64);
                out += (CUE_GAIN as f64 * envelope * value) as f32;
                self.cues[index] = cue;
                index += 1;
            } else {
                self.cues.remove(index);
            }
        }

        self.samples_rendered = self.samples_rendered.wrapping_add(1);
        let sample = out.clamp(-1.0, 1.0) * self.master_gain;
        if sample.is_finite() {
            sample
        } else {
            0.0
        }
    }

    /// Render a mono frame. Used by tests and by the cpal callback.
    pub fn render_frame(&mut self, out: &mut [f32]) {
        for sample in out.iter_mut() {
            *sample = self.next_sample();
        }
    }

    pub fn snapshot(&self) -> SynthSnapshot {
        SynthSnapshot {
            sample_rate: self.sample_rate,
            master_gain: self.master_gain,
            engine_running: self.engine_running,
            engine_level: self.engine_level,
            wind_active: self.wind_enabled || self.wind_level > 1e-4,
            wind_level: self.wind_level,
            active_cues: self.cues.len(),
            samples_rendered: self.samples_rendered,
        }
    }
}

/// Analytic cue generators. All time values are seconds since cue start.
fn cue_signal(cue: Cue, t: f64, noise: f64) -> f64 {
    let tau = 2.0 * PI;
    match cue {
        Cue::Click => {
            noise * (-140.0 * t).exp() * 0.8 + (tau * 1800.0 * t).sin() * (-90.0 * t).exp() * 0.3
        }
        Cue::Gear => {
            (tau * 90.0 * t).sin() * (-6.0 * t).exp() * 0.8 + noise * (-12.0 * t).exp() * 0.35
        }
        Cue::EngineStart => {
            let hz = 40.0 + 150.0 * (t / 0.9).min(1.0);
            (tau * hz * t).sin() * 0.7 + noise * 0.15
        }
        Cue::Warning => {
            let high = (t * 2.5) as usize % 2 == 0;
            let hz = if high { 880.0 } else { 660.0 };
            let gate = if t % 0.4 < 0.18 { 1.0 } else { 0.0 };
            gate * (tau * hz * t).sin() * 0.9
        }
        Cue::Caution => {
            let gate = if t % 0.4 < 0.15 { 1.0 } else { 0.0 };
            gate * (tau * 440.0 * t).sin() * 0.9
        }
        Cue::Stall => (tau * 520.0 * t).sin() * (1.0 + 0.5 * (tau * 8.0 * t).sin()),
        Cue::Overspeed => {
            let hz = if (t * 4.0) as usize % 2 == 0 {
                700.0
            } else {
                900.0
            };
            let gate = if t % 0.25 < 0.12 { 1.0 } else { 0.0 };
            gate * (tau * hz * t).sin() * 0.9
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::SoundEvent;

    fn energy(synth: &mut Synth, frames: usize) -> f64 {
        let mut buffer = vec![0.0f32; frames];
        synth.render_frame(&mut buffer);
        buffer.iter().map(|s| (*s as f64) * (*s as f64)).sum()
    }

    #[test]
    fn silent_until_an_event_is_triggered() {
        let mut synth = Synth::default();
        assert_eq!(energy(&mut synth, 256), 0.0);
        assert_eq!(synth.snapshot().samples_rendered, 256);
    }

    #[test]
    fn engine_wind_and_cues_produce_finite_non_silent_audio() {
        for event in [
            SoundEvent::EngineStart,
            SoundEvent::EngineRunning,
            SoundEvent::Stall,
            SoundEvent::Overspeed,
            SoundEvent::Warning,
            SoundEvent::Caution,
            SoundEvent::Click,
            SoundEvent::Gear,
            SoundEvent::Wind,
        ] {
            let mut synth = Synth::default();
            synth.play(event);
            if event == SoundEvent::Wind {
                synth.set_wind_speed_kt(80.0);
            }
            let e = energy(&mut synth, 2048);
            assert!(e > 0.0, "{:?} produced silence", event);
            assert!(e.is_finite());
        }
    }

    #[test]
    fn deterministic_for_identical_command_sequences() {
        let make = || {
            let mut s = Synth::new(48_000.0);
            s.play(SoundEvent::EngineRunning);
            s.set_engine_n1([0.72, 0.64]);
            s.set_wind_speed_kt(55.0);
            s.play(SoundEvent::Wind);
            s.play(SoundEvent::Warning);
            s.play(SoundEvent::Click);
            s
        };
        let mut a = make();
        let mut b = make();
        let (mut left, mut right) = ([0.0f32; 4096], [0.0f32; 4096]);
        a.render_frame(&mut left);
        b.render_frame(&mut right);
        assert_eq!(left, right);
        assert_eq!(a.snapshot(), b.snapshot());
    }

    #[test]
    fn continuous_voices_fade_to_silence_on_stop() {
        let mut synth = Synth::default();
        synth.play(SoundEvent::EngineRunning);
        synth.play(SoundEvent::Wind);
        synth.set_wind_speed_kt(90.0);
        assert!(energy(&mut synth, 4096) > 0.0);
        synth.stop(SoundEvent::EngineRunning);
        synth.stop(SoundEvent::Wind);
        // An exponential envelope has a long energy tail; assert silence at
        // the *end* of 2 seconds (16 time constants), not total tail energy.
        let mut tail = vec![0.0f32; 96_000];
        synth.render_frame(&mut tail);
        let final_peak = tail[tail.len() - 1024..]
            .iter()
            .copied()
            .map(f32::abs)
            .fold(0.0f32, f32::max);
        assert!(
            final_peak < 1e-4,
            "final peak should be silent, got {}",
            final_peak
        );
        assert!(!synth.snapshot().wind_active);
    }

    #[test]
    fn one_shots_expire_and_stop_fades_them() {
        let mut synth = Synth::default();
        synth.play(SoundEvent::Click);
        synth.play(SoundEvent::Warning);
        assert_eq!(synth.snapshot().active_cues, 2);
        assert!(energy(&mut synth, 4_096) > 0.0);
        // The 50 ms click has expired by now; the 1 s warning is still active.
        assert_eq!(synth.snapshot().active_cues, 1);
        synth.stop(SoundEvent::Warning);
        assert_eq!(synth.snapshot().active_cues, 1);
        let _ = energy(&mut synth, 4_800); // 100 ms: fade completes.
        assert_eq!(synth.snapshot().active_cues, 0);
        let _ = energy(&mut synth, 48_000); // 1 s: both cues expire.
        assert_eq!(synth.snapshot().active_cues, 0);
    }

    #[test]
    fn master_gain_scales_and_rejects_invalid_values() {
        let mut full = Synth::default();
        full.play(SoundEvent::Caution);
        let mut half = Synth::default();
        half.play(SoundEvent::Caution);
        half.set_master_gain(0.5);
        half.set_master_gain(f64::NAN);
        assert_eq!(half.snapshot().master_gain, 0.5);
        let mut a = [0.0f32; 1024];
        let mut b = [0.0f32; 1024];
        full.render_frame(&mut a);
        half.render_frame(&mut b);
        for (x, y) in a.iter().zip(b.iter()) {
            assert!((*y - *x * 0.5).abs() < 1e-6);
        }
        full.set_master_gain(2.0);
        assert_eq!(full.snapshot().master_gain, 1.0);
    }

    #[test]
    fn update_from_state_reads_engine_and_wind_without_writing() {
        use sim_types::AircraftState;
        let mut state = AircraftState::default();
        state.engines[0].running = true;
        state.engines[0].n1 = 0.83;
        state.engines[1].n1 = 0.42;
        state.weather.wind_speed_kt = 64.0;
        state.physics.on_ground = 0;
        let before = state;
        let mut synth = Synth::default();
        synth.update_from_state(&state);
        let snap = synth.snapshot();
        assert_eq!(snap.engine_running, [true, false]);
        assert!(snap.wind_active);
        assert_eq!(state, before);
        // On the ground, the same wind must not activate the wind voice.
        state.physics.on_ground = 1;
        let mut grounded = Synth::default();
        grounded.update_from_state(&state);
        assert!(!grounded.snapshot().wind_active);
    }

    #[test]
    fn non_finite_inputs_are_sanitised() {
        let mut synth = Synth::new(f64::NAN as f32);
        assert_eq!(synth.sample_rate(), DEFAULT_SAMPLE_RATE);
        synth.play(SoundEvent::EngineRunning);
        synth.set_engine_n1([f64::NAN, f64::INFINITY]);
        synth.set_wind_speed_kt(f64::NEG_INFINITY);
        synth.play(SoundEvent::Wind);
        synth.set_master_gain(f64::NAN);
        let mut buffer = [f32::NAN; 1024];
        synth.render_frame(&mut buffer);
        assert!(buffer.iter().all(|sample| sample.is_finite()));
    }

    #[test]
    fn cue_burst_is_bounded() {
        let mut synth = Synth::default();
        for _ in 0..(MAX_ACTIVE_CUES * 3) {
            synth.play(SoundEvent::Click);
        }
        assert_eq!(synth.snapshot().active_cues, MAX_ACTIVE_CUES);
        let mut buffer = [0.0f32; 256];
        synth.render_frame(&mut buffer);
        assert!(buffer.iter().all(|s| s.is_finite()));
    }
}
