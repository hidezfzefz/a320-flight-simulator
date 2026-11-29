//! Real audio playback backend built on cached `cpal` 0.16 (no rodio, no assets).
//!
//! Compiled only with the `audio` feature. The default build has no cpal
//! dependency and uses [`NullAudio`](crate::NullAudio). The OS stream callback
//! copies samples from the deterministic [`Synth`]. The callback never
//! touches `AircraftState`, reads no wall clock and performs no I/O.
//!
//! The callback uses `try_lock`, so a busy control thread produces a silent
//! buffer rather than blocking the audio device. `CpalHandle` is the control
//! side: it can be cloned and handed to the application to push per-engine N1
//! and wind speed, while the `AudioMixer` trait carries the `SoundEvent`s.

use crate::synth::{Synth, SynthSnapshot};
use cpal::{
    traits::{DeviceTrait, HostTrait, StreamTrait},
    FromSample, SampleFormat, SizedSample, Stream,
};
use sim_types::AircraftState;
use std::fmt;
use std::sync::{Arc, Mutex};

/// Sample rate used by a detached (stream-less) handle. Matches
/// [`Synth::default`] and is never sent to an audio device.
const DETACHED_SAMPLE_RATE: f32 = 48_000.0;

/// Failure to initialise real audio playback. No device is touched at crate
/// load time; construction is explicit and all failures are recoverable by
/// falling back to `NullAudio`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum AudioInitError {
    NoDefaultDevice,
    DeviceNotFound(String),
    DeviceInfo(String),
    UnsupportedFormat(String),
    Stream(String),
}

impl fmt::Display for AudioInitError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            AudioInitError::NoDefaultDevice => write!(f, "no default audio output device"),
            AudioInitError::DeviceNotFound(name) => {
                write!(f, "audio output device not found: {}", name)
            }
            AudioInitError::DeviceInfo(info) => write!(f, "audio device query failed: {}", info),
            AudioInitError::UnsupportedFormat(format) => {
                write!(f, "unsupported audio sample format: {}", format)
            }
            AudioInitError::Stream(message) => write!(f, "audio stream error: {}", message),
        }
    }
}

impl std::error::Error for AudioInitError {}

/// Enumerate output device names using cpal's default host. Useful for choosing
/// a device with [`CpalMixer::with_device_name`] and for hardware diagnostics.
pub fn list_output_devices() -> Result<Vec<String>, AudioInitError> {
    let host = cpal::default_host();
    let devices = host
        .output_devices()
        .map_err(|e| AudioInitError::DeviceInfo(e.to_string()))?;
    Ok(devices.filter_map(|device| device.name().ok()).collect())
}

/// Cloneable control handle for a live `CpalMixer`. Every setter is idempotent
/// and ignores non-finite input.
#[derive(Clone, Debug)]
pub struct CpalHandle {
    synth: Arc<Mutex<Synth>>,
}

impl CpalHandle {
    /// Build a control handle with **no output stream** (headless/testing).
    ///
    /// Every setter and [`CpalHandle::snapshot`] work exactly as with a live
    /// handle, and [`CpalHandle::update_from_state`] drives the same
    /// deterministic synth, but nothing is rendered to a device. This lets the
    /// `audio` feature and the whole state-to-audio path be tested on hosts
    /// without a sound card; production code should use
    /// [`AudioSystem::with_cpal`](crate::AudioSystem::with_cpal) instead.
    pub fn detached() -> Self {
        Self {
            synth: Arc::new(Mutex::new(Synth::new(DETACHED_SAMPLE_RATE))),
        }
    }

    /// Master gain in `[0, 1]`.
    pub fn set_master_gain(&self, gain: f64) {
        if let Ok(mut synth) = self.synth.lock() {
            synth.set_master_gain(gain);
        }
    }

    /// Per-engine running flags.
    pub fn set_engine_running(&self, running: [bool; 2]) {
        if let Ok(mut synth) = self.synth.lock() {
            synth.set_engine_running(running);
        }
    }

    /// Per-engine N1 fractions in `[0, 1]`.
    pub fn set_engine_n1(&self, n1: [f64; 2]) {
        if let Ok(mut synth) = self.synth.lock() {
            synth.set_engine_n1(n1);
        }
    }

    /// Wind speed in knots (airborne wind is what generates the noise voice).
    pub fn set_wind_speed_kt(&self, speed_kt: f64) {
        if let Ok(mut synth) = self.synth.lock() {
            synth.set_wind_speed_kt(speed_kt);
        }
    }

    /// Read-only live audio parameters, for telemetry and test assertions.
    pub fn snapshot(&self) -> Option<SynthSnapshot> {
        self.synth.lock().ok().map(|synth| synth.snapshot())
    }

    /// Convenience: feed the read-only aircraft state to the synthesiser once
    /// per frame. This refines the event-driven engine/wind cues with per-engine
    /// N1 and actual wind speed. It never writes `AircraftState`.
    pub fn update_from_state(&self, state: &AircraftState) {
        if let Ok(mut synth) = self.synth.lock() {
            synth.update_from_state(state);
        }
    }
}

/// A real cpal output stream driven by the deterministic synthesiser.
pub struct CpalMixer {
    // Fields drop in declaration order: stop the stream before releasing the
    // synthesiser the callback borrows.
    _stream: Stream,
    synth: Arc<Mutex<Synth>>,
    // Cloneable control side used by `update_from_state`; shares `synth`.
    handle: CpalHandle,
    device_name: String,
    sample_rate: u32,
    channels: u16,
}

impl fmt::Debug for CpalMixer {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("CpalMixer")
            .field("device", &self.device_name)
            .field("sample_rate", &self.sample_rate)
            .field("channels", &self.channels)
            .finish()
    }
}

impl CpalMixer {
    /// Open cpal's default output device with its default stream config.
    pub fn new() -> Result<Self, AudioInitError> {
        let host = cpal::default_host();
        let device = host
            .default_output_device()
            .ok_or(AudioInitError::NoDefaultDevice)?;
        Self::from_device(&device)
    }

    /// Open a named output device (see [`list_output_devices`]).
    pub fn with_device_name(name: &str) -> Result<Self, AudioInitError> {
        let host = cpal::default_host();
        let device = host
            .output_devices()
            .map_err(|e| AudioInitError::DeviceInfo(e.to_string()))?
            .find(|device| device.name().map(|n| n == name).unwrap_or(false))
            .ok_or_else(|| AudioInitError::DeviceNotFound(name.to_string()))?;
        Self::from_device(&device)
    }

    fn from_device(device: &cpal::Device) -> Result<Self, AudioInitError> {
        let name = device
            .name()
            .map_err(|e| AudioInitError::DeviceInfo(e.to_string()))?;
        let default_config = device
            .default_output_config()
            .map_err(|e| AudioInitError::DeviceInfo(e.to_string()))?;
        let sample_format = default_config.sample_format();
        let config: cpal::StreamConfig = default_config.into();
        let sample_rate = config.sample_rate.0;
        let channels = config.channels;
        let synth = Arc::new(Mutex::new(Synth::new(sample_rate as f32)));
        let handle = CpalHandle {
            synth: Arc::clone(&synth),
        };
        let callback_state = Arc::clone(&synth);

        let stream = match sample_format {
            SampleFormat::I8 => build_stream::<i8>(device, &config, callback_state)?,
            SampleFormat::I16 => build_stream::<i16>(device, &config, callback_state)?,
            SampleFormat::I24 => build_stream::<cpal::I24>(device, &config, callback_state)?,
            SampleFormat::I32 => build_stream::<i32>(device, &config, callback_state)?,
            SampleFormat::I64 => build_stream::<i64>(device, &config, callback_state)?,
            SampleFormat::U8 => build_stream::<u8>(device, &config, callback_state)?,
            SampleFormat::U16 => build_stream::<u16>(device, &config, callback_state)?,
            SampleFormat::U32 => build_stream::<u32>(device, &config, callback_state)?,
            SampleFormat::U64 => build_stream::<u64>(device, &config, callback_state)?,
            SampleFormat::F32 => build_stream::<f32>(device, &config, callback_state)?,
            SampleFormat::F64 => build_stream::<f64>(device, &config, callback_state)?,
            other => return Err(AudioInitError::UnsupportedFormat(format!("{:?}", other))),
        };
        stream
            .play()
            .map_err(|e| AudioInitError::Stream(e.to_string()))?;
        Ok(Self {
            _stream: stream,
            synth,
            handle,
            device_name: name,
            sample_rate,
            channels,
        })
    }

    /// Cloneable control handle. Keep it in the application to drive engine
    /// and wind intensity; the mixer itself stays owned by `AudioSystem`.
    pub fn handle(&self) -> CpalHandle {
        CpalHandle {
            synth: Arc::clone(&self.synth),
        }
    }

    pub fn device_name(&self) -> &str {
        &self.device_name
    }

    pub fn sample_rate(&self) -> u32 {
        self.sample_rate
    }

    pub fn channels(&self) -> u16 {
        self.channels
    }

    /// Read-only synthesiser snapshot (also available through the handle).
    pub fn snapshot(&self) -> Option<SynthSnapshot> {
        self.handle().snapshot()
    }

    /// The control side already owned by this mixer. Kept for callers that
    /// want to drive synthesis directly instead of through the mixer trait.
    pub fn control_handle(&self) -> &CpalHandle {
        &self.handle
    }
}

fn build_stream<T>(
    device: &cpal::Device,
    config: &cpal::StreamConfig,
    synth: Arc<Mutex<Synth>>,
) -> Result<Stream, AudioInitError>
where
    T: SizedSample + FromSample<f32>,
{
    let channels = config.channels as usize;
    let callback_state = Arc::clone(&synth);
    let stream = device
        .build_output_stream(
            config,
            move |data: &mut [T], _: &cpal::OutputCallbackInfo| {
                if let Ok(mut synth) = callback_state.try_lock() {
                    for frame in data.chunks_mut(channels) {
                        let converted = T::from_sample(synth.next_sample());
                        for slot in frame {
                            *slot = converted;
                        }
                    }
                } else {
                    let silence = T::from_sample(0.0f32);
                    for slot in data.iter_mut() {
                        *slot = silence;
                    }
                }
            },
            |error| eprintln!("[input-audio] cpal output stream error: {}", error),
            None,
        )
        .map_err(|e| AudioInitError::Stream(e.to_string()))?;
    Ok(stream)
}

impl crate::AudioMixer for CpalMixer {
    /// The only bridge from read-only `AircraftState` to the live stream: the
    /// same `CpalHandle::update_from_state` an application can call directly.
    fn update_from_state(&self, state: &AircraftState) {
        self.handle.update_from_state(state);
    }

    fn play(&mut self, event: crate::SoundEvent) {
        if let Ok(mut synth) = self.synth.lock() {
            synth.play(event);
        }
    }

    fn stop(&mut self, event: crate::SoundEvent) {
        if let Ok(mut synth) = self.synth.lock() {
            synth.stop(event);
        }
    }

    fn set_master_gain(&mut self, gain: f64) {
        if let Ok(mut synth) = self.synth.lock() {
            synth.set_master_gain(gain);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn detached_handle_update_from_state_drives_synthesis_without_a_device() {
        let mut state = AircraftState::default();
        state.engines[0].running = true;
        state.engines[0].n1 = 0.9;
        state.engines[1].n1 = 0.4;
        state.weather.wind_speed_kt = 55.0;
        state.physics.on_ground = 0;
        let before = state.clone();

        let handle = CpalHandle::detached();
        handle.update_from_state(&state);

        let snap = handle.snapshot().expect("detached handle is always live");
        assert_eq!(snap.sample_rate, DETACHED_SAMPLE_RATE);
        assert_eq!(snap.engine_running, [true, false]);
        assert!(snap.wind_active);
        assert_eq!(snap.samples_rendered, 0, "no stream renders detached audio");
        assert_eq!(state, before, "audio must never write AircraftState");

        // Grounded wind is silenced on the next refresh.
        state.physics.on_ground = 1;
        handle.update_from_state(&state);
        assert!(!handle.snapshot().unwrap().wind_active);
    }

    #[test]
    fn detached_handle_snapshot_and_setters_are_independent_of_a_stream() {
        let a = CpalHandle::detached();
        let b = a.clone();
        a.set_master_gain(0.25);
        a.set_engine_running([true, true]);
        a.set_engine_n1([0.3, 0.6]);
        let snap = b.snapshot().unwrap();
        assert_eq!(snap.master_gain, 0.25);
        assert_eq!(snap.engine_running, [true, true]);

        // `set_wind_speed_kt` only sets intensity; the voice is enabled by a
        // state refresh (airborne wind), which a detached handle supports.
        let mut state = AircraftState::default();
        state.weather.wind_speed_kt = 42.0;
        state.physics.on_ground = 0;
        a.update_from_state(&state);
        assert!(b.snapshot().unwrap().wind_active);
    }
}
