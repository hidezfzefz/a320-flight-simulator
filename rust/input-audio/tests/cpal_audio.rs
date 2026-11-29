//! Optional real-device probe for the `audio` feature.
//!
//! Synthesis itself is covered by hardware-free unit tests in `synth.rs`.
//! These ignored tests only report what this host actually offers; they never
//! assert that a physical output device exists, so headless CI stays green.

#![cfg(feature = "audio")]

use input_audio::{
    list_output_devices, AudioMixer, CpalHandle, CpalMixer, InputAudio, SoundEvent,
};
use sim_types::AircraftState;

/// Hardware-free end-to-end check of the C1 facade through the cpal control
/// handle. A custom mixer stands in for `CpalMixer` so no device is opened;
/// the real backend's override is exercised by the ignored probe below and by
/// the unit test in `cpal_audio.rs`.
#[test]
fn facade_state_refresh_reaches_a_cpal_handle() {
    struct HandleMixer(CpalHandle);

    impl AudioMixer for HandleMixer {
        fn play(&mut self, event: SoundEvent) {
            self.0.set_wind_speed_kt(if event == SoundEvent::Wind { 30.0 } else { 0.0 });
        }
        fn update_from_state(&self, state: &AircraftState) {
            self.0.update_from_state(state);
        }
    }

    let handle = CpalHandle::detached();
    let unit = InputAudio::with_mixer(Box::new(HandleMixer(handle.clone())));

    let mut state = AircraftState::default();
    state.engines[0].running = true;
    state.engines[0].n1 = 0.88;
    state.weather.wind_speed_kt = 50.0;
    state.physics.on_ground = 0;
    let before = state;

    unit.update_audio_from_state(&state);
    let snap = handle.snapshot().expect("detached handle stays live");
    assert_eq!(snap.engine_running, [true, false]);
    assert!(snap.wind_active);
    assert_eq!(state, before);

    // Refresh from a grounded snapshot: wind voice must go quiet.
    state.physics.on_ground = 1;
    unit.update_audio_from_state(&state);
    assert!(!handle.snapshot().unwrap().wind_active);
}

/// Run with:
/// `cargo test -p input-audio --features audio --test cpal_audio -- --ignored --nocapture`
#[test]
#[ignore = "requires a real audio output device to be meaningful"]
fn hardware_probe_cpal_playback() {
    match list_output_devices() {
        Ok(devices) => println!("cpal output devices discovered: {:?}", devices),
        Err(error) => {
            println!("cpal device enumeration failed: {}", error);
            return;
        }
    }

    let mut mixer = match CpalMixer::new() {
        Ok(mixer) => mixer,
        Err(error) => {
            println!(
                "no usable default output device: {} — playback NOT verified",
                error
            );
            return;
        }
    };
    println!(
        "opened '{}' at {} Hz, {} channel(s)",
        mixer.device_name(),
        mixer.sample_rate(),
        mixer.channels()
    );
    let handle = mixer.handle();
    // Keep a second handle so the facade can own the mixer while we assert.
    let live_handle = handle.clone();
    // Let the device callback actually run; sleeping here (in the ignored
    // probe only, never in subsystem update) verifies frames were requested.
    std::thread::sleep(std::time::Duration::from_millis(120));
    let before = mixer.snapshot().expect("live mixer snapshot");
    mixer.play(SoundEvent::EngineRunning);
    mixer.play(SoundEvent::Warning);
    mixer.play(SoundEvent::Click);
    handle.set_engine_n1([0.35, 0.0]);
    handle.set_wind_speed_kt(45.0);
    mixer.play(SoundEvent::Wind);
    // Check one-shots immediately: a device recovering from an underrun can
    // request far more than 120 ms of samples in one callback and expire them.
    let triggered = mixer.snapshot().expect("live mixer snapshot");
    assert!(
        triggered.active_cues >= 1,
        "warning/click cues should be live"
    );
    std::thread::sleep(std::time::Duration::from_millis(120));
    let after = mixer.snapshot().expect("live mixer snapshot");
    assert!(
        after.samples_rendered > before.samples_rendered,
        "the OS audio callback must have requested frames"
    );
    assert!(
        after.engine_level[0] > 0.0,
        "engine voice should be active in synthesis"
    );
    println!("live synthesiser state: {:?}", after);

    // Exercise the C1 facade with the **real** backend: the mixer owns the
    // stream, and the facade must forward aircraft data to its CpalHandle.
    let unit = InputAudio::with_mixer(Box::new(mixer));
    let mut state = AircraftState::default();
    state.engines[0].running = true;
    state.engines[0].n1 = 0.7;
    state.weather.wind_speed_kt = 60.0;
    state.physics.on_ground = 0;
    unit.update_audio_from_state(&state);
    let driven = live_handle.snapshot().expect("control handle stays live");
    assert!(driven.engine_running[0], "facade must drive engine 1");
    assert!(driven.wind_active, "facade must drive airborne wind");
    println!("facade-driven synthesiser state: {:?}", driven);
    println!("cpal stream opened and accepted events; audibility NOT asserted");
}
