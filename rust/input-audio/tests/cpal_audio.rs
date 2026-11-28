//! Optional real-device probe for the `audio` feature.
//!
//! Synthesis itself is covered by hardware-free unit tests in `synth.rs`.
//! These ignored tests only report what this host actually offers; they never
//! assert that a physical output device exists, so headless CI stays green.

#![cfg(feature = "audio")]

use input_audio::{list_output_devices, AudioMixer, CpalMixer, SoundEvent};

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
    mixer.stop(SoundEvent::EngineRunning);
    mixer.stop(SoundEvent::Wind);
    mixer.set_master_gain(0.5);
    println!("cpal stream opened and accepted events; audibility NOT asserted");
}
