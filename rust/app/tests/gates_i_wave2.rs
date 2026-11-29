//! Gate I — second-wave capability gates (E1 / QA).
//!
//! Covers the three wave-2 capabilities that landed after Gate H:
//!
//!   1. **GPU cockpit raster upload** — B1's `cockpit::raster` produces opaque
//!      RGBA8 buffers; A1's `rendering::backend::cockpit_textures` pads them to
//!      wgpu's 256-byte row alignment and maps them onto A2's named cockpit
//!      screen quads. The CPU-side contract is checked in every build; the
//!      feature-gated helper pipeline is checked under `--features gpu` with a
//!      *pure* test (no device, no window), so it is safe on headless CI.
//!   2. **APPR mode capture** — the public FCU latch contract arms APPROACH on
//!      rising edges only, captures LOC + G/S through the documented NavState
//!      surrogate, and keeps a captured approach sticky against held HDG/ALT.
//!   3. **Audio-state update** — `AudioSystem::update` derives one-shot cues
//!      from state transitions without writing `AircraftState`, and the new
//!      `AudioMixer::update_from_state` path forwards continuous voice state
//!      read-only.
//!
//! Honesty rule (same as the other gates): every assertion runs against real
//! public APIs. No GPU device upload, real audio device or ILS signal is
//! claimed here. Telemetry artifacts record exactly what was exercised and
//! the remaining integration work. This file adds no `#[ignore]` test: Gate G
//! pins the ignore budget at one (the bounded GPU window test).

mod gates_common;

use std::cell::RefCell;
use std::rc::Rc;

use autoflight::{
    Autoflight, FcuModeLatches, LateralMode, LatchOutcome, VerticalMode, Waypoint, LAT_LOC,
    LAT_NONE, VERT_GLIDE,
};
use cockpit::pfd::Screen;
use cockpit::raster::{render_screen_texture, RgbaTexture, GPU_ROW_ALIGNMENT};
use gates_common::{step_n, write_artifact};
use input_audio::{AudioMixer, AudioSystem, InputAudio, NullAudio, SoundEvent};
use sim_types::state::{A320PhysicsState, AircraftState};
use sim_types::units::{ft_to_m, kt_to_m_s, P0_PA, T0_K};
use sim_types::{ElectricalState, Environment, Subsystem};
use ui::StartMode;

fn env() -> Environment {
    Environment {
        dt: 1.0 / 120.0,
        time_of_day_s: 43_200.0,
        sea_level_pressure_pa: P0_PA,
        sea_level_temperature_k: T0_K,
    }
}

// ---------------------------------------------------------------------------
// 1. GPU cockpit raster upload
// ---------------------------------------------------------------------------

/// Assert the exact `wgpu::Queue::write_texture` layout contract on a cockpit
/// texture: tight RGBA rows, fully opaque, 256-byte-aligned padded copy whose
/// payload bytes are unchanged and whose pad bytes are zero.
fn assert_upload_ready(texture: &RgbaTexture, width: u32, height: u32) {
    assert_eq!(texture.dimensions(), (width, height));
    let tight = width as usize * 4;
    assert_eq!(texture.as_rgba().len(), tight * height as usize);
    assert!(
        texture.as_rgba().chunks_exact(4).all(|p| p[3] == 255),
        "cockpit screen must be opaque RGBA8"
    );

    let padded = texture.padded_rgba(GPU_ROW_ALIGNMENT);
    let stride = tight.div_ceil(GPU_ROW_ALIGNMENT) * GPU_ROW_ALIGNMENT;
    assert_eq!(stride % GPU_ROW_ALIGNMENT, 0);
    assert_eq!(padded.len(), stride * height as usize);
    for row in 0..height as usize {
        let start = row * stride;
        assert_eq!(
            &padded[start..start + tight],
            &texture.as_rgba()[row * tight..(row + 1) * tight],
            "row {row} payload changed while padding"
        );
        assert!(
            padded[start + tight..(row + 1) * stride].iter().all(|&b| b == 0),
            "row {row} pad bytes must be zero"
        );
    }
}

fn state_with_different_readings(state: &AircraftState) -> AircraftState {
    let mut changed = *state;
    changed.physics.position_ned[2] -= 500.0;
    changed.physics.eas_m_s += 40.0;
    changed.nav.heading_true_deg += 35.0;
    changed.autoflight.selected_altitude_ft += 2000.0;
    changed.warnings = 1;
    changed.engines[0].n1 = 0.95;
    changed
}

/// The always-running half of Gate I's raster upload proof: the real B1
/// textures are GPU-upload-ready. It does not claim a wgpu device upload.
#[test]
fn gate_i_cockpit_raster_is_gpu_upload_ready_from_real_state() {
    let mut sim = gates_common::new_sim(StartMode::InFlight);
    sim.set_ap(false);
    step_n(&mut sim, 60, true);
    let state = sim.state;
    let changed = state_with_different_readings(&state);

    // 768 is A2's documented slot edge; 100 exercises a non-zero padding tail.
    for (name, screen) in [
        ("pfd", Screen::Pfd),
        ("nd", Screen::Nd),
        ("ecam", Screen::Ecam),
    ] {
        for size in [768_u32, 100] {
            let texture = render_screen_texture(&state, screen, size, size);
            assert_upload_ready(&texture, size, size);
            assert_eq!(
                texture,
                render_screen_texture(&state, screen, size, size),
                "{name}: rasterisation must be deterministic"
            );
            let other = render_screen_texture(&changed, screen, size, size);
            assert!(
                texture.diff_pixels(&other) > 0,
                "{name}: texture must be derived from AircraftState"
            );
        }
    }

    write_artifact(
        "gate_i_raster_upload_contract.txt",
        &format!(
            "# Gate I: B1 cockpit raster -> GPU-upload-ready RGBA8 (CPU contract only)\n\
             STATUS: PASS\n\
             screens=pfd,nd,ecam\nsizes=768,100\n\
             alignment={GPU_ROW_ALIGNMENT}\nopaque=true\n\
             deterministic=true\nstate_sensitive=true\n\
             gpu_feature_enabled={}\n\
             device_upload_verified=false\n\
             note=CPU bytes are ready for Queue::write_texture; the feature-gated half verifies the pure A1 upload helper, a real device upload needs a wgpu adapter and is not claimed here\n",
            cfg!(feature = "gpu"),
        ),
    );
}

/// The device-free, feature-gated half: A1's real helper maps the three B1
/// textures onto A2's named screen quads and validates the padded upload.
/// No `wgpu::Device` or window is touched, so CI's headless `--features gpu`
/// job can run this test. A real device upload stays in the rendering crate.
#[cfg(feature = "gpu")]
#[test]
fn gate_i_gpu_cockpit_textures_upload_pipeline_is_headless_verified() {
    use rendering::backend::cockpit_textures::{
        rasterize_screen_upload, screens_visible, upload_is_valid, CockpitScreenSlot,
        COCKPIT_SCREEN_FORMAT, COCKPIT_SCREEN_TEXTURE_SIZE,
    };
    use rendering::CameraMode;

    let mut sim = gates_common::new_sim(StartMode::InFlight);
    sim.set_ap(false);
    step_n(&mut sim, 60, true);
    let state = sim.state;
    let changed = state_with_different_readings(&state);
    let size = COCKPIT_SCREEN_TEXTURE_SIZE;
    let expected_stride = (size as usize * 4).div_ceil(GPU_ROW_ALIGNMENT) * GPU_ROW_ALIGNMENT;

    // The three slot names must agree across B1 (raster screen), A2 (scene
    // texture slot) and A1 (upload helper).
    let stubs = rendering::scene::cockpit::texture_data_stubs();
    let quad_names: Vec<String> = rendering::scene::Scene::from_cockpit(&state)
        .draw_commands()
        .iter()
        .map(|c| c.name.clone())
        .collect();
    for slot in CockpitScreenSlot::ALL {
        assert_eq!(CockpitScreenSlot::from_quad_name(slot.quad_name()), Some(slot));
        assert!(
            quad_names.iter().any(|name| name == slot.quad_name()),
            "A2 scene is missing slot {}: {}",
            slot.slot_name(),
            slot.quad_name()
        );
        assert!(
            stubs.iter().any(|s| s.slot == slot.slot_name()
                && s.width_px == size
                && s.height_px == size
                && s.channels == 4),
            "A2 slot {} is not a {size}x{size} RGBA screen",
            slot.slot_name()
        );

        let upload = rasterize_screen_upload(&state, slot, size);
        assert!(upload_is_valid(&upload, size), "{:?}", upload);
        assert_eq!(upload.width, size);
        assert_eq!(upload.height, size);
        assert_eq!(upload.bytes_per_row as usize, expected_stride);
        assert_eq!(upload.bytes.len(), upload.padded_len());
        assert_eq!(upload, rasterize_screen_upload(&state, slot, size), "deterministic");
        assert_ne!(
            upload.bytes,
            rasterize_screen_upload(&changed, slot, size).bytes,
            "{} must be state-derived",
            slot.slot_name()
        );
    }

    // Small textures still pad to 256 bytes; screens are only drawn in cockpit.
    let small = rasterize_screen_upload(&state, CockpitScreenSlot::Nd, 3);
    assert!(upload_is_valid(&small, 3));
    assert_eq!(small.bytes_per_row as usize, GPU_ROW_ALIGNMENT);
    assert_eq!(small.bytes.len(), 3 * GPU_ROW_ALIGNMENT);
    assert!(screens_visible(CameraMode::Cockpit));
    for mode in [CameraMode::External, CameraMode::Chase, CameraMode::Free] {
        assert!(!screens_visible(mode), "{mode:?}");
    }
    assert!(
        format!("{COCKPIT_SCREEN_FORMAT:?}").contains("Rgba8UnormSrgb"),
        "unexpected GPU texture format: {COCKPIT_SCREEN_FORMAT:?}"
    );
    assert_eq!(state, sim.state, "the upload helper must not write AircraftState");

    write_artifact(
        "gate_i_gpu_cockpit_textures.txt",
        &format!(
            "# Gate I: A1 cockpit screen upload helper (pure CPU path; no wgpu device)\n\
             STATUS: PASS\n\
             format={COCKPIT_SCREEN_FORMAT:?}\n\
             size={size}x{size}\nbytes_per_row={expected_stride}\n\
             slots=pfd,nd,ecam\nquad_names_verified=true\n\
             read_only_state=true\n\
             note=CockpitTextures::upload_frame (actual Queue::write_texture) requires a device and is exercised by the rendering crate / bounded GPU window gate, not here\n"
        ),
    );
}

// ---------------------------------------------------------------------------
// 2. APPR mode capture
// ---------------------------------------------------------------------------

/// Powered, airborne, northbound on the documented 3 deg surrogate path, 5 NM
/// from the threshold, descending at 600 ft/min. This is only an initial
/// condition: no mode change writes physics or state fields.
fn approach_state() -> AircraftState {
    let mut state = AircraftState::default();
    state.physics = A320PhysicsState::parked();
    state.physics.on_ground = 0;
    state.physics.gear_position = 0.0;
    state.physics.quat = [1.0, 0.0, 0.0, 0.0];
    state.physics.position_ned = [0.0, 0.0, -ft_to_m(1592.0)];
    state.physics.velocity_ned = [kt_to_m_s(250.0), 0.0, ft_to_m(600.0) / 60.0];
    state.physics.eas_m_s = kt_to_m_s(250.0);
    state.physics.tas_m_s = kt_to_m_s(250.0);
    state.physics.throttle = [0.6, 0.6];
    state.physics.rho_kg_m3 = sim_types::units::RHO0_KG_M3;
    state.physics.temperature_k = T0_K;
    state.physics.pressure_pa = P0_PA;
    state.physics.speed_of_sound = 340.29;
    state.electrical = ElectricalState {
        battery_v: 28.0,
        ac_bus_1_v: 115.0,
        ac_bus_2_v: 115.0,
        dc_bus_1_v: 28.0,
        dc_bus_2_v: 28.0,
        gen_1_on: true,
        gen_2_on: true,
        ..Default::default()
    };
    state.hydraulic.pressure_pa = [3.0e7; 3];
    state.nav.latitude_deg = -5.0 / 60.0;
    state.nav.longitude_deg = 0.0;
    state.nav.route_len = 1;
    state.nav.active_waypoint = *b"THR00001";
    state.nav.track_deg = 0.0;
    state.nav.heading_true_deg = 0.0;
    state.nav.ground_speed_kt = 250.0;
    state
}

fn approach_ready_autoflight() -> Autoflight {
    let mut af = Autoflight::new();
    af.engage();
    af.set_selected_heading_deg(0.0).expect("selected heading");
    af.set_selected_altitude_ft(1500.0).expect("selected altitude");
    af.set_route(&[Waypoint::new(*b"THR00001", 0.0, 0.0).expect("waypoint")])
        .expect("route");
    af
}

#[test]
fn gate_i_appr_button_arms_then_captures_loc_and_gs_and_stays_sticky() {
    let mut af = approach_ready_autoflight();
    let mut state = approach_state();
    let e = env();

    let approach = FcuModeLatches { approach_armed: true, ..Default::default() };
    assert_eq!(af.apply_fcu_latches(approach), LatchOutcome::ApproachArmed);
    assert_eq!(af.apply_fcu_latches(approach), LatchOutcome::NoEdge, "held APPR is a no-op");
    assert_eq!(af.armed_lateral_mode(), LateralMode::Apr);
    assert_eq!(af.armed_vertical_mode(), VerticalMode::Glide);
    assert_eq!(af.active_lateral_mode(), LateralMode::None);
    assert_eq!(af.active_vertical_mode(), VerticalMode::None);

    // State-derived surrogate: exactly one update captures both axes.
    af.update(&mut state, &e).expect("autoflight update");
    assert_eq!(af.active_lateral_mode(), LateralMode::Loc);
    assert_eq!(af.active_vertical_mode(), VerticalMode::Glide);
    assert_eq!(af.armed_lateral_mode(), LateralMode::None);
    assert_eq!(af.armed_vertical_mode(), VerticalMode::None);
    assert_eq!(state.autoflight.active_lateral_mode, LAT_LOC);
    assert_eq!(state.autoflight.active_vertical_mode, VERT_GLIDE);
    assert_eq!(state.autoflight.armed_lateral_mode, LAT_NONE);
    assert_eq!(af.fma_parts(), ("LOC", "G/S"));
    let surrogate = af.approach_surrogate(&state);
    assert!(surrogate.glide.is_geometric(), "route surrogate must be used");
    assert!(surrogate.loc_capturable() && surrogate.glide_capturable(-600.0));
    let snapshot = state;
    let _ = af.approach_surrogate(&state);
    assert_eq!(state, snapshot, "the surrogate must be read-only");

    // Held cruise latches cannot undo a captured approach, even when raised
    // as a fresh edge: the defensive selectors refuse as well.
    let mut held = approach;
    held.heading_mode = true;
    held.altitude_hold = true;
    assert_eq!(
        af.apply_fcu_latches(held),
        LatchOutcome::SuppressedByApproachCapture
    );
    for _ in 0..120 {
        assert_eq!(af.apply_fcu_latches(held), LatchOutcome::NoEdge);
        af.update(&mut state, &e).expect("held-latch update");
        assert_eq!(af.active_lateral_mode(), LateralMode::Loc);
        assert!(
            matches!(af.active_vertical_mode(), VerticalMode::Glide | VerticalMode::Flare),
            "G/S capture was silently replaced"
        );
    }
    assert!(!af.select_heading());
    assert!(!af.select_alt_hold());
    assert!(af.approach_lateral_captured());

    // LOC-only arm never captures the vertical axis.
    let mut loc_only = approach_ready_autoflight();
    let mut loc_state = approach_state();
    assert_eq!(
        loc_only.apply_fcu_latches(FcuModeLatches { loc_armed: true, ..Default::default() }),
        LatchOutcome::LocArmed
    );
    loc_only.update(&mut loc_state, &e).expect("loc update");
    assert_eq!(loc_only.active_lateral_mode(), LateralMode::Loc);
    assert_ne!(loc_only.active_vertical_mode(), VerticalMode::Glide);
    assert_ne!(loc_only.armed_vertical_mode(), VerticalMode::Glide);

    // Identical latch/state sequences produce an identical FMA trace.
    fn trace() -> Vec<(LatchOutcome, u8, u8, u8, u8)> {
        let mut af = approach_ready_autoflight();
        let mut state = approach_state();
        let mut log = Vec::new();
        for step in 0..30 {
            let latches = FcuModeLatches {
                approach_armed: step < 25,
                heading_mode: step >= 5,
                altitude_hold: step >= 10,
                ..Default::default()
            };
            let outcome = af.apply_fcu_latches(latches);
            af.update(&mut state, &env()).expect("trace update");
            log.push((
                outcome,
                af.active_lateral_mode().code(),
                af.active_vertical_mode().code(),
                af.armed_lateral_mode().code(),
                af.armed_vertical_mode().code(),
            ));
        }
        log
    }
    let first_trace = trace();
    assert_eq!(first_trace, trace(), "APPR latch capture must be deterministic");
    assert_eq!(first_trace[0].0, LatchOutcome::ApproachArmed);
    assert!(first_trace.iter().any(|t| t.1 == LAT_LOC && t.2 == VERT_GLIDE));

    write_artifact(
        "gate_i_appr_mode_capture.txt",
        &format!(
            "# Gate I: APPR arm -> LOC + G/S capture via FCU latch contract\n\
             STATUS: PASS\n\
             arm_outcome={:?}\n\
             captured_fma={}\n\
             held_hdg_alt_suppressed=true\n\
             loc_only_captures_gs=false\nsteps_held=120\n\
             deterministic=true\n\
             surrogate=NavState geometry (no ILS state in the frozen contract)\n\
             note=simulation.rs still forwards FCU levels with its own edge latches; the guarded raw selectors keep capture sticky, principal integration may switch to apply_fcu_latches\n",
            LatchOutcome::ApproachArmed,
            "LOC G/S",
        ),
    );
}

// ---------------------------------------------------------------------------
// 3. Audio-state update
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq)]
struct VoiceSnapshot {
    n1: [f64; 2],
    running: [bool; 2],
    wind_kt: f64,
}

#[derive(Clone, Default)]
struct RecordingMixer {
    played: Rc<RefCell<Vec<SoundEvent>>>,
    stopped: Rc<RefCell<Vec<SoundEvent>>>,
    voices: Rc<RefCell<Vec<VoiceSnapshot>>>,
}

impl AudioMixer for RecordingMixer {
    fn play(&mut self, event: SoundEvent) {
        self.played.borrow_mut().push(event);
    }
    fn stop(&mut self, event: SoundEvent) {
        self.stopped.borrow_mut().push(event);
    }
    fn update_from_state(&self, state: &AircraftState) {
        self.voices.borrow_mut().push(VoiceSnapshot {
            n1: [state.engines[0].n1, state.engines[1].n1],
            running: [state.engines[0].running, state.engines[1].running],
            wind_kt: state.weather.wind_speed_kt,
        });
    }
}

fn audio_baseline_state() -> AircraftState {
    let mut state = AircraftState::default();
    state.physics = A320PhysicsState::parked();
    state.physics.on_ground = 0;
    state.physics.quat = [1.0, 0.0, 0.0, 0.0];
    state.physics.eas_m_s = 120.0;
    state
}

/// One full state-edge sequence against a recording mixer. Returns the play
/// and stop traces so determinism can be compared across two runs.
fn audio_state_sequence() -> (Vec<SoundEvent>, Vec<SoundEvent>, Vec<VoiceSnapshot>) {
    let played = Rc::new(RefCell::new(Vec::new()));
    let stopped = Rc::new(RefCell::new(Vec::new()));
    let voices = Rc::new(RefCell::new(Vec::new()));
    let mixer = RecordingMixer {
        played: Rc::clone(&played),
        stopped: Rc::clone(&stopped),
        voices: Rc::clone(&voices),
    };
    let mut audio = AudioSystem::new(Box::new(mixer));
    let mut state = audio_baseline_state();
    let e = env();

    // Quiet baseline: no cue.
    audio.update(&mut state, &e).expect("quiet update");

    // Stall: rising edge only; falling edge stops the continuous voice.
    state.physics.alpha_rad = 0.4;
    audio.update(&mut state, &e).expect("stall rising");
    audio.update(&mut state, &e).expect("stall held");
    state.physics.alpha_rad = 0.0;
    audio.update(&mut state, &e).expect("stall falling");

    // Overspeed: rising/falling edges.
    state.physics.eas_m_s = 200.0;
    audio.update(&mut state, &e).expect("overspeed rising");
    state.physics.eas_m_s = 120.0;
    audio.update(&mut state, &e).expect("overspeed falling");

    // Wind: airborne and above the documented UI threshold only.
    state.weather.wind_speed_kt = 60.0;
    audio.update(&mut state, &e).expect("wind rising");
    state.physics.on_ground = 1;
    audio.update(&mut state, &e).expect("wind stopped on ground");
    state.physics.on_ground = 0;
    state.weather.wind_speed_kt = 0.0;
    audio.update(&mut state, &e).expect("wind falling");

    // One-shot warning / caution and engine running.
    state.warnings = 1;
    audio.update(&mut state, &e).expect("warning rising");
    audio.update(&mut state, &e).expect("warning held");
    state.warnings = 0;
    audio.update(&mut state, &e).expect("warning cleared");
    state.warnings = 1;
    audio.update(&mut state, &e).expect("warning rising again");
    state.failure_active = true;
    audio.update(&mut state, &e).expect("caution rising");
    state.engines[0].running = true;
    state.engines[0].n1 = 0.87;
    audio.update(&mut state, &e).expect("engine running rising");
    state.engines[0].running = false;
    audio.update(&mut state, &e).expect("engine running falling");

    // Continuous state refresh is a separate, read-only path.
    audio.update_from_state(&state);
    let before = state;
    let facade = InputAudio::with_mixer(Box::new(RecordingMixer::default()));
    facade.update_audio_from_state(&state);
    assert_eq!(state, before, "audio state refresh must not write AircraftState");
    // The default NullAudio path is a no-op and still compiles device-free.
    NullAudio::new().update_from_state(&state);

    let result = (
        played.borrow().clone(),
        stopped.borrow().clone(),
        voices.borrow().clone(),
    );
    result
}

#[test]
fn gate_i_audio_state_update_is_edge_driven_read_only_and_deterministic() {
    let (played, stopped, voices) = audio_state_sequence();

    for expected in [
        SoundEvent::Stall,
        SoundEvent::Overspeed,
        SoundEvent::Wind,
        SoundEvent::Warning,
        SoundEvent::Caution,
        SoundEvent::EngineRunning,
    ] {
        assert!(played.contains(&expected), "missing {expected:?} in {played:?}");
    }
    assert_eq!(
        played.iter().filter(|e| **e == SoundEvent::Stall).count(),
        1,
        "a continuous cue must not repeat while its condition holds"
    );
    assert_eq!(
        played.iter().filter(|e| **e == SoundEvent::Warning).count(),
        2,
        "warning must re-arm after being cleared"
    );
    for continued in [SoundEvent::Stall, SoundEvent::Overspeed, SoundEvent::Wind, SoundEvent::EngineRunning] {
        assert!(stopped.contains(&continued), "missing stop for {continued:?}");
    }
    // One continuous-state snapshot from `AudioSystem::update_from_state`.
    assert_eq!(voices.len(), 1, "state refresh must forward exactly one snapshot");
    assert!((voices[0].n1[0] - 0.87).abs() < 1e-12);
    assert!(!voices[0].running[0]);

    let (again, again_stopped, again_voices) = audio_state_sequence();
    assert_eq!(played, again, "audio event trace must be deterministic");
    assert_eq!(stopped, again_stopped);
    assert_eq!(voices, again_voices);

    write_artifact(
        "gate_i_audio_state_update.txt",
        &format!(
            "# Gate I: state-derived audio cues + read-only continuous state refresh\n\
             STATUS: PASS\n\
             played={played:?}\n\
             stopped={stopped:?}\n\
             voice_snapshots={}\n\
             read_only_state=true\ndeterministic=true\n\
             note=recording mixer only; real cpal output needs an audio device and is not claimed here\n",
            voices.len(),
        ),
    );
}
