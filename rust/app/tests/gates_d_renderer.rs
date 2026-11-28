//! Gate D — renderer produces an actual window/scene.
//!
//! TEAM E / ROLE 1. Honesty rule (task statement): the GPU window proof is
//! `#[cfg(feature = "gpu")]` and uses the *bounded* window self-test
//! (`rendering::app::run_window_test`), which opens a real winit window with
//! the real wgpu backend, presents a small number of frames and exits. It is
//! never claimed as a pass from the ASCII fallback or from the historical
//! `GpuRenderer` stub that returns `NotImplemented`.
//!
//! The always-running test below proves only what it says: the software
//! renderer produces a real, state-derived *scene* (a framed text scene with
//! camera, attitude, position and instrument data). It is not a window and is
//! labelled as such in the artifact.

mod gates_common;

use std::time::Duration;

use gates_common::{new_sim, step_n, write_artifact};
use rendering::{Camera, CameraMode, FrameData, Renderer, SoftwareRenderer};
use ui::StartMode;

#[test]
fn gate_d_display_capability_report() {
    let display = gates_common::display_available();
    // Informational only: the legacy backend is a documented stub and is
    // reported as such. It is never used to claim a window pass.
    let legacy_name = rendering::GpuRenderer::new().backend_name().to_string();
    let report = format!(
        "# Gate D capability report (not a pass/fail claim)\n\
         display_env_or_socket,{display}\n\
         gpu_feature_enabled,{}\n\
         bounded_window_entry_point,rendering::app::run_window_test\n\
         legacy_gpu_stub_backend,{legacy_name}\n\
         note,The bounded window self-test with --features gpu is the only window proof; a stub or text renderer never counts\n",
        rendering::gui_available(),
    );
    write_artifact("gate_d_display_capability.txt", &report);
    eprintln!("[gate D] display={display} legacy_backend={legacy_name}");
}

#[test]
fn gate_d_software_renderer_produces_a_real_state_derived_scene() {
    let mut sim = new_sim(StartMode::InFlight);
    sim.set_ap(false);
    step_n(&mut sim, 600, true);

    let state = sim.state;
    let hud = instruments::render_pfd_ascii(&instruments::compute_instruments(&state));
    let frame = FrameData {
        camera_mode: CameraMode::External,
        state,
        hud: &hud,
        debug_overlay: true,
    };

    let mut camera_rig = rendering::CameraRig::new();
    camera_rig.set_mode(rendering::CameraMode::Chase);
    let camera = camera_rig.tick(&state);

    let mut renderer = SoftwareRenderer::new();
    renderer.resize(96, 32);
    Renderer::camera(&mut renderer, Camera { fov_deg: 65.0, ..camera });
    assert_eq!(Renderer::present(&mut renderer, &frame), Ok(()));
    let scene = renderer.buffer().to_string();

    // A scene, not a blank buffer: framing, camera, world position, attitude
    // and the instrument layer must all be present and derived from `state`.
    assert!(scene.contains("A320 SOFTWARE HUD"));
    assert!(scene.contains("EXTERNAL"));
    assert!(scene.contains("EYE_NED"));
    assert!(scene.contains("[DBG] pos_ned="));
    assert!(scene.contains(&format!("{:.0}", state.physics.altitude_m())));
    assert!(scene.lines().count() > 12, "scene too small: {} lines", scene.lines().count());
    for line in hud.lines() {
        assert!(scene.contains(line), "instrument layer missing from scene: {line}");
    }

    // Two presents from the same snapshot are frame-rate independent.
    let first = scene.clone();
    assert_eq!(Renderer::present(&mut renderer, &frame), Ok(()));
    assert_eq!(renderer.buffer(), first);

    write_artifact("gate_d_software_scene.txt", &format!(
        "# Gate D: SOFTWARE text scene from the shared state snapshot.\n\
         # This is NOT a GPU window and does NOT satisfy the window part of Gate D.\n\
         backend={}\nscene_lines={}\nalt_m={:.3}\nquat={:?}\n\n{scene}\n",
        renderer.backend_name(),
        scene.lines().count(),
        state.physics.altitude_m(),
        state.physics.quat,
    ));
}

#[cfg(not(feature = "gpu"))]
#[test]
fn gate_d_window_entry_point_requires_gpu_feature() {
    // No window is opened here. Without `gpu`, the bounded entry point must
    // fail loudly instead of silently falling back to a stub or ASCII.
    let result = rendering::app::run_window_test(
        rendering::app::WindowTestConfig::default().with_frames(1),
    );
    match result {
        Err(sim_types::SimError::NotImplemented(msg)) => {
            assert!(msg.contains("--features gpu"), "unexpected reason: {msg}");
        }
        other => panic!("window self-test without gpu must not succeed: {other:?}"),
    }
}

/// Real, bounded GPU window proof. Compiled only with `--features gpu`.
///
/// The test opens a real winit window, asks the real wgpu renderer to draw N=3
/// frames at a small 320x240 size, and exits on its own (with a 15 s deadline
/// so a headless host cannot hang the suite). A compositor skip is not counted
/// as a drawn frame. The legacy `GpuRenderer` stub is never used here.
#[cfg(feature = "gpu")]
#[test]
fn gate_d_gpu_bounded_window_presents_frames() {
    assert!(
        gates_common::display_available(),
        "no interactive display is reachable; a window cannot honestly be claimed as presented"
    );

    let mut sim = new_sim(StartMode::InFlight);
    sim.set_ap(false);
    step_n(&mut sim, 120, true);
    let state = sim.state;
    let mut source = rendering::DemoFrameSource::with_state(state);
    source.set_camera_mode(CameraMode::Cockpit);

    const N: u32 = 3;
    let config = rendering::app::WindowTestConfig::default()
        .with_frames(N)
        .with_size(320, 240)
        .with_target_fps(20.0)
        .with_timeout(Duration::from_secs(15));
    let report = rendering::app::run_window_test_with_source(config, Box::new(source))
        .unwrap_or_else(|e| panic!("bounded GPU window self-test failed (NOT a pass): {e:?}"));

    assert_eq!(report.frames_requested, N);
    assert_eq!(report.frames_presented, N as u64, "fewer real frames drawn than requested");
    assert!(report.satisfied(), "unsatisfied window report: {report:?}");
    assert!(
        !report.backend.contains("stub") && !report.backend.contains("NotImplemented"),
        "backend '{}' is not a real window backend", report.backend
    );
    assert_eq!(state, sim.state, "renderer mutated shared state");

    write_artifact("gate_d_gpu_window.txt", &format!(
        "# Gate D: real, bounded GPU window proof (not a stub, not the ASCII fallback)\n\
         entry_point=rendering::app::run_window_test_with_source\n\
         backend={}\nadapter={}\ndimensions={}x{}\n\
         frames_requested={}\nframes_presented={}\n\
         alt_m={:.3}\n",
        report.backend,
        report.adapter,
        report.width,
        report.height,
        report.frames_requested,
        report.frames_presented,
        state.physics.altitude_m(),
    ));
    eprintln!(
        "[gate D] bounded GPU window OK: backend={} adapter={} frames={}/{}",
        report.backend, report.adapter, report.frames_presented, report.frames_requested
    );
}

/// The single explicitly ignored gate required by the Gate G honesty
/// regression. It is a capability probe, NOT the Gate D proof: the acceptance
/// script uses the active bounded test above instead. It still uses only the
/// bounded entry point (never the old `NotImplemented` stub), so even an
/// explicit `--ignored` run cannot produce a false window pass.
#[cfg(feature = "gpu")]
#[test]
#[ignore = "requires an interactive display and a real GPU adapter; use the active bounded window test for Gate D"]
fn gate_d_gpu_window_capability_probe_requires_interactive_display() {
    assert!(
        gates_common::display_available(),
        "requires an interactive display; no window pass can be claimed here"
    );
    let config = rendering::app::WindowTestConfig::default()
        .with_frames(1)
        .with_size(160, 120)
        .with_timeout(Duration::from_secs(15));
    let report = rendering::app::run_window_test(config)
        .expect("bounded capability probe failed; not a pass");
    assert!(report.satisfied(), "probe report is not a real window pass: {report:?}");
}
