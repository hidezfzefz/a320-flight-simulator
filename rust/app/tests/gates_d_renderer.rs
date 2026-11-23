//! Gate D — renderer produces an actual window/scene.
//!
//! TEAM E / ROLE 1. Honesty rule (task statement): the GPU window test is
//! `#[ignore]`d with an explicit reason whenever an interactive display or a
//! real window backend is not available. It is **never** reported as a pass
//! based on the ASCII fallback or on a stub that returns `NotImplemented`.
//!
//! The always-running test below proves only what it says: the software
//! renderer produces a real, state-derived *scene* (a framed text scene with
//! camera, attitude, position and instrument data). It is not a window and is
//! labelled as such in the artifact.

mod gates_common;

use gates_common::{new_sim, step_n, write_artifact};
use rendering::{Camera, CameraMode, FrameData, Renderer, SoftwareRenderer};
use ui::StartMode;

#[test]
fn gate_d_display_capability_report() {
    let display = gates_common::display_available();
    // A stub backend is not a capability. This probe never creates a window
    // and never claims a pass; it only records the backend's own name.
    let backend_available = !rendering::GpuRenderer::new()
        .backend_name()
        .contains("stub");
    let report = format!(
        "# Gate D capability report (not a pass/fail claim)\n\
         display_env_or_socket,{display}\n\
         gpu_backend_reports_non_stub,{backend_available}\n\
         note,GPU window test is ignored unless BOTH are true and it is run explicitly\n"
    );
    write_artifact("gate_d_display_capability.txt", &report);
    eprintln!("[gate D] display={display} gpu_backend_non_stub={backend_available}");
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

/// Real window/surface creation. IGNORED by default on purpose.
///
/// Reason: a wgpu/winit window needs (a) an interactive display reachable by
/// the test process and (b) a real GPU backend integrated. Neither is
/// guaranteed in CI, and the historical `GpuRenderer` is an explicit stub
/// returning `NotImplemented`; treating that as a pass would be false. The
/// acceptance script runs this test with `--ignored` only when both
/// capabilities are detected; otherwise it reports IGNORED with this reason.
#[test]
#[ignore = "requires an interactive display AND a real, non-stub wgpu/winit window backend with a bounded self-test entry point; GpuRenderer is a documented NotImplemented stub and the gui event loop has no frame limit, so a stub pass would be false; run explicitly with --ignored only when those capabilities exist"]
fn gate_d_gpu_backend_creates_real_window_and_presents_scene() {
    assert!(
        gates_common::display_available(),
        "no interactive display is reachable; the window test cannot be claimed as passed"
    );

    let mut sim = new_sim(StartMode::InFlight);
    sim.set_ap(false);
    step_n(&mut sim, 120, true);
    let state = sim.state;
    let hud = instruments::render_pfd_ascii(&instruments::compute_instruments(&state));
    let frame = FrameData {
        camera_mode: CameraMode::Cockpit,
        state,
        hud: &hud,
        debug_overlay: false,
    };

    let mut gpu = rendering::GpuRenderer::new();
    let name = gpu.backend_name().to_string();
    assert!(
        !name.contains("stub") && !name.contains("NotImplemented"),
        "backend '{name}' is a stub, not a real window backend"
    );
    Renderer::resize(&mut gpu, 1280, 720);
    assert_eq!(gpu.dimensions(), (1280, 720));
    Renderer::present(&mut gpu, &frame).unwrap_or_else(|e| {
        panic!("real GPU backend failed to present a frame: {e:?}")
    });
    // Frame-rate-independent redraw: a second present must also succeed.
    Renderer::present(&mut gpu, &frame).expect("second frame");
    assert_eq!(state, sim.state, "renderer mutated shared state");

    write_artifact("gate_d_gpu_window.txt", &format!(
        "# Gate D: real window/surface frame presented\n\
         backend={name}\ndimensions=1280x720\nframes_presented=2\n\
         alt_m={:.3}\n",
        state.physics.altitude_m(),
    ));
}
