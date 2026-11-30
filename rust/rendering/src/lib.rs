//! # rendering
//!
//! Graphics and rendering subsystem for the A320 simulator.
//!
//! This crate provides a small, dependency-free frame-rate rendering layer:
//! - [`Renderer`]: the backend-agnostic present/resize/camera contract.
//! - [`FrameData`]: a read-only per-frame snapshot (never mutates sim state).
//! - [`SoftwareRenderer`]: a deterministic ASCII HUD for terminals/CLI/tests.
//! - [`CameraRig`]: Cockpit/External/Chase/Free cameras with quaternion-aware
//!   body-axis offsets and interpolation-friendly smoothing.
//! - [`gpu_backend::GpuRenderer`]: the historical dependency-free stub retained
//!   for the default build and its contract test (returns `SimError::NotImplemented`).
//! - [`backend`] (feature `gpu`): the real wgpu-30 + winit-0.30 interactive
//!   backend — device/surface, swap chain, depth, MSAA, camera uniform, render
//!   pass and a [`backend::SceneHook`] for role 2 geometry.
//! - [`app`]: the application runner API (`run_gui`) the principal calls from
//!   `a320-sim --gui`.
//! - [`menu`]: reusable GPU-ready textured quad built from B2's
//!   `ui::render_menu(&UiState)`, rasterised with B1's `cockpit::raster`.
//! - [`mesh`] / [`scene`] (TEAM A / ROLE 2): procedural, validated CPU-side
//!   A320 + airport geometry, materials, sun descriptors and upload buffers.
//!   They produce draw commands for a backend; they do not present pixels yet.
//!
//! Fidelity statement: the built-in GPU scene renders a flat ground quad and
//! a simple aircraft marker only. A320 meshes, scenery, lighting and HUD text
//! are supplied by later roles through [`backend::SceneHook`]. The crate is
//! still a real, testable 2D text renderer in its default configuration.
//! See `README.md` and `src/backend/README.md`.
//!
//! The default build has no external crates: only the local, std-only
//! `sim-types`, `cockpit` and `ui` crates, so `cargo build --workspace` always
//! succeeds offline. The `gpu` Cargo feature enables pinned wgpu/winit
//! dependencies and is disabled by default.

#![forbid(unsafe_code)]

pub mod app;
pub mod backend;
pub mod camera;
pub mod menu;
pub mod mesh;
pub mod scene;
pub mod gpu_backend;
pub mod renderer;
pub mod software;

pub use app::{
    gui_available, run_gui, run_gui_with, run_gui_with_input, run_gui_with_parts_and_input,
    DemoFrameSource, FrameSource, GuiConfig, InputHandle, OwnedFrame, ScenePartsHandle,
};
#[cfg(feature = "gpu")]
pub use app::SceneParts;
#[cfg(feature = "gpu")]
pub use backend::{GpuContext, SceneContext, SceneHook, WgpuRenderer};
pub use camera::{
    heading_deg_from_quat, ned_to_render, rotate_body_to_ned, yaw_quat, Camera, CameraMode,
    CameraRig, Mat4,
};
pub use gpu_backend::GpuRenderer;
#[cfg(feature = "gpu")]
pub use menu::MenuTexture;
pub use menu::{render_menu_quad, render_menu_text, MenuQuad, MenuRenderer};
pub use renderer::{FrameData, Renderer};
pub use software::SoftwareRenderer;

/// Stable module name used in telemetry and error messages.
pub fn module_name() -> &'static str {
    "rendering"
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_types::state::A320PhysicsState;
    use sim_types::SimError;

    fn sample_state() -> sim_types::state::AircraftState {
        let mut s = sim_types::state::AircraftState::default();
        s.physics = A320PhysicsState::parked();
        s.physics.position_ned = [100.0, 200.0, -1000.0];
        s.physics.quat = yaw_quat(0.0);
        s.physics.eas_m_s = 140.0; // ~272 kt
        s.nav.heading_true_deg = 123.4;
        s
    }

    fn sample_frame<'a>(state: &'a sim_types::state::AircraftState, hud: &'a str) -> FrameData<'a> {
        FrameData {
            camera_mode: CameraMode::Cockpit,
            state: *state,
            hud,
            debug_overlay: false,
        }
    }

    #[test]
    fn hud_contains_altitude_and_heading_values_from_frame_data() {
        let state = sample_state(); // altitude = 1000 m, heading = 123.4 deg
        let frame = sample_frame(&state, "PFD 140 KT");
        let out = SoftwareRenderer::new().render_to_string(&frame);
        assert!(out.contains("1000"), "altitude missing:\n{out}");
        assert!(out.contains("123"), "heading missing:\n{out}");
        assert!(out.contains("PFD 140 KT"), "instrument string missing:\n{out}");
        assert!(out.contains("COCKPIT"), "camera mode label missing:\n{out}");
    }

    #[test]
    fn camera_rig_switch_works_for_all_modes() {
        let state = sample_state();
        let mut rig = CameraRig::new();
        assert_eq!(rig.mode(), CameraMode::External);
        for mode in [
            CameraMode::Cockpit,
            CameraMode::External,
            CameraMode::Chase,
            CameraMode::Free,
        ] {
            rig.set_mode(mode);
            assert_eq!(rig.mode(), mode);
            assert_eq!(rig.camera(&state).mode, mode);
        }
    }

    #[test]
    fn chase_camera_position_rotates_with_heading() {
        let mut state = sample_state();
        let mut rig = CameraRig::new();
        rig.set_mode(CameraMode::Chase);

        state.physics.quat = yaw_quat(0.0);
        let north = rig.target_eye_ned(&state);
        state.physics.quat = yaw_quat(std::f64::consts::FRAC_PI_2); // 90 deg east
        let east = rig.target_eye_ned(&state);

        // At psi=0 the chase eye trails south (x smaller); at psi=90 it trails
        // west (y smaller). Same altitude offset in both cases.
        assert!(north[0] < east[0], "north={north:?} east={east:?}");
        assert!(north[1] > east[1], "north={north:?} east={east:?}");
        assert!((north[2] - east[2]).abs() < 1e-9);
        assert!((north[0] - (100.0 - 220.0)).abs() < 1e-9, "{north:?}");
        assert!((east[1] - (200.0 - 220.0)).abs() < 1e-9, "{east:?}");
    }

    #[test]
    fn camera_rig_tick_is_deterministic_and_interpolates() {
        let state = sample_state();
        let mut a = CameraRig::new();
        let mut b = CameraRig::new();
        let ca = a.tick(&state);
        let cb = b.tick(&state);
        assert_eq!(ca, cb);
        let target = a.target_eye_ned(&state);
        assert!((ca.eye_ned[0] - target[0]).abs() < 1e-9); // first tick snaps
        let c2 = a.tick(&state);
        assert_eq!(c2, ca); // target unchanged => no further movement
    }

    #[test]
    fn software_renderer_is_deterministic() {
        let state = sample_state();
        let frame = sample_frame(&state, "ALT 1000 / HDG 123");
        let mut r = SoftwareRenderer::new();
        let first = r.render_to_string(&frame);
        let second = r.render_to_string(&frame);
        assert_eq!(first, second);
        assert_eq!(r.buffer(), first);
        assert_eq!(r.backend_name(), "software-ascii");
    }

    #[test]
    fn software_renderer_trait_methods_work() {
        let state = sample_state();
        let frame = sample_frame(&state, "HUD");
        let mut r: SoftwareRenderer = SoftwareRenderer::new();
        Renderer::resize(&mut r, 40, 12);
        Renderer::camera(&mut r, Camera { fov_deg: 70.0, ..Camera::default() });
        assert_eq!(Renderer::present(&mut r, &frame), Ok(()));
        assert!(!r.buffer().is_empty());
    }

    #[test]
    fn debug_overlay_adds_diagnostics() {
        let state = sample_state();
        let mut frame = sample_frame(&state, "X");
        let plain = SoftwareRenderer::new().render_to_string(&frame);
        frame.debug_overlay = true;
        let dbg = SoftwareRenderer::new().render_to_string(&frame);
        assert!(!plain.contains("[DBG]"));
        assert!(dbg.contains("[DBG]"));
    }

    #[test]
    fn gpu_stub_returns_not_implemented() {
        let state = sample_state();
        let frame = sample_frame(&state, "HUD");
        let mut gpu = GpuRenderer::new();
        let result = gpu.present(&frame);
        assert!(matches!(result, Err(SimError::NotImplemented(_))), "{result:?}");
        assert_eq!(gpu.backend_name(), "gpu-wgpu-stub");
        gpu.resize(1920, 1080);
        assert_eq!(gpu.dimensions(), (1920, 1080));
    }

    #[test]
    fn heading_from_quat_matches_yaw_quat() {
        assert!(heading_deg_from_quat(yaw_quat(0.0)).abs() < 1e-9);
        assert!((heading_deg_from_quat(yaw_quat(std::f64::consts::FRAC_PI_2)) - 90.0).abs() < 1e-9);
    }

    #[test]
    fn rotate_body_to_ned_identity_is_noop() {
        assert_eq!(rotate_body_to_ned([1.0, 0.0, 0.0, 0.0], [1.0, 2.0, 3.0]), [1.0, 2.0, 3.0]);
    }

    #[test]
    fn module_name_is_stable() {
        assert_eq!(module_name(), "rendering");
    }
}
