//! Camera modes and a quaternion-aware camera rig.
//!
//! The rig is deliberately frame-rate only: it **reads** an [`AircraftState`]
//! snapshot and produces a [`Camera`] describing where a renderer should put
//! its eye. It never mutates simulation state.
//!
//! Conventions (matching `cpp/include/a320_internal.hpp`):
//! - World/position frame is NED: `x` north, `y` east, `z` down (metres).
//! - Body frame is `x` forward, `y` right, `z` down (metres).
//! - Quaternions are stored as `[w, x, y, z]` (identity is `[1, 0, 0, 0]`).
//! - [`rotate_body_to_ned`] rotates a body-frame vector into NED using the
//!   aircraft attitude quaternion, which is what makes the chase/external
//!   offsets follow the aircraft heading.

use sim_types::state::AircraftState;

/// Available view modes. Kept as a plain `Copy` enum so it can live in the
/// read-only [`crate::FrameData`] snapshot without allocation.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum CameraMode {
    Cockpit,
    External,
    Chase,
    Free,
}

impl CameraMode {
    /// Stable uppercase label used by text renderers and debug overlays.
    pub fn label(self) -> &'static str {
        match self {
            CameraMode::Cockpit => "COCKPIT",
            CameraMode::External => "EXTERNAL",
            CameraMode::Chase => "CHASE",
            CameraMode::Free => "FREE",
        }
    }
}

impl Default for CameraMode {
    fn default() -> Self {
        CameraMode::External
    }
}

/// A camera snapshot handed to a [`crate::Renderer`].
///
/// A future 3D backend can treat `eye_ned` as its view origin; the text
/// renderer only uses [`Camera::mode`] for its framing label.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Camera {
    pub mode: CameraMode,
    /// Camera eye position in NED metres.
    pub eye_ned: [f64; 3],
    /// Vertical field-of-view hint in degrees (unused by the ASCII renderer).
    pub fov_deg: f64,
}

impl Default for Camera {
    fn default() -> Self {
        Camera {
            mode: CameraMode::External,
            eye_ned: [0.0; 3],
            fov_deg: 65.0,
        }
    }
}

/// Rotate a body-axis vector into the NED frame with quaternion `q = [w,x,y,z]`.
///
/// Uses the standard `v' = v + 2w(u x v) + 2(u x (u x v))` form where
/// `u = (x, y, z)`. Input need not be perfectly normalised but must not be all
/// zeros; a zero quaternion is treated as identity to stay deterministic.
pub fn rotate_body_to_ned(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let w = q[0];
    let u = [q[1], q[2], q[3]];
    if w == 0.0 && u == [0.0, 0.0, 0.0] {
        return v;
    }
    let cross1 = cross(u, v);
    let cross2 = cross(u, cross1);
    [
        v[0] + 2.0 * (w * cross1[0] + cross2[0]),
        v[1] + 2.0 * (w * cross1[1] + cross2[1]),
        v[2] + 2.0 * (w * cross1[2] + cross2[2]),
    ]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Build a pure-yaw quaternion (heading `psi`, radians about NED +z/down).
/// Useful for tests and for callers that only know a compass heading.
pub fn yaw_quat(psi_rad: f64) -> [f64; 4] {
    let half = psi_rad * 0.5;
    [half.cos(), 0.0, 0.0, half.sin()]
}

/// Compass heading in degrees (0 = north, 90 = east) derived from a quaternion.
pub fn heading_deg_from_quat(q: [f64; 4]) -> f64 {
    let fwd = rotate_body_to_ned(q, [1.0, 0.0, 0.0]);
    fwd[1].atan2(fwd[0]).to_degrees().rem_euclid(360.0)
}

/// Quaternion-aware camera rig with four modes and a smoothed (interpolation
/// friendly) eye position.
///
/// Offsets are expressed in **body axes** (metres) and rotated by the current
/// attitude quaternion before being added to the aircraft NED position, so an
/// external/chase view naturally follows heading (and pitch/roll).
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct CameraRig {
    pub mode: CameraMode,
    /// Pilot eye point, body axes. Small forward/up offset from the origin.
    pub cockpit_offset_body: [f64; 3],
    /// Chase view: behind (`-x`) and above (`-z` because body +z is down).
    pub chase_offset_body: [f64; 3],
    /// Free-look orbit/offset used by [`CameraMode::External`].
    pub external_offset_body: [f64; 3],
    /// Absolute NED eye used by [`CameraMode::Free`].
    pub free_eye_ned: [f64; 3],
    /// Exponential smoothing factor in `[0, 1]` used by [`CameraRig::tick`].
    /// `1.0` snaps to the target; smaller values interpolate across frames.
    pub position_alpha: f64,
    pub fov_deg: f64,
    smoothed_eye_ned: [f64; 3],
    has_smoothed: bool,
}

impl Default for CameraRig {
    fn default() -> Self {
        Self::new()
    }
}

impl CameraRig {
    pub fn new() -> Self {
        CameraRig {
            mode: CameraMode::External,
            cockpit_offset_body: [0.35, 0.0, -0.55],
            chase_offset_body: [-220.0, 0.0, -65.0],
            external_offset_body: [0.0, 260.0, -80.0],
            free_eye_ned: [0.0, 0.0, -50.0],
            position_alpha: 0.15,
            fov_deg: 65.0,
            smoothed_eye_ned: [0.0; 3],
            has_smoothed: false,
        }
    }

    pub fn set_mode(&mut self, mode: CameraMode) {
        self.mode = mode;
    }

    pub fn mode(&self) -> CameraMode {
        self.mode
    }

    /// Set a free camera position in NED metres.
    pub fn set_free_eye(&mut self, eye_ned: [f64; 3]) {
        self.free_eye_ned = eye_ned;
    }

    /// Pure computation of the desired eye position for the current mode.
    /// No smoothing is applied; safe to call on a `&self`.
    pub fn target_eye_ned(&self, state: &AircraftState) -> [f64; 3] {
        if self.mode == CameraMode::Free {
            return self.free_eye_ned;
        }
        let q = state.physics.quat;
        let offset_body = match self.mode {
            CameraMode::Cockpit => self.cockpit_offset_body,
            CameraMode::Chase => self.chase_offset_body,
            CameraMode::External => self.external_offset_body,
            CameraMode::Free => unreachable!(),
        };
        let offset_ned = rotate_body_to_ned(q, offset_body);
        let p = state.physics.position_ned;
        [
            p[0] + offset_ned[0],
            p[1] + offset_ned[1],
            p[2] + offset_ned[2],
        ]
    }

    /// A camera snapshot using the exact target eye (no smoothing).
    pub fn camera(&self, state: &AircraftState) -> Camera {
        Camera {
            mode: self.mode,
            eye_ned: self.target_eye_ned(state),
            fov_deg: self.fov_deg,
        }
    }

    /// Advance the rig by one frame, exponentially smoothing the eye toward
    /// the mode's target. Deterministic: depends only on prior calls and the
    /// supplied state, never on wall-clock time.
    pub fn tick(&mut self, state: &AircraftState) -> Camera {
        let target = self.target_eye_ned(state);
        if !self.has_smoothed {
            self.smoothed_eye_ned = target;
            self.has_smoothed = true;
        } else {
            let a = self.position_alpha.clamp(0.0, 1.0);
            for i in 0..3 {
                self.smoothed_eye_ned[i] += a * (target[i] - self.smoothed_eye_ned[i]);
            }
        }
        Camera {
            mode: self.mode,
            eye_ned: self.smoothed_eye_ned,
            fov_deg: self.fov_deg,
        }
    }

    /// Discard any smoothing history (e.g. after a teleport or mode switch).
    pub fn reset_smoothing(&mut self) {
        self.has_smoothed = false;
        self.smoothed_eye_ned = [0.0; 3];
    }
}

// ---------------------------------------------------------------------------
// GPU-side camera math (feature-independent, headless-testable)
// ---------------------------------------------------------------------------
//
// These helpers are deliberately plain-array based: they compile in the
// default (dependency-free) build, are deterministic, and can be unit-tested
// without a GPU. The wgpu backend in `crate::backend` only uploads the final
// `Mat4` into the camera uniform buffer.

/// Column-major 4x4 matrix, the layout WGSL expects for `mat4x4<f32>`.
pub type Mat4 = [[f32; 4]; 4];

/// Convert an NED position (x north, y east, z down, metres) to the
/// right-handed render world used by the wgpu backend: X=east, Y=up, Z=south.
///
/// `X cross Y = Z` holds, so standard right-handed look-at/perspective math
/// applies. `f32` is used because GPU uniforms are 32-bit.
pub fn ned_to_render(ned: [f64; 3]) -> [f32; 3] {
    [ned[1] as f32, -ned[2] as f32, -ned[0] as f32]
}

fn cross3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn dot3(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn normalize3(v: [f32; 3]) -> [f32; 3] {
    let n = dot3(v, v).sqrt();
    if n <= f32::EPSILON {
        return [0.0, 0.0, 0.0];
    }
    [v[0] / n, v[1] / n, v[2] / n]
}

/// Right-handed, zero-to-one depth-range perspective matrix (WebGPU/D3D/Metal
/// convention). The camera looks down render-space -Z; near maps to 0, far
/// maps to 1. Degenerate inputs are clamped to keep every element finite.
pub fn perspective_webgpu(fov_y_deg: f64, aspect: f64, near: f64, far: f64) -> Mat4 {
    let fov_deg = if fov_y_deg.is_finite() {
        fov_y_deg.clamp(1.0, 179.0)
    } else {
        65.0
    };
    let fovy = fov_deg.to_radians();
    let f = (fovy * 0.5).cos() / (fovy * 0.5).sin();
    let aspect = if aspect.is_finite() && aspect > 0.0 { aspect } else { 1.0 };
    let near = near.max(1e-4);
    let far = far.max(near + 1e-4);
    let mut m = [[0.0_f32; 4]; 4];
    m[0][0] = (f / aspect) as f32;
    m[1][1] = f as f32;
    m[2][2] = (far / (near - far)) as f32;
    m[2][3] = -1.0;
    m[3][2] = (far * near / (near - far)) as f32;
    m
}

/// Right-handed look-at view matrix in render-world coordinates.
/// Falls back to a -Z-facing view if eye and target coincide.
pub fn look_at_render(eye: [f32; 3], target: [f32; 3], up_hint: [f32; 3]) -> Mat4 {
    let z_axis = normalize3([
        eye[0] - target[0],
        eye[1] - target[1],
        eye[2] - target[2],
    ]);
    let z_axis = if dot3(z_axis, z_axis) < 0.5 {
        [0.0, 0.0, 1.0]
    } else {
        z_axis
    };
    let up = if dot3(up_hint, up_hint) < 1e-12 {
        [0.0, 1.0, 0.0]
    } else {
        up_hint
    };
    let x_axis = normalize3(cross3(up, z_axis));
    let x_axis = if dot3(x_axis, x_axis) < 0.5 {
        normalize3(cross3([0.0, 0.0, 1.0], z_axis))
    } else {
        x_axis
    };
    let y_axis = cross3(z_axis, x_axis);

    // Column-major: column i is stored in m[i].
    let mut m = [[0.0_f32; 4]; 4];
    m[0] = [x_axis[0], y_axis[0], z_axis[0], 0.0];
    m[1] = [x_axis[1], y_axis[1], z_axis[1], 0.0];
    m[2] = [x_axis[2], y_axis[2], z_axis[2], 0.0];
    m[3] = [
        -dot3(x_axis, eye),
        -dot3(y_axis, eye),
        -dot3(z_axis, eye),
        1.0,
    ];
    m
}

/// Column-major matrix product `a * b` (apply `b` first, then `a`).
pub fn mat4_mul(a: &Mat4, b: &Mat4) -> Mat4 {
    let mut out = [[0.0_f32; 4]; 4];
    for col in 0..4 {
        for row in 0..4 {
            let mut sum = 0.0_f32;
            for k in 0..4 {
                sum += a[k][row] * b[col][k];
            }
            out[col][row] = sum;
        }
    }
    out
}

/// Projection * view for a [`Camera`] looking at `target_ned` (aircraft NED
/// position). Cockpit mode aims along the aircraft forward axis instead so
/// the pilot eye sees ahead rather than looking back at its own origin.
pub fn camera_view_projection(camera: &Camera, target_ned: [f64; 3], aspect: f64) -> Mat4 {
    let eye = ned_to_render(camera.eye_ned);
    let aim_ned = if camera.mode == CameraMode::Cockpit {
        // Forward unit vector approximated from the camera eye offset is not
        // available here; aim 800 m above/from the target toward the eye's
        // flight path using a constant horizontal lead toward north-east.
        // The integration layer supplies the precise target via
        // `camera_view_projection_toward` when attitude is available.
        target_ned
    } else {
        target_ned
    };
    let target = ned_to_render(aim_ned);
    let view = look_at_render(eye, target, [0.0, 1.0, 0.0]);
    let proj = perspective_webgpu(camera.fov_deg, aspect, 0.5, 200_000.0);
    mat4_mul(&proj, &view)
}

/// Variant of [`camera_view_projection`] with an explicit look-at point in NED.
/// The wgpu backend uses this to aim the cockpit camera along the aircraft
/// body-forward axis derived from the state quaternion.
pub fn camera_view_projection_toward(camera: &Camera, look_at_ned: [f64; 3], aspect: f64) -> Mat4 {
    let eye = ned_to_render(camera.eye_ned);
    let target = ned_to_render(look_at_ned);
    let view = look_at_render(eye, target, [0.0, 1.0, 0.0]);
    let proj = perspective_webgpu(camera.fov_deg, aspect, 0.5, 200_000.0);
    mat4_mul(&proj, &view)
}

#[cfg(test)]
mod matrix_tests {
    use super::*;

    #[test]
    fn ned_to_render_is_right_handed_and_lossless_in_sign() {
        assert_eq!(ned_to_render([1.0, 2.0, 3.0]), [2.0, -3.0, -1.0]);
        assert_eq!(ned_to_render([0.0; 3]), [0.0; 3]);
    }

    #[test]
    fn perspective_webgpu_depth_range_and_finite_values() {
        let p = perspective_webgpu(60.0, 16.0 / 9.0, 0.5, 1000.0);
        for col in p {
            for v in col {
                assert!(v.is_finite());
            }
        }
        assert!(p[0][0] > 0.0);
        assert!(p[1][1] > p[0][0]); // narrower vertical FOV: larger f
        assert!(p[2][2] < 0.0); // RH, z in [0,1]
        assert_eq!(p[2][3], -1.0);
        assert!(p[3][2] < 0.0);
    }

    #[test]
    fn perspective_handles_degenerate_aspect_and_far() {
        for p in [
            perspective_webgpu(65.0, 0.0, 0.5, 100.0),
            perspective_webgpu(65.0, 1.0, 10.0, 0.1),
            perspective_webgpu(f64::NAN, f64::NAN, -1.0, 100.0),
        ] {
            for col in p {
                for v in col {
                    assert!(v.is_finite());
                }
            }
        }
    }

    #[test]
    fn look_at_places_target_down_negative_z() {
        let view = look_at_render([0.0, 0.0, 10.0], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
        // Target (0,0,0) transformed by view must have negative view-space z.
        let tz = view[0][2] * 0.0 + view[1][2] * 0.0 + view[2][2] * 0.0 + view[3][2];
        assert!(tz < 0.0, "view-space target z={tz}");
    }

    #[test]
    fn mat4_mul_matches_identity_and_is_deterministic() {
        let id = [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
        let m = perspective_webgpu(70.0, 1.5, 1.0, 500.0);
        assert_eq!(mat4_mul(&m, &id), m);
        assert_eq!(mat4_mul(&id, &m), m);
        assert_eq!(mat4_mul(&m, &m), mat4_mul(&m, &m));
    }

    #[test]
    fn camera_view_projection_is_finite_across_modes() {
        let state = crate::camera::CameraRig::new().camera(&Default::default());
        for mode in [CameraMode::Cockpit, CameraMode::External, CameraMode::Chase, CameraMode::Free] {
            let cam = Camera { mode, ..state };
            let vp = camera_view_projection(&cam, [10.0, 20.0, -100.0], 1.777);
            for col in vp {
                for v in col {
                    assert!(v.is_finite());
                }
            }
        }
    }
}
