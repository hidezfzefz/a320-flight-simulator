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
