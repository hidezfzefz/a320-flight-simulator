//! Dependency-free ASCII HUD / cockpit framing renderer for developer + CLI use.
//!
//! This is a **real, deterministic 2D text renderer**, not a 3D pipeline: it
//! produces a compact framed panel with flight values derived from the
//! [`FrameData`] snapshot plus the preformatted instrument string. It can keep
//! the result in a `String` buffer or write it to stdout.

use sim_types::SimError;

use crate::camera::Camera;
use crate::renderer::{FrameData, Renderer};

const M_TO_FT: f64 = 3.280839895;
const M_S_TO_KT: f64 = 1.943844492;
const M_S_TO_FPM: f64 = 196.8503937;

/// A text-only "renderer" for terminals, logs and automated tests.
///
/// Fidelity: schematic alphanumeric HUD — no perspective projection, meshes,
/// textures, lighting or scenery. See `rust/rendering/README.md`.
#[derive(Clone, Debug)]
pub struct SoftwareRenderer {
    /// Text-grid width in columns (used to size the frame border).
    pub width: u32,
    /// Text-grid height in rows (advisory; the panel is content-sized).
    pub height: u32,
    buffer: String,
    camera: Camera,
    write_stdout: bool,
}

impl Default for SoftwareRenderer {
    fn default() -> Self {
        Self::new()
    }
}

impl SoftwareRenderer {
    pub fn new() -> Self {
        SoftwareRenderer {
            width: 80,
            height: 24,
            buffer: String::new(),
            camera: Camera::default(),
            write_stdout: false,
        }
    }

    /// Builder: when enabled, [`Renderer::present`] also writes the frame to
    /// stdout (flushed). The returned buffer is identical either way.
    pub fn with_stdout(mut self, enabled: bool) -> Self {
        self.write_stdout = enabled;
        self
    }

    pub fn set_stdout(&mut self, enabled: bool) {
        self.write_stdout = enabled;
    }

    /// Human-readable renderer type name.
    pub fn backend_name(&self) -> &'static str {
        "software-ascii"
    }

    /// Most recently produced frame (empty before the first `present`/render).
    pub fn buffer(&self) -> &str {
        &self.buffer
    }

    /// Current camera snapshot stored via [`Renderer::camera`].
    pub fn camera(&self) -> &Camera {
        &self.camera
    }

    /// Render `frame` into the internal buffer and return a copy as a `String`.
    /// Pure with respect to the frame: identical inputs give identical output.
    pub fn render_to_string(&mut self, frame: &FrameData<'_>) -> String {
        self.buffer = self.build_frame(frame);
        self.buffer.clone()
    }

    fn build_frame(&self, frame: &FrameData<'_>) -> String {
        let interior = self.interior_width();
        let mut out = String::with_capacity((interior + 3) * 16);

        push_border(&mut out, interior);
        push_line(&mut out, "A320 SOFTWARE HUD  [developer/CLI - NOT 3D]", interior);
        push_line(
            &mut out,
            &format!(
                "MODE {:<8} DISPLAY {}x{}  EYE_NED({:.0},{:.0},{:.0})",
                frame.camera_mode.label(),
                self.width,
                self.height,
                self.camera.eye_ned[0],
                self.camera.eye_ned[1],
                self.camera.eye_ned[2]
            ),
            interior,
        );
        push_border(&mut out, interior);

        let p = &frame.state.physics;
        let altitude_m = p.altitude_m();
        let altitude_ft = altitude_m * M_TO_FT;
        let heading_deg = frame.state.nav.heading_true_deg.rem_euclid(360.0);
        let ias_kt = p.eas_m_s * M_S_TO_KT;
        // NED z is down, so -vz is climb rate (positive = climbing).
        let vsi_fpm = -p.velocity_ned[2] * M_S_TO_FPM;

        push_line(
            &mut out,
            &format!(
                "ALT {:>7.0} m / {:>7.0} ft    HDG {:>5.0}",
                altitude_m, altitude_ft, heading_deg
            ),
            interior,
        );
        push_line(
            &mut out,
            &format!("IAS {:>5.0} kt    VSI {:>+6.0} fpm", ias_kt, vsi_fpm),
            interior,
        );
        push_line(
            &mut out,
            &format!(
                "PITCH {:>+5.1} deg  ROLL {:>+5.1} deg",
                pitch_deg(p.quat),
                roll_deg(p.quat)
            ),
            interior,
        );

        if frame.debug_overlay {
            push_border(&mut out, interior);
            push_line(&mut out, "[DBG] render debug overlay", interior);
            push_line(
                &mut out,
                &format!(
                    "[DBG] camera={:?} fov={:.0} mode={}",
                    self.camera.mode, self.camera.fov_deg, frame.camera_mode.label()
                ),
                interior,
            );
            push_line(
                &mut out,
                &format!(
                    "[DBG] pos_ned=({:.1},{:.1},{:.1}) q=({:.3},{:.3},{:.3},{:.3})",
                    p.position_ned[0],
                    p.position_ned[1],
                    p.position_ned[2],
                    p.quat[0],
                    p.quat[1],
                    p.quat[2],
                    p.quat[3]
                ),
                interior,
            );
            push_line(
                &mut out,
                &format!("[DBG] warnings={:#x} failed={}", frame.state.warnings, frame.state.failure_active),
                interior,
            );
        }

        push_border(&mut out, interior);
        push_line(&mut out, "INSTRUMENTS (verbatim from instruments crate):", interior);
        for line in frame.hud.lines() {
            push_line(&mut out, line, interior);
        }
        push_border(&mut out, interior);
        out
    }

    fn interior_width(&self) -> usize {
        // At least 40 columns so labels stay legible in very small terminals.
        (self.width as usize).saturating_sub(2).max(40)
    }
}

impl Renderer for SoftwareRenderer {
    fn present(&mut self, frame: &FrameData<'_>) -> Result<(), SimError> {
        self.buffer = self.build_frame(frame);
        if self.write_stdout {
            use std::io::Write;
            let mut stdout = std::io::stdout().lock();
            stdout
                .write_all(self.buffer.as_bytes())
                .map_err(|e| SimError::Io(format!("stdout write: {e}")))?;
            stdout
                .flush()
                .map_err(|e| SimError::Io(format!("stdout flush: {e}")))?;
        }
        Ok(())
    }

    fn resize(&mut self, w: u32, h: u32) {
        self.width = w;
        self.height = h;
    }

    fn camera(&mut self, cam: Camera) {
        self.camera = cam;
    }
}

fn push_border(out: &mut String, interior: usize) {
    out.push('+');
    out.push_str(&"-".repeat(interior));
    out.push_str("+\n");
}

/// Append one row, clipped/padded to exactly `interior` characters.
fn push_line(out: &mut String, text: &str, interior: usize) {
    out.push_str("| ");
    let avail = interior.saturating_sub(2);
    let clipped: String = text.chars().take(avail).collect();
    out.push_str(&clipped);
    for _ in clipped.chars().count()..avail {
        out.push(' ');
    }
    out.push_str(" |\n");
}

/// Euler pitch from quaternion `[w,x,y,z]`, in degrees. Documented
/// approximation of the standard NED attitude extraction.
fn pitch_deg(q: [f64; 4]) -> f64 {
    let [w, x, y, z] = q;
    let sin_theta = -(2.0 * (w * y - z * x)).clamp(-1.0, 1.0);
    sin_theta.asin().to_degrees()
}

/// Euler roll from quaternion `[w,x,y,z]`, in degrees.
fn roll_deg(q: [f64; 4]) -> f64 {
    let [w, x, y, z] = q;
    let sinr_cosp = 2.0 * (w * x + y * z);
    let cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    sinr_cosp.atan2(cosr_cosp).to_degrees()
}
