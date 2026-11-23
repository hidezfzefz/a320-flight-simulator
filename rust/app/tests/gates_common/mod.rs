//! Shared helpers for the Phase 4 acceptance gates (TEAM E / ROLE 1).
//!
//! This is a *support module*, not a test binary: Cargo only compiles top-level
//! `.rs` files in `tests/` as test crates. Gate test files do `mod gates_common;`
//! to reuse it.
//!
//! The integrated orchestrator (`rust/app/src/simulation.rs`) is pulled into
//! each gate test by path so the gates exercise the *real* application code,
//! not a reimplementation of it. `simulation.rs` deliberately depends only on
//! public subsystem APIs, so this inclusion compiles cleanly.

#![allow(dead_code)]

#[path = "../../src/simulation.rs"]
pub mod simulation;

use std::path::PathBuf;

use cockpit::CockpitAction;
use sim_types::state::AircraftState;
use sim_types::units::{rad_to_deg, M_S_TO_KT};
use ui::{FlightSetup, StartMode, WeatherPreset};

/// Repo root, derived from the app crate manifest (never from the CWD).
pub fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// Directory where every gate writes its telemetry artifact.
pub fn artifacts_dir() -> PathBuf {
    repo_root().join("docs/development/artifacts")
}

/// Write a telemetry artifact and return its full path.
///
/// Each gate uses a distinct file name so parallel test execution cannot
/// interleave writes. Failures are propagated as test panics: a gate that
/// cannot record evidence is not a passing gate.
pub fn write_artifact(name: &str, content: &str) -> PathBuf {
    let dir = artifacts_dir();
    std::fs::create_dir_all(&dir)
        .unwrap_or_else(|e| panic!("cannot create artifacts dir {}: {e}", dir.display()));
    let path = dir.join(name);
    std::fs::write(&path, content)
        .unwrap_or_else(|e| panic!("cannot write artifact {}: {e}", path.display()));
    path
}

/// Euler angles from the frozen quaternion convention `[w, x, y, z]`.
/// Returns (roll, pitch, heading) in radians.
pub fn quat_to_euler(q: &[f64; 4]) -> (f64, f64, f64) {
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    let r11 = 1.0 - 2.0 * (y * y + z * z);
    let r21 = 2.0 * (x * y + w * z);
    let r31 = 2.0 * (x * z - w * y);
    let r32 = 2.0 * (y * z + w * x);
    let r33 = 1.0 - 2.0 * (x * x + y * y);
    (r32.atan2(r33), (-r31).clamp(-1.0, 1.0).asin(), r21.atan2(r11))
}

pub fn pitch_deg(state: &AircraftState) -> f64 {
    rad_to_deg(quat_to_euler(&state.physics.quat).1)
}

pub fn bank_deg(state: &AircraftState) -> f64 {
    rad_to_deg(quat_to_euler(&state.physics.quat).0)
}

pub fn heading_deg(state: &AircraftState) -> f64 {
    rad_to_deg(quat_to_euler(&state.physics.quat).2).rem_euclid(360.0)
}

pub fn ias_kt(state: &AircraftState) -> f64 {
    state.physics.eas_m_s * M_S_TO_KT
}

pub fn altitude_m(state: &AircraftState) -> f64 {
    state.physics.altitude_m()
}

/// All physics scalars/arrays finite and quaternion still a unit quaternion.
pub fn assert_state_healthy(state: &AircraftState, context: &str) {
    let p = &state.physics;
    let arrays: [(&str, &[f64]); 8] = [
        ("position_ned", &p.position_ned),
        ("velocity_ned", &p.velocity_ned),
        ("quat", &p.quat),
        ("pqr", &p.pqr),
        ("elevator/aileron/rudder", &[p.elevator_rad, p.aileron_rad, p.rudder_rad]),
        ("throttle", &p.throttle),
        ("n1", &p.n1),
        ("thrust_n", &p.thrust_n),
    ];
    for (name, values) in arrays {
        for (i, v) in values.iter().enumerate() {
            assert!(v.is_finite(), "{context}: {name}[{i}] = {v}");
        }
    }
    let norm = p.quat.iter().map(|q| q * q).sum::<f64>().sqrt();
    assert!((norm - 1.0).abs() < 1e-3, "{context}: quaternion norm {norm}");
}

/// Build the real integrated simulator with a reproducible setup.
/// Wind is set to zero unless a gate explicitly asks otherwise, so the
/// measured control response is attributable to the applied cockpit actions.
pub fn new_sim(mode: StartMode) -> simulation::Simulator {
    let mut sim = simulation::Simulator::new().expect("Simulator::new");
    let mut setup = FlightSetup::new();
    setup.set_airport_icao("KSFO").expect("airport");
    setup.set_start_mode(mode);
    setup.set_weather(WeatherPreset::Clear);
    sim.configure(setup).expect("configure");
    sim.set_wind(270.0, 0.0);
    sim
}

/// Advance `n` fixed steps, optionally checking state health every step.
pub fn step_n(sim: &mut simulation::Simulator, n: usize, check: bool) {
    for i in 0..n {
        sim.step().unwrap_or_else(|e| panic!("step {i} failed: {e:?}"));
        if check {
            assert_state_healthy(&sim.state, &format!("step {}", sim.step_count()));
        }
    }
}

/// CSV telemetry recorder shared by the flight gates.
pub struct Telemetry {
    header: String,
    rows: Vec<String>,
}

impl Telemetry {
    pub fn new(header: &str) -> Self {
        Self { header: header.to_string(), rows: Vec::new() }
    }

    pub fn push(&mut self, row: String) {
        self.rows.push(row);
    }

    /// Record one row from a live integrated simulator.
    pub fn sample(&mut self, sim: &simulation::Simulator, phase: &str) {
        let s = &sim.state;
        let (roll, pitch, heading) = quat_to_euler(&s.physics.quat);
        self.push(format!(
            "{},{},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.2},{:.2},{:.2},{},{:.3},{:.3},{:.3},{:.3}",
            phase,
            sim.step_count(),
            sim.step_count() as f64 / 120.0,
            s.physics.position_ned[0],
            s.physics.position_ned[1],
            altitude_m(s),
            ias_kt(s),
            rad_to_deg(pitch),
            rad_to_deg(roll),
            heading.to_degrees().rem_euclid(360.0),
            -s.physics.velocity_ned[2],
            s.physics.alpha_rad,
            s.physics.elevator_rad,
            s.physics.aileron_rad,
            s.physics.rudder_rad,
            s.physics.throttle[0],
            s.physics.on_ground,
            s.physics.gear_position,
            s.hydraulic.pressure_pa[0],
            s.electrical.ac_bus_1_v,
        ));
    }

    pub fn save(&self, name: &str) -> PathBuf {
        let mut out = String::new();
        out.push_str("# TEAM E / ROLE 1 acceptance telemetry. Simulation output, not flight-test data.\n");
        out.push_str("# phase,step,t_s,north_m,east_m,alt_m,ias_kt,pitch_deg,bank_deg,hdg_deg,climb_m_s,alpha_rad,elev_rad,ail_rad,rudd_rad,thr1,on_ground,gear,hyd_green_pa,ac_bus_1_v\n");
        out.push_str(&self.header);
        out.push('\n');
        for row in &self.rows {
            out.push_str(row);
            out.push('\n');
        }
        write_artifact(name, &out)
    }

    pub fn len(&self) -> usize {
        self.rows.len()
    }
}

/// Apply a cockpit action through the *only* documented input path.
pub fn act(sim: &mut simulation::Simulator, action: CockpitAction) {
    sim.apply_action(action).unwrap_or_else(|e| panic!("apply_action failed: {e:?}"));
}

/// Whether a graphical display is reachable in this environment.
/// Used by Gate D to decide between running and honestly ignoring the
/// window-creation test. A socket alone is not enough on Wayland; any one
/// of the standard environment variables is accepted as the capability hint.
pub fn display_available() -> bool {
    let has_env = ["DISPLAY", "WAYLAND_DISPLAY"].iter().any(|k| {
        std::env::var(k).map(|v| !v.trim().is_empty()).unwrap_or(false)
    });
    let x_socket = std::path::Path::new("/tmp/.X11-unix")
        .read_dir()
        .map(|mut d| d.any(|e| e.ok().map(|x| x.path().extension().and_then(|s| s.to_str()) == Some("X")).unwrap_or(false)))
        .unwrap_or(false);
    has_env && (x_socket || std::env::var("WAYLAND_DISPLAY").is_ok())
}
