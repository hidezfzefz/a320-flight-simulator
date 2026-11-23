//! Manual-flight validation scenarios (TEAM C / ROLE 2).
//!
//! **SCRIPTED DEMONSTRATORS — NOT AIRCRAFT SYSTEMS.** Every control input in a
//! scenario is an explicit [`cockpit::CockpitAction`]; the small feedback loops
//! below only *choose the value of a cockpit action* from recorded telemetry.
//! They are deterministic test drivers, not an autopilot, an FBW law, or a
//! licensed flight-control system. The one path that does engage the aircraft's
//! autoflight model is [`run_experimental_ap`], which is labelled EXPERIMENTAL.
//!
//! This module is owned by TEAM C / ROLE 2. It is not wired into `main.rs` by
//! this role (the principal owns final integration); include it from the app or
//! from `rust/app/tests/manual_flight_diag.rs` via
//! `#[path = "../src/manual_flight.rs"] mod manual_flight;`.

use std::io;
use std::path::Path;

use cockpit::{CockpitAction, EngineId, FcuButton, FcuKnob, FlapDetent, GearLeverPosition};
use sim_types::SimError;
use ui::{FlightSetup, StartMode};

use crate::simulation::Simulator;

/// Repeatable manual-flight scenarios. All inputs are `CockpitAction`s.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ManualScenario {
    /// Ground taxi from the ready-for-takeoff state.
    Taxi,
    /// Takeoff roll and rotation on the runway.
    Takeoff,
    /// Climb away from the in-flight start.
    Climb,
    /// Bounded pitch-up / pitch-down step response.
    PitchChange,
    /// Small roll input and release (lateral-directional response).
    BankedTurn,
    /// Manual roll guidance towards a new heading (no AP).
    HeadingChange,
    /// Level flight using a labelled pitch-hold demonstrator.
    LevelFlight,
    /// Descent using the same pitch-hold demonstrator.
    Descent,
}

impl ManualScenario {
    pub const ALL: [Self; 8] = [
        Self::Taxi, Self::Takeoff, Self::Climb, Self::PitchChange,
        Self::BankedTurn, Self::HeadingChange, Self::LevelFlight, Self::Descent,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Self::Taxi => "taxi",
            Self::Takeoff => "takeoff",
            Self::Climb => "climb",
            Self::PitchChange => "pitch_change",
            Self::BankedTurn => "banked_turn",
            Self::HeadingChange => "heading_change",
            Self::LevelFlight => "level_flight",
            Self::Descent => "descent",
        }
    }

    pub fn start_mode(self) -> StartMode {
        match self {
            Self::Taxi | Self::Takeoff => StartMode::ReadyForTakeoff,
            _ => StartMode::InFlight,
        }
    }
}

/// One recorded telemetry row. All angles are degrees, rates rad/s, moments N·m.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct TelemetrySample {
    pub t_s: f64,
    pub altitude_m: f64,
    pub ias_kt: f64,
    pub pitch_deg: f64,
    pub bank_deg: f64,
    /// Heading from the quaternion with a *correct* rad→deg then wrap order.
    pub heading_deg: f64,
    pub beta_deg: f64,
    pub alpha_deg: f64,
    pub p_rad_s: f64,
    pub q_rad_s: f64,
    pub r_rad_s: f64,
    pub elevator_rad: f64,
    pub aileron_rad: f64,
    pub rudder_rad: f64,
    pub roll_mom_nm: f64,
    pub pitch_mom_nm: f64,
    pub yaw_mom_nm: f64,
    pub side_force_n: f64,
    pub qbar_pa: f64,
    pub throttle_1: f64,
    pub throttle_2: f64,
    pub on_ground: i32,
    pub ap_engaged: bool,
    pub fbw_law: fbw::ControlLaw,
    pub roll_demand_rad_s: f64,
    pub yaw_demand_rad_s: f64,
}

impl TelemetrySample {
    pub fn csv_header() -> &'static str {
        "t_s,altitude_m,ias_kt,pitch_deg,bank_deg,heading_deg,beta_deg,alpha_deg,\
         p_rad_s,q_rad_s,r_rad_s,elevator_rad,aileron_rad,rudder_rad,\
         roll_mom_nm,pitch_mom_nm,yaw_mom_nm,side_force_n,qbar_pa,\
         throttle_1,throttle_2,on_ground,ap_engaged,fbw_law,roll_demand_rad_s,yaw_demand_rad_s"
    }

    pub fn csv_row(&self) -> String {
        format!(
            "{:.6},{:.4},{:.4},{:.4},{:.4},{:.4},{:.5},{:.5},\
             {:.6},{:.6},{:.6},{:.6},{:.6},{:.6},\
             {:.3},{:.3},{:.3},{:.3},{:.3},\
             {:.4},{:.4},{},{},{},{:.6},{:.6}",
            self.t_s, self.altitude_m, self.ias_kt, self.pitch_deg, self.bank_deg,
            self.heading_deg, self.beta_deg, self.alpha_deg,
            self.p_rad_s, self.q_rad_s, self.r_rad_s,
            self.elevator_rad, self.aileron_rad, self.rudder_rad,
            self.roll_mom_nm, self.pitch_mom_nm, self.yaw_mom_nm,
            self.side_force_n, self.qbar_pa,
            self.throttle_1, self.throttle_2, self.on_ground,
            if self.ap_engaged { 1 } else { 0 }, self.fbw_law.as_str(),
            self.roll_demand_rad_s, self.yaw_demand_rad_s,
        )
    }

    /// True if every numeric telemetry field is finite.
    pub fn is_finite(&self) -> bool {
        let fields = [
            self.t_s, self.altitude_m, self.ias_kt, self.pitch_deg, self.bank_deg,
            self.heading_deg, self.beta_deg, self.alpha_deg, self.p_rad_s, self.q_rad_s,
            self.r_rad_s, self.elevator_rad, self.aileron_rad, self.rudder_rad,
            self.roll_mom_nm, self.pitch_mom_nm, self.yaw_mom_nm, self.side_force_n,
            self.qbar_pa, self.throttle_1, self.throttle_2,
            self.roll_demand_rad_s, self.yaw_demand_rad_s,
        ];
        fields.iter().all(|v| v.is_finite())
    }
}

/// Deterministic recording of one scenario.
#[derive(Clone, Debug)]
pub struct ScenarioReport {
    pub name: String,
    pub samples: Vec<TelemetrySample>,
    pub steps: u64,
}

impl ScenarioReport {
    pub fn to_csv(&self) -> String {
        let mut out = String::new();
        out.push_str("# scenario=");
        out.push_str(&self.name);
        out.push('\n');
        out.push_str(TelemetrySample::csv_header());
        out.push('\n');
        for s in &self.samples {
            out.push_str(&s.csv_row());
            out.push('\n');
        }
        out
    }

    /// Write the recording to `path` (directories are not auto-created).
    pub fn write_csv(&self, path: &Path) -> io::Result<()> {
        std::fs::write(path, self.to_csv())
    }

    pub fn all_finite(&self) -> bool {
        self.samples.iter().all(|s| s.is_finite())
    }
}

/// Heading from a body→NED quaternion, correctly converted from rad to deg
/// *before* wrapping. The `nav.heading_true_deg` display path has a known
/// radians-wrapped-as-degrees defect; this helper is used only for telemetry.
pub fn heading_deg_from_quat(q: [f64; 4]) -> f64 {
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    let r11 = 1.0 - 2.0 * (y * y + z * z);
    let r21 = 2.0 * (x * y + w * z);
    (r21.atan2(r11) * sim_types::units::RAD_TO_DEG).rem_euclid(360.0)
}

/// Roll and pitch Euler angles from the same quaternion convention as the C++
/// `quat_to_euler` (`phi` positive = right wing down).
pub fn attitude_from_quat(q: [f64; 4]) -> (f64, f64) {
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    let r31 = 2.0 * (x * z - w * y);
    let r32 = 2.0 * (y * z + w * x);
    let r33 = 1.0 - 2.0 * (x * x + y * y);
    (r32.atan2(r33), (-r31).clamp(-1.0, 1.0).asin())
}

fn sample(sim: &Simulator) -> TelemetrySample {
    let p = &sim.state.physics;
    let (phi, theta) = attitude_from_quat(p.quat);
    let d = sim.fbw.demanded_rates();
    TelemetrySample {
        t_s: sim.state.t,
        altitude_m: p.altitude_m(),
        ias_kt: sim_types::units::m_s_to_kt(p.eas_m_s),
        pitch_deg: theta * sim_types::units::RAD_TO_DEG,
        bank_deg: phi * sim_types::units::RAD_TO_DEG,
        heading_deg: heading_deg_from_quat(p.quat),
        beta_deg: p.beta_rad * sim_types::units::RAD_TO_DEG,
        alpha_deg: p.alpha_rad * sim_types::units::RAD_TO_DEG,
        p_rad_s: p.pqr[0],
        q_rad_s: p.pqr[1],
        r_rad_s: p.pqr[2],
        elevator_rad: p.elevator_rad,
        aileron_rad: p.aileron_rad,
        rudder_rad: p.rudder_rad,
        roll_mom_nm: p.roll_mom,
        pitch_mom_nm: p.pitch_mom,
        yaw_mom_nm: p.yaw_mom,
        side_force_n: p.side_force_n,
        qbar_pa: p.qbar_pa,
        throttle_1: p.throttle[0],
        throttle_2: p.throttle[1],
        on_ground: p.on_ground,
        ap_engaged: sim.state.autoflight.engaged,
        fbw_law: sim.fbw.law(),
        roll_demand_rad_s: d.roll_rate_rad_s,
        yaw_demand_rad_s: d.yaw_rate_rad_s,
    }
}

/// Configure a simulator for a scenario. This is initial-condition setup, not a
/// control input: all in-flight changes afterwards go through CockpitActions.
pub fn configure(sim: &mut Simulator, scenario: ManualScenario) -> Result<(), SimError> {
    let mut setup = FlightSetup::new();
    setup.set_airport_icao("KSFO")?;
    setup.set_start_mode(scenario.start_mode())?;
    sim.configure(setup)?;
    // Guarantee a clean manual baseline: disengage AP/FD through cockpit
    // actions (toggles), so no app-level or integrated AP can mask a divergence.
    if sim.controls.fcu.ap1_engaged {
        sim.apply_action(CockpitAction::FcuButton(FcuButton::Ap1))?;
    }
    if sim.controls.fcu.ap2_engaged {
        sim.apply_action(CockpitAction::FcuButton(FcuButton::Ap2))?;
    }
    if sim.controls.fcu.flight_director_on {
        sim.apply_action(CockpitAction::FcuButton(FcuButton::FlightDirector))?;
    }
    if scenario == ManualScenario::Taxi || scenario == ManualScenario::Takeoff {
        sim.apply_action(CockpitAction::FlapHandle(FlapDetent::D2))?;
        sim.apply_action(CockpitAction::GearLever(GearLeverPosition::Down))?;
    }
    Ok(())
}

/// A damped pitch-attitude-hold *demonstrator*, not an autopilot. It only ever
/// produces a `Sidestick` cockpit action and deliberately does not act on
/// roll/yaw: lateral instability remains visible in the recorded telemetry.
fn pitch_hold_stick(sim: &Simulator, target_pitch_rad: f64) -> f64 {
    let (_, theta) = attitude_from_quat(sim.state.physics.quat);
    ((target_pitch_rad - theta) * 1.5 - sim.state.physics.pqr[1] * 0.60)
        .clamp(-1.0, 1.0)
}

/// Build the cockpit actions for one step of a manual scenario.
fn actions_for_step(
    sim: &Simulator,
    scenario: ManualScenario,
    t: f64,
    initial_heading_deg: f64,
) -> Vec<CockpitAction> {
    let p = &sim.state.physics;
    let ias = sim_types::units::m_s_to_kt(p.eas_m_s);
    let mut a: Vec<CockpitAction> = Vec::with_capacity(4);
    match scenario {
        ManualScenario::Taxi => {
            let throttle = if t < 3.0 { 0.25 } else if t < 9.0 { 0.15 } else { 0.0 };
            a.push(CockpitAction::ParkingBrake(t >= 10.0));
            a.push(CockpitAction::ThrottleLever(EngineId::One, throttle));
            a.push(CockpitAction::ThrottleLever(EngineId::Two, throttle));
            let steer = if t >= 3.0 && t < 9.0 { 0.08 * (t / 2.0).sin() } else { 0.0 };
            a.push(CockpitAction::RudderPedal(steer));
            a.push(CockpitAction::BrakePedals {
                left: if t >= 9.0 { 0.4 } else { 0.0 },
                right: if t >= 9.0 { 0.4 } else { 0.0 },
            });
        }
        ManualScenario::Takeoff => {
            a.push(CockpitAction::ThrottleLever(EngineId::One, 1.0));
            a.push(CockpitAction::ThrottleLever(EngineId::Two, 1.0));
            // Trim wheel counteracts the modelled flap nose-down moment.
            // This is a real cockpit control, not an app-level physics write.
            a.push(CockpitAction::PitchTrim(1.2));
            let target = if ias > 125.0 { 13.0_f64.to_radians() } else { 0.0 };
            a.push(CockpitAction::Sidestick {
                roll: 0.0,
                pitch: pitch_hold_stick(sim, target),
            });
            if p.altitude_m() > 30.0 && ias > 130.0 {
                a.push(CockpitAction::GearLever(GearLeverPosition::Up));
            }
        }
        ManualScenario::Climb => {
            a.push(CockpitAction::ThrottleLever(EngineId::One, 0.9));
            a.push(CockpitAction::ThrottleLever(EngineId::Two, 0.9));
            a.push(CockpitAction::Sidestick {
                roll: 0.0,
                pitch: pitch_hold_stick(sim, 10.0_f64.to_radians()),
            });
        }
        ManualScenario::PitchChange => {
            let pitch = if t < 2.0 { 0.15 } else if t < 4.0 { -0.15 } else { 0.0 };
            a.push(CockpitAction::Sidestick { roll: 0.0, pitch });
        }
        ManualScenario::BankedTurn => {
            let roll = if t < 4.0 { 0.10 } else { 0.0 };
            a.push(CockpitAction::Sidestick { roll, pitch: 0.0 });
        }
        ManualScenario::HeadingChange => {
            // Manual roll guidance towards initial heading + 30 deg. The loop
            // only produces a Sidestick cockpit action (no AP engagement).
            let target = (initial_heading_deg + 30.0).rem_euclid(360.0);
            let now = heading_deg_from_quat(p.quat);
            let mut err = (target - now).rem_euclid(360.0);
            if err > 180.0 { err -= 360.0; }
            let roll = (err.to_radians() * 0.5 - p.pqr[0] * 0.9).clamp(-0.3, 0.3);
            a.push(CockpitAction::Sidestick { roll, pitch: 0.0 });
        }
        ManualScenario::LevelFlight | ManualScenario::Descent => {
            // Pitch-only demonstrator; roll/yaw are left to the aircraft so the
            // known lateral instability is not hidden by an app-level hold.
            let target_alt: f64 = if scenario == ManualScenario::Descent { 1500.0 } else { 3000.0 };
            let target_pitch: f64 = ((target_alt - p.altitude_m()) / 400.0_f64)
                .clamp(-0.25_f64, 0.25_f64);
            let stick = ((target_pitch - attitude_from_quat(p.quat).1) * 2.0
                - p.pqr[1] * 0.6).clamp(-1.0, 1.0);
            a.push(CockpitAction::Sidestick { roll: 0.0, pitch: stick });
            let throttle = if scenario == ManualScenario::Descent { 0.3 } else { 0.6 };
            a.push(CockpitAction::ThrottleLever(EngineId::One, throttle));
            a.push(CockpitAction::ThrottleLever(EngineId::Two, throttle));
        }
    }
    a
}

/// Run a deterministic manual-flight scenario and record telemetry.
///
/// Every input is a `CockpitAction`; `sim.step()` is the only time advance.
/// A sample is recorded at `sample_every_s` intervals (plus t=0 and the final
/// step). The returned report is deterministic for a given scenario/duration.
pub fn run(
    sim: &mut Simulator,
    scenario: ManualScenario,
    seconds: f64,
    sample_every_s: f64,
) -> Result<ScenarioReport, SimError> {
    configure(sim, scenario)?;
    let steps = (seconds / sim.env.dt).round().max(0.0) as u64;
    let every = ((sample_every_s / sim.env.dt).round().max(1.0) as u64).max(1);
    let mut report = ScenarioReport {
        name: scenario.name().to_string(),
        samples: Vec::new(),
        steps,
    };
    report.samples.push(sample(sim));
    let initial_heading_deg = heading_deg_from_quat(sim.state.physics.quat);
    for i in 0..steps {
        for action in actions_for_step(
            sim,
            scenario,
            i as f64 * sim.env.dt,
            initial_heading_deg,
        ) {
            sim.apply_action(action)?;
        }
        sim.step()?;
        if (i + 1) % every == 0 || i + 1 == steps {
            report.samples.push(sample(sim));
        }
    }
    Ok(report)
}

/// **EXPERIMENTAL / NOT PRODUCTION READY.**
///
/// Uses the integrated autoflight -> guidance -> FBW path through the real
/// cockpit FCU actions. This is the path associated with the known lateral
/// divergence; it is kept for diagnosis only and must never be described as an
/// implemented or validated autopilot. No app-level hold is applied here.
pub fn run_experimental_ap(
    sim: &mut Simulator,
    seconds: f64,
    sample_every_s: f64,
) -> Result<ScenarioReport, SimError> {
    configure(sim, ManualScenario::LevelFlight)?;
    // Turn on AP1 and HDG/ALT modes via cockpit actions only.
    if !sim.controls.fcu.ap1_engaged {
        sim.apply_action(CockpitAction::FcuButton(FcuButton::Ap1))?;
    }
    // FCU mode buttons are toggles; only press them when currently off.
    if !sim.controls.fcu.heading_mode {
        sim.apply_action(CockpitAction::FcuButton(FcuButton::Heading))?;
    }
    if !sim.controls.fcu.altitude_hold {
        sim.apply_action(CockpitAction::FcuButton(FcuButton::AltitudeHold))?;
    }
    sim.apply_action(CockpitAction::FcuKnob(FcuKnob::Heading, 20))?;
    sim.apply_action(CockpitAction::FcuKnob(FcuKnob::Altitude, 5))?;
    let steps = (seconds / sim.env.dt).round().max(0.0) as u64;
    let every = ((sample_every_s / sim.env.dt).round().max(1.0) as u64).max(1);
    let mut report = ScenarioReport {
        name: "EXPERIMENTAL_integrated_ap".to_string(),
        samples: Vec::new(),
        steps,
    };
    report.samples.push(sample(sim));
    for i in 0..steps {
        sim.step()?;
        if (i + 1) % every == 0 || i + 1 == steps {
            report.samples.push(sample(sim));
        }
    }
    Ok(report)
}
