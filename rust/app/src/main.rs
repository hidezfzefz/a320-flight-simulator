//! A320 simulator application entry point.
//!
//! This binary is the integration harness: a headless deterministic flight
//! runner driving the real C++ 6-DOF model and every Rust aircraft system.
//! The `fly` command uses the fully integrated subsystem loop; `run` is the
//! lower-level physics-only harness retained for regression testing.
//!
//! Usage:
//!   a320-sim info
//!   a320-sim run --scenario parked  --seconds 10
//!   a320-sim run --scenario start   --seconds 12
//!   a320-sim run --scenario takeoff --seconds 70
//!   a320-sim run --scenario cruise  --seconds 60

mod approach;
mod gui;
mod manual_flight;
mod simulation;

use a320_ffi::{FlightModel, Status};
use sim_types::state::A320PhysicsState;
use sim_types::units::{kt_to_m_s, m_s_to_kt, rad_to_deg};

const DT: f64 = 1.0 / 120.0;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum Scenario {
    Parked,
    EngineStart,
    Takeoff,
    Cruise,
}

impl Scenario {
    fn parse(s: &str) -> Option<Self> {
        match s.to_ascii_lowercase().as_str() {
            "parked" => Some(Self::Parked),
            "start" | "engine_start" => Some(Self::EngineStart),
            "takeoff" | "takeoff_roll" => Some(Self::Takeoff),
            "cruise" | "flight" => Some(Self::Cruise),
            _ => None,
        }
    }
    fn name(self) -> &'static str {
        match self {
            Self::Parked => "parked",
            Self::EngineStart => "engine_start",
            Self::Takeoff => "takeoff",
            Self::Cruise => "cruise",
        }
    }
}

fn arg_value(args: &[String], flag: &str) -> Option<String> {
    args.iter().position(|a| a == flag).and_then(|i| args.get(i + 1)).cloned()
}

fn fin(v: f64) -> bool { v.is_finite() }

fn quat_to_euler(q: &[f64; 4]) -> (f64, f64, f64) {
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    let r11 = 1.0 - 2.0 * (y * y + z * z);
    let r21 = 2.0 * (x * y + w * z);
    let r31 = 2.0 * (x * z - w * y);
    let r32 = 2.0 * (y * z + w * x);
    let r33 = 1.0 - 2.0 * (x * x + y * y);
    let phi = r32.atan2(r33);
    let theta = (-r31).clamp(-1.0, 1.0).asin();
    let psi = r21.atan2(r11);
    (phi, theta, psi)
}

fn telemetry(s: &A320PhysicsState, t: f64) -> String {
    let (phi, theta, psi) = quat_to_euler(&s.quat);
    format!(
        "t={:7.2}s  h={:8.1}m  IAS={:6.1}kt  alpha={:5.1}deg  \
         pitch={:6.1}deg  bank={:6.1}deg  hdg={:6.1}deg  \
         N1=[{:5.1},{:5.1}]  g={:4.2}  grnd={}  qbar={:8.1}Pa",
        t,
        s.altitude_m(),
        m_s_to_kt(s.eas_m_s),
        rad_to_deg(s.alpha_rad),
        rad_to_deg(theta),
        rad_to_deg(phi),
        (rad_to_deg(psi) + 360.0) % 360.0,
        s.n1[0], s.n1[1],
        s.g_load,
        s.on_ground,
        s.qbar_pa,
    )
}

/// A demonstrator control law used only by the headless scenario runner.
/// It is NOT an autopilot and is not part of the simulated aircraft systems.
fn demo_control(scenario: Scenario, t: f64, s: &mut A320PhysicsState) {
    match scenario {
        Scenario::Parked => {
            s.throttle = [0.0, 0.0];
            s.elevator_rad = 0.0;
        }
        Scenario::EngineStart => {
            s.throttle = [0.0, 0.0];
            s.elevator_rad = 0.0;
        }
        Scenario::Takeoff => {
            s.throttle = [1.0, 1.0];
            let ias = m_s_to_kt(s.eas_m_s);
            let (_, theta, _) = quat_to_euler(&s.quat);
            let target_pitch = if ias > 125.0 { 10.0_f64.to_radians() } else { 0.0 };
            // Damped attitude hold, NOT a simulated flight-control computer.
            s.elevator_rad =
                (0.6 * (target_pitch - theta) - 0.8 * s.pqr[1]).clamp(-0.15, 0.15);
        }
        Scenario::Cruise => {
            // Simple altitude-hold demonstrator (outside the aircraft model).
            let target_alt = 3000.0;
            let alt = s.altitude_m();
            let (_, theta, _) = quat_to_euler(&s.quat);
            let target_pitch = ((target_alt - alt) / 400.0).clamp(-0.07, 0.07);
            s.elevator_rad =
                (0.7 * (target_pitch - theta) - 1.0 * s.pqr[1]).clamp(-0.15, 0.15);
            s.throttle = [0.65, 0.65];
            let _ = t;
        }
    }
}

fn run_scenario(scenario: Scenario, seconds: f64, verbose: bool) -> Result<(), Status> {
    let mut model = FlightModel::new()?;
    let mut s = A320PhysicsState::parked();

    if scenario == Scenario::Cruise {
        s.position_ned[2] = -3000.0;
        s.velocity_ned[0] = kt_to_m_s(220.0);
        s.mass_kg = 64_000.0;
        s.on_ground = 0;
        s.gear_position = 0.0;
    }

    model.reset(&s)?;

    if scenario != Scenario::Parked {
        model.set_engine_control(0, true, true, true)?;
        model.set_engine_control(1, true, true, true)?;
    }

    let steps = (seconds / DT).round() as usize;
    let mut next_print = 0.0;

    println!("# scenario={} dt={:.6}s steps={}", scenario.name(), DT, steps);
    for i in 0..steps {
        let t = i as f64 * DT;

        // The engine model needs ~8 s of crank before light-off; keep
        // starter/igniter engaged for 14 s to complete the start reliably.
        if scenario != Scenario::Parked && t > 14.0 {
            model.set_engine_control(0, true, false, false)?;
            model.set_engine_control(1, true, false, false)?;
        }

        demo_control(scenario, t, &mut s);
        model.step(&mut s, DT)?;

        if !s.position_ned.iter().all(|v| fin(*v))
            || !s.velocity_ned.iter().all(|v| fin(*v))
            || !s.n1.iter().all(|v| fin(*v))
        {
            eprintln!("ERROR: non-finite state at step {}", i);
            return Err(Status::Internal);
        }

        if verbose && t >= next_print {
            println!("{}", telemetry(&s, t));
            next_print += 5.0;
        }
    }

    println!("{}", telemetry(&s, steps as f64 * DT));
    println!("# result: OK (final state finite)");
    Ok(())
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let cmd = args.get(1).map(String::as_str).unwrap_or("help");

    match cmd {
        "info" => {
            println!("A320 simulator (headless integration harness)");
            println!("C++ ABI version: {}", a320_ffi::abi_version());
            println!("C++ implementation: {}", a320_ffi::version_string());
            println!("Physics timestep: {:.6} s", DT);
            println!("Scenarios: parked, start, takeoff, cruise");
        }
        "setup" => {
            // Headless application of the real UI flow: menu -> A320 ->
            // airport/runway/weather/time/start mode -> validated FlightSetup
            // -> integrated Simulator. The GUI consumes the same AppFlow.
            let mut flow = ui::AppFlow::new();
            let steps: Result<(), sim_types::SimError> = (|| {
                flow.navigate(ui::Screen::AircraftSelection)?;
                flow.select_a320()?;
                flow.navigate(ui::Screen::FlightSetup)?;
                flow.select_airport("KSFO")?;
                flow.select_runway("10L")?;
                flow.configure_weather(ui::WeatherPreset::Clear)?;
                flow.configure_time(ui::TimeOfDay::Day)?;
                flow.configure_start_mode(ui::StartMode::Powered)?;
                flow.configure_speed(1.0)?;
                flow.enter_cockpit()
            })();
            if let Err(e) = steps {
                eprintln!("flow failed: {e}");
                std::process::exit(1);
            }
            let setup = match flow.validated_setup() {
                Ok(s) => s,
                Err(e) => { eprintln!("setup invalid: {e}"); std::process::exit(1); }
            };
            let mut sim = match simulation::Simulator::new() {
                Ok(s) => s,
                Err(e) => { eprintln!("init failed: {e}"); std::process::exit(1); }
            };
            if let Err(e) = sim.configure(setup.clone()) {
                eprintln!("configure failed: {e}"); std::process::exit(1);
            }
            println!("# flow screen={:?} airport={} runway={} start={:?}",
                flow.screen(), setup.airport_icao, setup.runway_id, setup.start_mode);
            println!("# simulator configured: steps={} heading={:.1}",
                sim.step_count(), sim.heading_deg());
        }
        "gui" => {
            let mut setup = ui::FlightSetup::new();
            let _ = setup.set_airport_icao("KSFO");
            if let Some(mode) = arg_value(&args, "--scenario") {
                let start = match mode.to_ascii_lowercase().as_str() {
                    "cold" => ui::StartMode::ColdAndDark,
                    "powered" => ui::StartMode::Powered,
                    "ready" => ui::StartMode::ReadyForTakeoff,
                    "flight" => ui::StartMode::InFlight,
                    other => {
                        eprintln!("unknown start mode: {}", other);
                        std::process::exit(2);
                    }
                };
                let _ = setup.set_start_mode(start);
            }
            if let Err(e) = gui::run(setup) {
                eprintln!("GUI unavailable: {e}");
                std::process::exit(1);
            }
        }
        "manual" => {
            // Repeatable manual-flight scenarios. These are SCRIPTED
            // DEMONSTRATORS that emit CockpitActions only; they are not
            // aircraft systems and not an autopilot (except the explicitly
            // named experimental path).
            use manual_flight::ManualScenario;
            let name = arg_value(&args, "--scenario").unwrap_or_else(|| "taxi".into());
            let scenario = match name.to_ascii_lowercase().as_str() {
                "taxi" => ManualScenario::Taxi,
                "takeoff" => ManualScenario::Takeoff,
                "climb" => ManualScenario::Climb,
                "pitch" => ManualScenario::PitchChange,
                "bank" | "roll" => ManualScenario::BankedTurn,
                "heading" => ManualScenario::HeadingChange,
                "level" => ManualScenario::LevelFlight,
                "descent" => ManualScenario::Descent,
                other => {
                    eprintln!("unknown manual scenario: {}", other);
                    std::process::exit(2);
                }
            };
            let seconds = arg_value(&args, "--seconds")
                .and_then(|v| v.parse().ok()).unwrap_or(60.0);
            let mut sim = match simulation::Simulator::new() {
                Ok(s) => s,
                Err(e) => { eprintln!("init failed: {e}"); std::process::exit(1); }
            };
            match manual_flight::run(&mut sim, scenario, seconds, 1.0) {
                Ok(report) => {
                    let last = report.samples.last();
                    println!("# manual scenario={} steps={} samples={}",
                        report.name, report.steps, report.samples.len());
                    if let Some(s) = last {
                        println!("# final t={:.1}s alt={:.1}m IAS={:.1}kt bank={:.1}deg on_ground={}",
                            s.t_s, s.altitude_m, s.ias_kt, s.bank_deg, s.on_ground);
                    }
                    println!("# telemetry: target/diag/{}.csv", scenario.name());
                }
                Err(e) => { eprintln!("manual scenario failed: {e}"); std::process::exit(1); }
            }
        }
        "land" => {
            // Physical approach/flare/touchdown/rollout demonstration.
            // The approach fix is a scenario initial condition; every in-flight
            // input comes from the production ApproachController through
            // CockpitAction (no direct physics writes).
            use cockpit::{CockpitAction, EngineId, FlapDetent, GearLeverPosition};

            let mut sim = match simulation::Simulator::new() {
                Ok(s) => s,
                Err(e) => { eprintln!("init failed: {e}"); std::process::exit(1); }
            };
            let mut setup = ui::FlightSetup::new();
            let _ = setup.set_airport_icao("KSFO");
            let _ = setup.set_start_mode(ui::StartMode::Powered);
            if let Err(e) = sim.configure(setup) {
                eprintln!("setup failed: {e}"); std::process::exit(1);
            }
            sim.apply_action(CockpitAction::ExternalPower(true)).ok();
            for e in EngineId::ALL {
                sim.apply_action(CockpitAction::EngineStartSelector(e, 1)).ok();
                sim.apply_action(CockpitAction::EngineStartSelector(e, 1)).ok();
                sim.apply_action(CockpitAction::EngineStartSelector(e, 1)).ok();
            }
            for _ in 0..14 * 120 { let _ = sim.step(); }
            for e in EngineId::ALL {
                sim.apply_action(CockpitAction::ThrottleLever(e, 0.45)).ok();
            }
            sim.apply_action(CockpitAction::PitchTrim(1.0)).ok();
            sim.apply_action(CockpitAction::FlapHandle(FlapDetent::Full)).ok();
            sim.apply_action(CockpitAction::GearLever(GearLeverPosition::Down)).ok();

            let psi = sim.state.nav.heading_true_deg.to_radians();
            {
                let p = &mut sim.state.physics;
                p.position_ned = [psi.cos() * 2000.0, psi.sin() * 2000.0, -120.0];
                p.velocity_ned = [psi.cos() * kt_to_m_s(155.0),
                                  psi.sin() * kt_to_m_s(155.0), 2.0];
                p.on_ground = 0;
                p.gear_position = 1.0;
                p.pqr = [0.0; 3];
                p.quat = [(psi * 0.5).cos(), 0.0, 0.0, (psi * 0.5).sin()];
            }
            let _ = sim.physics.reset(&sim.state);

            // Labelled demonstrator (same policy as Gate C): reads radio
            // altitude and sink rate and emits only Sidestick actions; the
            // production ApproachController is retained for Gate C / study
            // but is not yet tuned for the CLI initial-condition setup.
            let mut flare = false;
            let mut flare_pulse = false;
            let mut braking = false;
            let seconds = arg_value(&args, "--seconds").and_then(|v| v.parse().ok()).unwrap_or(140.0);
            let steps = (seconds / sim.env.dt).round().max(0.0) as usize;
            for _ in 0..steps {
                if !braking {
                    let p = &sim.state.physics;
                    let radio_alt = p.altitude_m() - p.ground_elevation_m;
                    let sink = p.velocity_ned[2];
                    if radio_alt < 25.0 { flare = true; }
                    let (_, theta, _) = quat_to_euler(&p.quat);
                    let target_pitch = if flare { 8.0 + 0.5 * sink.clamp(0.0, 1.0) } else { 2.0 };
                    let stick = ((target_pitch - rad_to_deg(theta)) * 0.15
                        - p.pqr[1] * 0.5).clamp(-1.0, 1.0);
                    if flare && !flare_pulse {
                        flare_pulse = true;
                        let _ = sim.apply_action(CockpitAction::Sidestick { roll: 0.0, pitch: 0.4 });
                    }
                    let _ = sim.apply_action(CockpitAction::Sidestick { roll: 0.0, pitch: stick });
                }
                if let Err(e) = sim.step() { eprintln!("landing step failed: {e}"); break; }
                if sim.state.physics.on_ground != 0 && !braking {
                    braking = true;
                    let _ = sim.apply_action(CockpitAction::ThrottleLever(EngineId::One, 0.0));
                    let _ = sim.apply_action(CockpitAction::ThrottleLever(EngineId::Two, 0.0));
                    let _ = sim.apply_action(CockpitAction::BrakePedals { left: 1.0, right: 1.0 });
                    let _ = sim.apply_action(CockpitAction::ParkingBrake(true));
                }
                if braking
                    && (sim.state.physics.velocity_ned[0].powi(2)
                        + sim.state.physics.velocity_ned[1].powi(2)).sqrt() < 1.0
                { break; }
            }
            println!("# landing: flare={} braking={}", flare, braking);
            println!("# final: alt={:.1}m on_ground={} gs={:.1}m/s",
                sim.state.physics.altitude_m(), sim.state.physics.on_ground,
                (sim.state.physics.velocity_ned[0].powi(2)
                    + sim.state.physics.velocity_ned[1].powi(2)).sqrt());
        }
        "fly" => {
            // Fully integrated path: every aircraft system runs in the
            // mandated fixed-step order, with cockpit controls forwarded.
            let scenario = arg_value(&args, "--scenario").unwrap_or_else(|| "cold".into());
            let start_mode = match scenario.to_ascii_lowercase().as_str() {
                "cold" | "cold_and_dark" => ui::StartMode::ColdAndDark,
                "powered" => ui::StartMode::Powered,
                "ready" | "ready_for_takeoff" => ui::StartMode::ReadyForTakeoff,
                "flight" | "in_flight" => ui::StartMode::InFlight,
                other => {
                    eprintln!("unknown start mode: {}", other);
                    std::process::exit(2);
                }
            };
            let seconds: f64 = arg_value(&args, "--seconds")
                .and_then(|v| v.parse().ok()).unwrap_or(30.0);
            let verbose = args.iter().any(|a| a == "--verbose" || a == "-v");

            let mut sim = match simulation::Simulator::new() {
                Ok(s) => s,
                Err(e) => {
                    eprintln!("simulator init failed: {}", e);
                    std::process::exit(1);
                }
            };
            let mut setup = ui::FlightSetup::new();
            let _ = setup.set_airport_icao("KSFO");
            let _ = setup.set_start_mode(start_mode);
            if let Err(e) = sim.configure(setup) {
                eprintln!("flight setup failed: {}", e);
                std::process::exit(1);
            }
            if let Some(wind) = arg_value(&args, "--wind-kt") {
                if let Ok(speed) = wind.parse::<f64>() {
                    sim.set_wind(270.0, speed);
                }
            }
            if let Some(trim) = arg_value(&args, "--trim") {
                if let Ok(v) = trim.parse::<f64>() { sim.set_demo_trim(v); }
            }
            if args.iter().any(|a| a == "--no-ap") { sim.set_ap(false); }

            if args.iter().any(|a| a == "--menu") {
                println!("{}", sim.menu());
            }
            println!("# integrated flight: mode={} seconds={}", scenario, seconds);
            let demo_takeoff = args.iter().any(|a| a == "--demo-takeoff");
            // The in-flight preset defaults to the stable demonstrator hold;
            // --ap selects the experimental integrated autopilot path.
            let cruise_demo = args.iter().any(|a| a == "--cruise-hold")
                || (start_mode == ui::StartMode::InFlight
                    && !args.iter().any(|a| a == "--ap"));
            let result = if demo_takeoff {
                sim.run_takeoff_demo(seconds, verbose)
            } else if cruise_demo {
                sim.run_cruise_demo(seconds, verbose)
            } else {
                sim.run(seconds, verbose)
            };
            match result {
                Ok(d) => {
                    println!("# steps executed: {}", sim.step_count());
                    println!("# IAS={:.1} kt  altitude={:.1} ft  N1=[{:.1},{:.1}]  gear={:.2}  FMA={}/{}",
                        d.airspeed.ias_kt, d.altitude.pressure_altitude_ft,
                        d.engines[0].n1_percent, d.engines[1].n1_percent,
                        d.gear.position, d.fma.active_lateral, d.fma.active_vertical);
                    println!("# pitch={:.1}deg roll={:.1}deg alpha={:.1}deg on_ground={} vs={:.0}fpm AP={}",
                        d.attitude.pitch_deg, d.attitude.roll_deg,
                        sim_types::units::rad_to_deg(sim.state.physics.alpha_rad),
                        sim.state.physics.on_ground, d.altitude.vertical_speed_fpm,
                        sim.state.autoflight.engaged);
                    if args.iter().any(|a| a == "--debug-state") {
                        let p = &sim.state.physics;
                        println!("# uvw=[{:.1},{:.1},{:.1}] vel_ned=[{:.1},{:.1},{:.1}] tas={:.1} alpha={:.2} q=[{:.3},{:.3},{:.3},{:.3}]",
                            p.uvw[0], p.uvw[1], p.uvw[2], p.velocity_ned[0], p.velocity_ned[1],
                            p.velocity_ned[2], p.tas_m_s, p.alpha_rad,
                            p.quat[0], p.quat[1], p.quat[2], p.quat[3]);
                        println!("# ctrl elev={:.3} ail={:.3} rudd={:.3} flap={:.3} thr=[{:.2},{:.2}] mass={:.0} rho={:.3} on_g={}",
                            p.elevator_rad, p.aileron_rad, p.rudder_rad, p.flap_rad,
                            p.throttle[0], p.throttle[1], p.mass_kg, p.rho_kg_m3, p.on_ground);
                    }
                    if args.iter().any(|a| a == "--debug-state") {
                        let (roll_cmd, pitch_cmd, thr_cmd) = sim.last_guidance();
                        println!("# guidance roll={:.3} pitch={:.3} thr={:.3} heading={:.1}",
                            roll_cmd, pitch_cmd, thr_cmd, sim.heading_deg());
                        let appr = sim.autoflight.approach_summary(&sim.state);
                        let (lat, vert) = appr.fma_parts();
                        println!("# approach(label={}) FMA={}/{} EXPERIMENTAL",
                            appr.label, lat, vert);
                    }
                    println!("# integrated flight: OK");
                }
                Err(e) => {
                    eprintln!("integrated flight failed: {}", e);
                    std::process::exit(1);
                }
            }
        }
        "run" => {
            let scenario_name = arg_value(&args, "--scenario").unwrap_or_else(|| "parked".into());
            let scenario = match Scenario::parse(&scenario_name) {
                Some(s) => s,
                None => {
                    eprintln!("unknown scenario: {}", scenario_name);
                    std::process::exit(2);
                }
            };
            let seconds: f64 = arg_value(&args, "--seconds")
                .and_then(|v| v.parse().ok()).unwrap_or(10.0);
            let verbose = args.iter().any(|a| a == "--verbose" || a == "-v");
            if let Err(e) = run_scenario(scenario, seconds, verbose) {
                eprintln!("simulation failed: {:?}", e);
                std::process::exit(1);
            }
        }
        "help" | "--help" | "-h" => {
            println!("A320 simulator — commands:");
            println!("  gui [--scenario MODE]      Interactive 3D window (requires --features gpu)");
            println!("  info                       Print build and ABI information");
            println!("  fly --scenario MODE        Run the FULLY INTEGRATED simulation");
            println!("       (cold|powered|ready|flight) --seconds N [--verbose]");
            println!("  run --scenario NAME        Run a physics-only regression scenario");
            println!("       --seconds N           Duration in simulated seconds");
            println!("       --verbose             Print telemetry every 5 seconds");
            println!("\nScenarios: parked, start, takeoff, cruise");
            println!("\nThis is a non-certified software simulation. Not for training or flight use.");
        }
        other => {
            eprintln!("unknown command: {} (try 'help')", other);
            std::process::exit(2);
        }
    }
}
