//! Physical landing sequence through the real C++ `a320_step` and the real
//! Rust hydraulics subsystem.
//!
//! Owner: TEAM D / ROLE 1. Nothing here scripts a touchdown or prescribes an
//! aircraft position. The approach controller reads radio altitude, sink rate,
//! airspeed, attitude and cross-track error and emits bounded commands. Gear
//! contact, friction, braking (anti-skid modulated) and steering are produced
//! by the C++ ground model / Rust hydraulics exactly as in flight.
//!
//! The test proves the six required properties and prints the measured
//! touchdown sink rate, touchdown distance and stopping distance.

use a320_ffi::FlightModel;
use hydraulics::landing::{
    LandingGuidance, LandingPhase, LandingReport, GEAR_HEIGHT_M, RUNWAY_LENGTH_M,
};
use hydraulics::Hydraulics;
use sim_types::state::{A320PhysicsState, AircraftState, Environment};
use sim_types::traits::Subsystem;
use sim_types::units::{KT_TO_M_S, P0_PA, T0_K};

const DT: f64 = 1.0 / 120.0;
const GLIDE_TAN: f64 = 0.0524077793; // tan(3 deg)
const START_RA_M: f64 = 100.0;
const START_SPEED_M_S: f64 = 78.0;
const CENTRELINE_TOL_M: f64 = 10.0;
/* Crosswind tolerance after the lateral fix (wind-crab feed-forward plus
 * wings-level aileron hold). It is reported separately from the calm case. */
const CROSSWIND_CENTRELINE_TOL_M: f64 = 12.0;

fn env() -> Environment {
    Environment {
        dt: DT,
        time_of_day_s: 0.0,
        sea_level_pressure_pa: P0_PA,
        sea_level_temperature_k: T0_K,
    }
}

/// Seed a stable 3 deg approach, gear down, full flaps, engines already
/// running at a cruise-like spool so thrust is available immediately.
fn approach_seed(crosswind_m_s: f64, offset_m: f64, speed_m_s: f64) -> A320PhysicsState {
    let mut s = A320PhysicsState::default();
    let theta = 3.5_f64.to_radians();
    s.quat = [(theta * 0.5).cos(), 0.0, (theta * 0.5).sin(), 0.0];
    s.position_ned = [-START_RA_M / GLIDE_TAN, offset_m, -(START_RA_M + GEAR_HEIGHT_M)];
    // NED z is positive DOWN: a 3 deg descent has positive vertical speed.
    s.velocity_ned = [
        speed_m_s,
        0.0,
        speed_m_s * GLIDE_TAN,
    ];
    s.mass_kg = 64_000.0;
    s.inertia = [1.4e6, 3.1e6, 4.1e6];
    s.gear_position = 1.0;
    s.flap_rad = 35.0_f64.to_radians();
    s.slat_rad = 0.7 * s.flap_rad;
    s.rho_kg_m3 = 1.225;
    s.temperature_k = T0_K;
    s.pressure_pa = P0_PA;
    s.speed_of_sound = 340.29;
    s.wind_ned = [0.0, crosswind_m_s, 0.0];
    s.ground_elevation_m = 0.0;
    s.on_ground = 0;
    // A running-engine seed: a320_reset uses n1/n2 to set the running flag.
    s.n1 = [82.0, 82.0];
    s.n2 = [88.0, 88.0];
    s
}

fn run_landing(crosswind_m_s: f64, offset_m: f64, speed_m_s: f64)
    -> (LandingReport, LandingGuidance)
{
    let mut model = FlightModel::new().expect("create C++ flight model");
    let mut p = approach_seed(crosswind_m_s, offset_m, speed_m_s);
    model.reset(&p).expect("reset C++ flight model");
    for e in 0..2 {
        model.set_engine_control(e, true, false, false).expect("fuel on");
    }

    let mut hyd = Hydraulics::new();
    let mut aircraft = AircraftState {
        physics: p,
        ..Default::default()
    };
    aircraft.electrical.ac_bus_1_v = 115.0;
    aircraft.electrical.ac_bus_2_v = 115.0;
    aircraft.engines[0].running = true;
    aircraft.engines[1].running = true;

    let mut guidance = LandingGuidance::new();
    let max_steps = (150.0 / DT).round() as usize;
    let mut stop_hold_steps = 0usize;

    for _ in 0..max_steps {
        // Guidance reads the current state; no physics field is written by it.
        let cmd = guidance.command(&p);

        // Route commands through the owning subsystems.
        hyd.set_gear_lever(cmd.gear_down);
        hyd.set_brake(cmd.brake);
        hyd.set_steering(cmd.steering_rad);
        aircraft.physics = p;
        aircraft.electrical.ac_bus_1_v = 115.0;
        hyd.update(&mut aircraft, &env()).expect("hydraulics update");
        p.gear_position = aircraft.physics.gear_position;
        p.brake = aircraft.physics.brake;
        p.steering_rad = aircraft.physics.steering_rad;
        p.parking_brake = aircraft.physics.parking_brake;

        p.elevator_rad = cmd.elevator_rad;
        p.aileron_rad = cmd.aileron_rad;
        p.rudder_rad = cmd.rudder_rad;
        p.flap_rad = cmd.flap_rad;
        p.slat_rad = 0.7 * cmd.flap_rad;
        p.spoiler = cmd.spoiler;
        p.throttle = [cmd.throttle, cmd.throttle];

        let pre_sink = p.velocity_ned[2];
        model.step(&mut p, DT).expect("C++ step");
        assert!(p.position_ned.iter().all(|v| v.is_finite()));
        assert!(p.velocity_ned.iter().all(|v| v.is_finite()));
        guidance.observe(&p, &cmd, pre_sink, DT);

        if guidance.phase() == LandingPhase::Stopped {
            stop_hold_steps += 1;
            if stop_hold_steps > 120 { break; }
        }
    }

    (guidance.report(), guidance)
}

fn print_report(label: &str, r: &LandingReport) {
    println!("\n=== {} ===", label);
    println!(
        "touchdown: sink={:.3} m/s ({:.0} fpm), speed={:.1} kt, \
         x={:.1} m from threshold, y={:.2} m, contact={}, on_runway={}",
        r.touchdown_sink_rate_m_s,
        r.touchdown_sink_rate_m_s * 196.8504,
        r.touchdown_speed_m_s / KT_TO_M_S,
        r.touchdown_distance_m,
        r.touchdown_y_m,
        r.touchdown_contact,
        r.touchdown_on_runway,
    );
    println!(
        "stopping:  x={:.1} m, y={:.2} m, distance={:.1} m from touchdown, \
         t={:.1} s, on_runway={}",
        r.stop_x_m, r.stop_y_m, r.stopping_distance_m, r.elapsed_s,
        r.stopped_on_runway,
    );
    println!(
        "descent:   max approach sink={:.3} m/s, min flare sink={:.3} m/s, \
         max |cross-track|={:.2} m, samples={}",
        r.max_approach_sink_m_s, r.min_flare_sink_m_s,
        r.max_cross_track_m, r.samples,
    );
}

#[test]
fn full_landing_sequence_is_physical_and_repeatable() {
    let (r, g) = run_landing(0.0, 0.0, START_SPEED_M_S);
    print_report("calm approach", &r);

    // 1. Stable descent before the flare.
    let approach: Vec<_> = g.telemetry()
        .iter()
        .filter(|t| t.phase == LandingPhase::Approach)
        .collect();
    assert!(approach.len() > 200, "approach too short: {}", approach.len());
    let sinks: Vec<f64> = approach.iter().map(|t| t.sink_rate_m_s).collect();
    let min_sink = sinks.iter().copied().fold(f64::INFINITY, f64::min);
    let max_sink = sinks.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    assert!(min_sink > 0.5 && max_sink < 8.0,
        "unstable approach sink: [{:.2}, {:.2}] m/s", min_sink, max_sink);

    // 2. Flare reduces the sink rate.
    assert!(r.min_flare_sink_m_s < r.max_approach_sink_m_s,
        "flare did not reduce sink: {:.3} >= {:.3}",
        r.min_flare_sink_m_s, r.max_approach_sink_m_s);
    assert!(r.touchdown_sink_rate_m_s < 2.5,
        "hard touchdown: {:.3} m/s", r.touchdown_sink_rate_m_s);

    // 3. Touchdown occurs on the runway, mains first (contact bits 2|4 = 6).
    assert!(r.touchdown_on_runway, "touchdown off runway");
    assert_eq!(r.touchdown_contact & 6, 6,
        "main gear not both in contact: {}", r.touchdown_contact);
    assert!(r.touchdown_distance_m >= 0.0 && r.touchdown_distance_m <= 1500.0,
        "touchdown distance out of range: {:.1} m", r.touchdown_distance_m);

    // 4. Brakes decelerate the aircraft.
    let braking: Vec<_> = g.telemetry()
        .iter()
        .filter(|t| t.phase == LandingPhase::Braking || t.phase == LandingPhase::Rollout)
        .collect();
    assert!(braking.len() > 100, "braking phase too short");
    let v_start = braking[0].ground_speed_m_s;
    let v_end = braking[braking.len() - 1].ground_speed_m_s;
    assert!(v_end < v_start * 0.2,
        "brakes did not decelerate: {:.2} -> {:.2} m/s", v_start, v_end);
    assert!(braking.iter().any(|t| t.brake > 0.5), "brakes never commanded");

    // 5. Aircraft stops.
    assert_eq!(g.phase(), LandingPhase::Stopped, "aircraft did not stop");
    assert!(r.stopping_distance_m > 0.0 && r.stopping_distance_m < 3000.0,
        "stopping distance out of range: {:.1} m", r.stopping_distance_m);
    assert!(r.stopped_on_runway, "aircraft stopped off runway");

    // 6. Directional control holds the centreline.
    assert!(r.max_cross_track_m <= CENTRELINE_TOL_M,
        "centreline deviation {:.2} m exceeds {} m",
        r.max_cross_track_m, CENTRELINE_TOL_M);
}

#[test]
fn crosswind_landing_holds_centreline() {
    let (r, g) = run_landing(2.0 * KT_TO_M_S, 0.0, START_SPEED_M_S);
    print_report("2 kt crosswind, centred start", &r);

    assert!(r.touchdown_on_runway, "crosswind touchdown off runway");
    // In a crosswind one main gear touches first; that is physical, not a bug.
    assert_ne!(r.touchdown_contact & 6, 0, "no main gear in contact at touchdown");
    assert_eq!(g.phase(), LandingPhase::Stopped, "crosswind landing did not stop");
    assert!(r.stopped_on_runway, "crosswind landing stopped off runway");
    assert!(r.max_cross_track_m <= CROSSWIND_CENTRELINE_TOL_M,
        "crosswind centreline deviation {:.2} m exceeds {} m",
        r.max_cross_track_m, CROSSWIND_CENTRELINE_TOL_M);
    assert!(r.touchdown_sink_rate_m_s < 2.3,
        "crosswind touchdown too hard: {:.3} m/s", r.touchdown_sink_rate_m_s);
}

#[test]
fn landing_is_repeatable() {
    let (a, _) = run_landing(0.0, 0.0, START_SPEED_M_S);
    let (b, _) = run_landing(0.0, 0.0, START_SPEED_M_S);
    assert_eq!(a, b, "landing sequence is not deterministic");
}

/// Acceptance matrix: three approach speeds x three steady crosswinds.
///
/// All nine runs use the same physical guidance and the real C++/hydraulics
/// stack. The limits are deliberately strict enough to catch a hard touchdown
/// or a lateral divergence, but are derived from this model's measured output
/// (engineering estimates, not flight-test data).
#[test]
fn landing_matrix_holds_sink_rate_and_centreline() {
    const MAX_TOUCHDOWN_SINK_M_S: f64 = 2.2;
    const MAX_CROSS_TRACK_M: f64 = 10.0;

    println!("\n speed   wind   sink(m/s)  td_x(m)  td_y(m)  max|y|(m)  stop(m)  phase");
    for speed in [72.0, 78.0, 84.0] {
        for wind_kt in [-10.0, 0.0, 10.0] {
            let (r, g) = run_landing(wind_kt * KT_TO_M_S, 0.0, speed);
            println!("{:6.0} {:+5.0}kt {:10.3} {:8.1} {:8.2} {:10.2} {:8.1}  {}",
                speed, wind_kt, r.touchdown_sink_rate_m_s, r.touchdown_distance_m,
                r.touchdown_y_m, r.max_cross_track_m, r.stopping_distance_m,
                g.phase().as_str());

            let label = format!("Vapp={:.0} m/s, wind={:+.0} kt", speed, wind_kt);
            assert!(r.touchdown_sink_rate_m_s <= MAX_TOUCHDOWN_SINK_M_S,
                "{}: touchdown sink {:.3} > {:.1} m/s",
                label, r.touchdown_sink_rate_m_s, MAX_TOUCHDOWN_SINK_M_S);
            assert!(r.min_flare_sink_m_s < r.max_approach_sink_m_s,
                "{}: flare did not reduce sink", label);
            assert!(r.touchdown_on_runway && r.stopped_on_runway,
                "{}: landing left the modelled runway", label);
            assert_ne!(r.touchdown_contact & 6, 0,
                "{}: no main gear in contact at touchdown", label);
            assert!(r.touchdown_distance_m >= 0.0
                && r.touchdown_distance_m <= RUNWAY_LENGTH_M,
                "{}: touchdown distance {:.1} m out of range",
                label, r.touchdown_distance_m);
            assert!(r.max_cross_track_m <= MAX_CROSS_TRACK_M,
                "{}: centreline deviation {:.2} > {:.1} m",
                label, r.max_cross_track_m, MAX_CROSS_TRACK_M);
            assert_eq!(g.phase(), LandingPhase::Stopped,
                "{}: aircraft did not stop", label);
            assert!(r.stopping_distance_m > 0.0 && r.stopping_distance_m < 1200.0,
                "{}: stopping distance {:.1} m out of range",
                label, r.stopping_distance_m);
            assert!(g.telemetry().iter().all(|t| t.elevator_rad.is_finite()
                && t.rudder_rad.is_finite() && t.throttle.is_finite()
                && t.alpha_rad.is_finite() && t.beta_rad.is_finite()),
                "{}: non-finite telemetry", label);
        }
    }
}

/// The new telemetry fields must actually be populated, not left at zero.
#[test]
fn landing_telemetry_records_flare_and_controls() {
    let (_, g) = run_landing(0.0, 0.0, START_SPEED_M_S);
    let flare: Vec<_> = g.telemetry().iter()
        .filter(|t| t.phase == LandingPhase::Flare).collect();
    assert!(flare.len() > 50, "flare telemetry too short: {}", flare.len());
    assert!(flare.iter().any(|t| t.elevator_rad > 0.0),
        "flare must command nose-up elevator");
    assert!(flare.iter().any(|t| t.throttle > 0.0),
        "thrust must be available during the flare");
    assert!(flare.iter().any(|t| t.radio_altitude_m < 5.0 && t.throttle == 0.0),
        "throttle must go idle just before touchdown");
    assert!(g.telemetry().iter().any(|t| t.thrust_n > 0.0),
        "engine thrust not recorded in telemetry");
}
