//! Physical landing sequence: approach, flare, touchdown, braking and rollout.
//!
//! Owner: TEAM D / ROLE 1. This module contains the *guidance* only. It reads
//! the frozen `A320PhysicsState` and produces bounded command values; it never
//! writes physics state. The C++ flight model and ground model remain the sole
//! source of all motion: contact, friction, braking and steering are physical
//! results of those models, not scripted positions or predetermined events.
//!
//! The commands are deliberately computed from observable quantities only:
//! radio altitude, sink rate, airspeed, attitude, cross-track error and the
//! contact bitmask. No landing point is prescribed -- the flare is commanded
//! from RA/sink rate/airspeed and touchdown happens when the C++ gear model
//! reports contact.
//!
//! Every constant is an ENGINEERING ESTIMATE chosen for numerical stability
//! and plausible transport-category behaviour. None is verified A320 data.
//!
//! Flare/touchdown quality notes (D1 landing-quality refinement):
//! - the flare is entered from radio altitude with a sink-error pitch
//!   feed-forward; a modest early entry plus a bounded pitch-rate inner loop
//!   was measured to give the lowest touchdown sink across 72/78/84 m/s
//!   approaches with -10/0/+10 kt crosswinds;
//! - thrust uses a higher trim and a floor so the slow (3 s) engine spool
//!   cannot collapse when the approach starts slightly fast;
//! - lateral guidance uses a wind-crab feed-forward, a bounded track loop and
//!   wings-level aileron hold. The old sideslip term had the wrong sign and
//!   cancelled the natural weathervane, producing large cross-track drift.

use std::cell::Cell;

use sim_types::state::A320PhysicsState;

// ---------------------------------------------------------------------------
// Geometry / target constants (all estimates)
// ---------------------------------------------------------------------------

/// Runway threshold station in the scenario NED frame (body +x = runway heading).
pub const RUNWAY_THRESHOLD_X_M: f64 = 0.0;
/// Modelled usable runway length.
pub const RUNWAY_LENGTH_M: f64 = 3600.0;
/// Modelled runway half width (a transport-category estimate).
pub const RUNWAY_HALF_WIDTH_M: f64 = 22.75;
/// Gear height used to convert barometric altitude to radio altitude.
pub const GEAR_HEIGHT_M: f64 = 2.45;

const GLIDE_TAN: f64 = 0.0524077793; // tan(3 deg)
const GLIDE_KH: f64 = 0.12;          // sink correction per metre of path error, 1/s
const V_APP_M_S: f64 = 78.0;         // ~152 kt approach speed (~1.25 x Vs in this model)

/* Flare entry at ~49 ft RA (slightly earlier than the old 45 ft) combined with
 * a stronger sink-error pitch feed-forward. This is the combination measured
 * to soften the touchdown across the approach-speed / crosswind matrix. */
const FLARE_HEIGHT_M: f64 = 15.0;
const TD_SINK_TARGET_M_S: f64 = 1.0; // target sink rate at touchdown
/* Keep thrust through most of the flare to preserve airspeed (and therefore
 * lift authority); idle only in the last few metres. */
const IDLE_RA_M: f64 = 5.0;
/* Flare entry is led by TIME TO CONTACT, not a fixed height: a high-sink
 * arrival (e.g. after an engine relight delay) needs many metres of runway
 * to arrest the descent, while a shallow glide keeps the original ~15 m
 * entry. This is a pure observable-signal schedule, not a scripted
 * touchdown point. */
const FLARE_LEAD_S: f64 = 5.5;
const FLARE_ENTRY_MAX_M: f64 = 100.0;

const APPROACH_PITCH_RAD: f64 = 0.0698132; // 4 deg nose up on the glide path
const TOUCHDOWN_PITCH_RAD: f64 = 0.0087266; // 0.5 deg, nose gear lowering
const MAX_PITCH_CMD_RAD: f64 = 0.22;        // ~12.6 deg; high-sink flare authority
const MIN_PITCH_CMD_RAD: f64 = -0.12;       // ~-7 deg, energy-recovery nose-down
/* Alpha guard. The CLI approach fix is seeded with the engines below the
 * running threshold, so the C++ engine model needs its 8 s relight delay
 * before thrust is available. Holding the 3 deg pitch attitude during that
 * window stalls the aircraft (alpha > 0.35 rad, sink > 19 m/s). Capping the
 * pitch demand against measured alpha trades altitude for airspeed until the
 * engines spool, which is the physically correct energy management. */
const ALPHA_APPROACH_TARGET_RAD: f64 = 0.21; // ~12 deg, near best glide in this model
const ALPHA_THRUST_TARGET_RAD: f64 = 0.24;   // ~19.5 deg, thrust available: allow max lift
const ALPHA_FLARE_TARGET_RAD: f64 = 0.26;    // ~20.6 deg, flare needs peak lift
const LOW_THRUST_GUARD_N: f64 = 30_000.0;    // both engines below idle thrust
/* A small, bounded nose-down attitude during the thrust outage converts
 * altitude into airspeed. Measured with the real C++ engine model: without
 * it the aircraft decelerates below the speed at which full flaps can support
 * its weight and touches down at ~15 m/s; with it the approach re-energises
 * and the flare can arrest the sink. It is an energy-management command, not
 * a prescribed trajectory. */
const LOW_THRUST_DIVE_PITCH_RAD: f64 = -0.10; // ~5.7 deg nose down
const PITCH_SINK_GAIN: f64 = 0.040;         // rad per (m/s) of sink excess
const FLARE_PITCH_GAIN: f64 = 0.045;        // rad of nose-up feed-forward
const FLARE_MIN_PITCH_RAD: f64 = 0.11;      // ~6.3 deg floor through the flare

/* Cascaded pitch-rate loop. The airframe's elevator->pitch response is slow,
 * so a bounded pitch-rate demand with a fast inner rate loop is well damped. */
const PITCH_RATE_KP: f64 = 1.0;
const PITCH_RATE_MAX_RAD_S: f64 = 0.25;
const ELEVATOR_KQ: f64 = 1.2;
/* Elevator feed-forward trimming the nose-down moment of full landing flaps
 * (CM_FLAP / CM_DE ~= 0.09 rad), plus a small ground-effect tail term. */
const ELEVATOR_FLAP_TRIM_RAD: f64 = 0.10;
const ELEVATOR_LIMIT_RAD: f64 = 0.30;

const THROTTLE_TRIM: f64 = 0.60;
/* Full flap + gear drag is large in this model: the speed-hold loop needs
 * enough authority to keep Vapp, otherwise the aircraft sinks below the
 * glide path and cannot flare. The floor prevents the slow (3 s) engine
 * spool from collapsing when the approach starts slightly fast. */
const THROTTLE_KP: f64 = 0.025;
const THROTTLE_KI: f64 = 0.012;
const THROTTLE_I_LIMIT: f64 = 0.50;
const THROTTLE_FLOOR: f64 = 0.35;
const THROTTLE_MAX: f64 = 1.00;

const BRAKE_TARGET: f64 = 0.92;
const BRAKE_RAMP_S: f64 = 1.2;

/// Modelled wheelbase (documented A320 estimate), used to convert a desired
/// yaw rate into a nosewheel steering angle.
const WHEELBASE_M: f64 = 12.64;
const NWS_MAX_RAD: f64 = 0.20;       // ~11.5 deg, landing steering limit
const NWS_YAW_RATE_MAX: f64 = 0.30;  // enough authority against crosswind weathervane

/* Air lateral control: a wind feed-forward crab angle plus a bounded
 * heading/track loop. The previous sideslip term had the wrong sign: it
 * cancelled the natural weathervane and let a 10 kt crosswind push the
 * aircraft more than a runway width off centre before the flare. */
const AIR_K_TRACK: f64 = 0.003;      // desired ground track per m of cross-track
const AIR_TRACK_MAX_RAD: f64 = 0.08;
const AIR_PSI_CMD_MAX_RAD: f64 = 0.12;
const AIR_K_PSI: f64 = 1.6;          // yaw-rate demand per rad heading error
const AIR_K_GAMMA: f64 = 0.8;        // yaw-rate demand per rad track error
const AIR_YAW_RATE_MAX: f64 = 0.12;
const AIR_K_R: f64 = 1.2;            // rudder per rad/s of yaw-rate error
/* Sideslip damping: beta is measured in body axes, so a positive beta needs a
 * positive rudder to turn the nose back into the relative wind. */
const AIR_K_BETA: f64 = 0.30;
const AIR_SURFACE_LIMIT_RAD: f64 = 0.25;
/* Wings-level hold (ailerons). Large beta otherwise rolls the aircraft via
 * CL_beta, dumping lift and turning a lateral excursion into a hard landing. */
const AIR_K_PHI: f64 = 1.5;
const AIR_K_P: f64 = 0.8;
const AIR_BETA_ROLL_FEEDFORWARD: f64 = 1.25; // ~ -CL_beta / CL_aileron
const AIR_AILERON_LIMIT_RAD: f64 = 0.30;

const NWS_K_TRACK: f64 = 0.008;      // desired track angle per m of cross-track
const NWS_TRACK_MAX_RAD: f64 = 0.12;
const NWS_K_YAW: f64 = 4.0;          // yaw-rate demand per rad of track error
const NWS_K_PSI: f64 = 1.5;          // heading restoring term
/* A steady crosswind otherwise leaves a constant cross-track offset: bounded
 * integral action on the error removes that bias without windup. */
const NWS_KI: f64 = 0.0015;
const NWS_I_LIMIT: f64 = 25.0;

const STOP_SPEED_M_S: f64 = 0.4;     // considered stopped below this speed
const DT_DEFAULT_S: f64 = 1.0 / 120.0;

/* An approach fix is only recognisable from `A320PhysicsState`. Capture the
 * runway frame on the first low-altitude, airborne call: the velocity vector
 * at the fix is aligned with the runway (a documented scenario invariant,
 * true for both the aligned test range and the CLI KSFO scenario). Without
 * this the guidance assumes the runway is NED-north, which is wrong for any
 * real airport heading (KSFO 10L is ~118 deg) and sends the aircraft far off
 * centreline before the flare. */
const FRAME_CAPTURE_RA_M: f64 = 200.0;
const FRAME_CAPTURE_MIN_SPEED_M_S: f64 = 30.0;
const FRAME_THRESHOLD_MIN_M: f64 = 200.0;
const FRAME_THRESHOLD_MAX_M: f64 = 5000.0;

/// Runway-aligned NED frame, captured from the approach-fix state.
///
/// `legacy()` reproduces the original north-aligned frame used by the
/// standalone range tests (threshold at x = 0, centreline y = 0).
#[derive(Copy, Clone, Debug, PartialEq)]
struct RunwayFrame {
    heading_rad: f64,
    cos_h: f64,
    sin_h: f64,
    fix_n_m: f64,
    fix_e_m: f64,
    /// Along-track distance from the captured fix to the runway threshold,
    /// inferred from radio altitude assuming a 3 deg glide path at the fix.
    threshold_along_m: f64,
}

impl RunwayFrame {
    fn legacy() -> Self {
        Self {
            heading_rad: 0.0, cos_h: 1.0, sin_h: 0.0,
            fix_n_m: 0.0, fix_e_m: 0.0, threshold_along_m: 0.0,
        }
    }

    fn along_m(&self, s: &A320PhysicsState) -> f64 {
        (s.position_ned[0] - self.fix_n_m) * self.cos_h
            + (s.position_ned[1] - self.fix_e_m) * self.sin_h
    }

    fn cross_track_m(&self, s: &A320PhysicsState) -> f64 {
        -(s.position_ned[0] - self.fix_n_m) * self.sin_h
            + (s.position_ned[1] - self.fix_e_m) * self.cos_h
    }

    fn distance_to_threshold_m(&self, s: &A320PhysicsState) -> f64 {
        self.threshold_along_m - self.along_m(s)
    }

    fn heading_error_rad(&self, psi_rad: f64) -> f64 {
        wrap_pi(psi_rad - self.heading_rad)
    }

    fn track_rad(&self, s: &A320PhysicsState) -> f64 {
        wrap_pi(s.velocity_ned[1].atan2(s.velocity_ned[0]) - self.heading_rad)
    }

    /// Cross-runway wind component (positive pushes toward +cross-track).
    fn crosswind_m_s(&self, s: &A320PhysicsState) -> f64 {
        -s.wind_ned[0] * self.sin_h + s.wind_ned[1] * self.cos_h
    }
}

// ---------------------------------------------------------------------------
// Public data types
// ---------------------------------------------------------------------------

/// Landing sequence phase, derived from radio altitude and C++ contact state.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum LandingPhase {
    /// Stable descent on the glide path, gear down, speed held.
    Approach,
    /// Nose-up flare commanded from RA / sink rate / airspeed.
    Flare,
    /// First C++ gear contact (mains first); impact recorded.
    Touchdown,
    /// Wheel brakes and spoilers active, anti-skid modulated by hydraulics.
    Braking,
    /// Directional control holds the centreline while decelerating.
    Rollout,
    /// Ground speed below the stop threshold.
    Stopped,
}

impl LandingPhase {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Approach => "APPROACH",
            Self::Flare => "FLARE",
            Self::Touchdown => "TOUCHDOWN",
            Self::Braking => "BRAKING",
            Self::Rollout => "ROLLOUT",
            Self::Stopped => "STOPPED",
        }
    }
}

/// Bounded physical commands produced by the guidance. The caller routes them
/// through the owning subsystems (hydraulics for gear/brakes/steering, FBW for
/// surfaces, throttle levers for thrust); none is written into physics here.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct LandingCommand {
    pub elevator_rad: f64,
    pub aileron_rad: f64,
    pub rudder_rad: f64,
    pub throttle: f64,
    pub spoiler: f64,
    pub flap_rad: f64,
    pub gear_down: bool,
    pub brake: f64,
    pub steering_rad: f64,
    /// Target pitch attitude used to derive the elevator command (telemetry).
    pub target_pitch_rad: f64,
    /// Bounded pitch-RATE demand feeding the elevator loop. Exposed so an
    /// adapter driving FBW can reproduce the same demand with a stick input
    /// instead of writing `elevator_rad` directly.
    pub pitch_rate_cmd_rad_s: f64,
    /// Target sink rate used to derive the flare (telemetry).
    pub target_sink_m_s: f64,
    /// Flare authority 0..1 (telemetry).
    pub flare_fraction: f64,
}

impl Default for LandingCommand {
    fn default() -> Self {
        Self {
            elevator_rad: 0.0, aileron_rad: 0.0, rudder_rad: 0.0,
            throttle: 0.0, spoiler: 0.0, flap_rad: 0.0, gear_down: true,
            brake: 0.0, steering_rad: 0.0, target_pitch_rad: 0.0,
            pitch_rate_cmd_rad_s: 0.0, target_sink_m_s: 0.0, flare_fraction: 0.0,
        }
    }
}

/// One telemetry sample, recorded after each physics step.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct LandingTelemetry {
    pub t_s: f64,
    pub phase: LandingPhase,
    pub radio_altitude_m: f64,
    pub sink_rate_m_s: f64,       // positive downward
    pub target_sink_m_s: f64,
    pub eas_m_s: f64,
    pub pitch_deg: f64,
    pub alpha_rad: f64,
    pub beta_rad: f64,
    pub thrust_n: f64,
    pub target_pitch_deg: f64,
    pub x_m: f64,
    pub cross_track_m: f64,
    pub heading_deg: f64,
    pub ground_speed_m_s: f64,
    pub contact: i32,
    pub on_ground: bool,
    /// Commanded elevator / rudder / throttle (telemetry for flare quality).
    pub elevator_rad: f64,
    pub rudder_rad: f64,
    pub throttle: f64,
    pub brake: f64,
    pub steering_rad: f64,
    pub g_load: f64,
}

/// Measured outcome of a landing run. Distances are relative to the modelled
/// runway threshold and are measured from actual C++ integrated positions.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct LandingReport {
    /// Sink rate (positive down, m/s) on the step before first gear contact.
    pub touchdown_sink_rate_m_s: f64,
    /// Airspeed at first gear contact.
    pub touchdown_speed_m_s: f64,
    /// NED x/y at first gear contact.
    pub touchdown_x_m: f64,
    pub touchdown_y_m: f64,
    /// Contact bitmask at first gear contact (mains = bits 2 and 4).
    pub touchdown_contact: i32,
    /// Distance flown from threshold to touchdown.
    pub touchdown_distance_m: f64,
    /// NED x/y where the aircraft came to rest.
    pub stop_x_m: f64,
    pub stop_y_m: f64,
    /// Distance from touchdown to full stop.
    pub stopping_distance_m: f64,
    /// Simulated time of the run.
    pub elapsed_s: f64,
    /// Largest sink rate during the stable approach (before flare).
    pub max_approach_sink_m_s: f64,
    /// Smallest sink rate during the flare (before touchdown).
    pub min_flare_sink_m_s: f64,
    /// Largest absolute cross-track deviation over the whole run.
    pub max_cross_track_m: f64,
    /// Whether first contact was on the modelled runway.
    pub touchdown_on_runway: bool,
    /// Whether the aircraft stopped on the modelled runway.
    pub stopped_on_runway: bool,
    /// Number of recorded telemetry samples.
    pub samples: usize,
}

impl Default for LandingReport {
    fn default() -> Self {
        Self {
            touchdown_sink_rate_m_s: 0.0, touchdown_speed_m_s: 0.0,
            touchdown_x_m: 0.0, touchdown_y_m: 0.0, touchdown_contact: 0,
            touchdown_distance_m: 0.0, stop_x_m: 0.0, stop_y_m: 0.0,
            stopping_distance_m: 0.0, elapsed_s: 0.0,
            max_approach_sink_m_s: 0.0, min_flare_sink_m_s: f64::INFINITY,
            max_cross_track_m: 0.0, touchdown_on_runway: false,
            stopped_on_runway: false, samples: 0,
        }
    }
}

// ---------------------------------------------------------------------------
// Pure observable helpers
// ---------------------------------------------------------------------------

/// Radio altitude: height of the lowest gear above the runway plane.
///
/// NED z is positive down and `ground_elevation_m` is the terrain/runway
/// height above the datum (positive up), so AGL = -z - elevation. The gear
/// hangs `GEAR_HEIGHT_M` below the CG, so the wheel height is AGL minus that.
/// The earlier `+ ground_elevation_m` form inflated RA by twice the field
/// elevation (238 m at LFPG, 264 m at KSEA) and prevented guidance capture.
pub fn radio_altitude_m(s: &A320PhysicsState) -> f64 {
    (-s.position_ned[2] - s.ground_elevation_m - GEAR_HEIGHT_M).max(0.0)
}

/// Positive-down sink rate from the inertial vertical velocity.
/// NED z is positive DOWN, so descending gives a positive vertical velocity.
pub fn sink_rate_m_s(s: &A320PhysicsState) -> f64 {
    s.velocity_ned[2]
}

/// Radio altitude at which the flare is entered, from observed sink rate.
/// Nominal approaches keep the fixed ~15 m entry; a high-sink arrival gets a
/// proportionally earlier (time-led) flare.
pub fn flare_entry_height_m(s: &A320PhysicsState) -> f64 {
    (FLARE_HEIGHT_M).max(FLARE_LEAD_S * sink_rate_m_s(s).max(0.0))
        .min(FLARE_ENTRY_MAX_M)
}

/// 3-2-1 Euler angles: roll, pitch (positive nose up), heading.
pub fn euler_deg(q: &[f64; 4]) -> (f64, f64, f64) {
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    let r11 = 1.0 - 2.0 * (y * y + z * z);
    let r21 = 2.0 * (x * y + w * z);
    let r31 = 2.0 * (x * z - w * y);
    let r32 = 2.0 * (y * z + w * x);
    let r33 = 1.0 - 2.0 * (x * x + y * y);
    (
        r32.atan2(r33).to_degrees(),
        (-r31).clamp(-1.0, 1.0).asin().to_degrees(),
        r21.atan2(r11).to_degrees(),
    )
}

fn wrap_pi(a: f64) -> f64 {
    let mut a = a;
    while a > std::f64::consts::PI { a -= 2.0 * std::f64::consts::PI; }
    while a < -std::f64::consts::PI { a += 2.0 * std::f64::consts::PI; }
    a
}

fn clamp(v: f64, lo: f64, hi: f64) -> f64 {
    if v.is_finite() { v.clamp(lo, hi) } else { lo }
}

// ---------------------------------------------------------------------------
// Guidance
// ---------------------------------------------------------------------------

/// Physical landing-sequence guidance. Stateless in the sense that all
/// commands are functions of the supplied state; internal members only hold
/// the throttle integrator, the post-touchdown timer and telemetry history.
#[derive(Clone, Debug)]
pub struct LandingGuidance {
    t_s: f64,
    phase: LandingPhase,
    throttle_integral: f64,
    cross_track_integral: f64,
    time_since_touchdown: f64,
    /// Runway frame captured at the approach fix. `Cell` keeps `command()`
    /// read-only with respect to the caller's physics state.
    runway_frame: Cell<Option<RunwayFrame>>,
    telemetry: Vec<LandingTelemetry>,
    report: LandingReport,
    last_command: LandingCommand,
}

impl Default for LandingGuidance {
    fn default() -> Self { Self::new() }
}

impl LandingGuidance {
    pub fn new() -> Self {
        Self {
            t_s: 0.0,
            phase: LandingPhase::Approach,
            throttle_integral: 0.0,
            cross_track_integral: 0.0,
            time_since_touchdown: 0.0,
            runway_frame: Cell::new(None),
            telemetry: Vec::new(),
            report: LandingReport::default(),
            last_command: LandingCommand::default(),
        }
    }

    pub fn phase(&self) -> LandingPhase { self.phase }
    pub fn telemetry(&self) -> &[LandingTelemetry] { &self.telemetry }
    pub fn report(&self) -> LandingReport { self.report }
    pub fn last_command(&self) -> LandingCommand { self.last_command }

    /// Return the (lazily captured) runway-aligned frame. At cruise altitude
    /// the north-aligned legacy frame is returned without latching, so a
    /// controller constructed before the approach still calibrates at the fix.
    fn frame(&self, s: &A320PhysicsState) -> RunwayFrame {
        if let Some(f) = self.runway_frame.get() { return f; }
        let on_ground = s.on_ground != 0 || s.contact != 0;
        let ra = radio_altitude_m(s);
        let speed = s.velocity_ned[0].hypot(s.velocity_ned[1]);
        if !on_ground && speed > FRAME_CAPTURE_MIN_SPEED_M_S
            && ra <= FRAME_CAPTURE_RA_M && ra > 0.0
        {
            let heading_rad = s.velocity_ned[1].atan2(s.velocity_ned[0]);
            let f = RunwayFrame {
                heading_rad,
                cos_h: heading_rad.cos(),
                sin_h: heading_rad.sin(),
                fix_n_m: s.position_ned[0],
                fix_e_m: s.position_ned[1],
                threshold_along_m: clamp(
                    ra / GLIDE_TAN, FRAME_THRESHOLD_MIN_M, FRAME_THRESHOLD_MAX_M),
            };
            self.runway_frame.set(Some(f));
            f
        } else {
            RunwayFrame::legacy()
        }
    }

    /// Runway-relative cross-track error (metres, positive right of centreline).
    pub fn cross_track_error_m(&self, s: &A320PhysicsState) -> f64 {
        self.frame(s).cross_track_m(s)
    }

    /// Compute the command for the current physics state. Pure with respect to
    /// the flight model: it reads `s` and never modifies it.
    pub fn command(&self, s: &A320PhysicsState) -> LandingCommand {
        let on_ground = s.on_ground != 0 || s.contact != 0;
        let ra = radio_altitude_m(s);
        let sink = sink_rate_m_s(s);
        let speed = s.eas_m_s.max(1.0);
        let (roll_deg, theta_deg, psi_deg) = euler_deg(&s.quat);
        let theta = theta_deg.to_radians();
        let frame = self.frame(s);
        // All lateral signals are RUNWAY-relative, not NED-north-relative.
        let psi = frame.heading_error_rad(psi_deg.to_radians());
        let cross_track = frame.cross_track_m(s);
        let track = frame.track_rad(s);
        let vx = (s.velocity_ned[0] * frame.cos_h
            + s.velocity_ned[1] * frame.sin_h).max(1.0);

        let (pitch_cmd, target_sink, flare_fraction) = if on_ground {
            (TOUCHDOWN_PITCH_RAD, 0.0, 1.0)
        } else {
            // Desired glide-path sink from geometry, corrected for path error.
            // Anchoring the 3 deg path at the captured fix works for any
            // runway heading and any approach-fix range.
            let dist_to_threshold = frame.distance_to_threshold_m(s);
            let target_ra = dist_to_threshold.max(0.0) * GLIDE_TAN;
            let glide_sink = clamp(
                speed * GLIDE_TAN + GLIDE_KH * (ra - target_ra), 0.4, 8.0);

            // Flare schedule from radio altitude and sink rate, eased with
            // smoothstep. A high sink rate starts the flare earlier so the
            // available height is enough to arrest the descent.
            let flare_h = flare_entry_height_m(s);
            let f = if ra < flare_h {
                ((flare_h - ra) / flare_h).clamp(0.0, 1.0)
            } else { 0.0 };
            let ease = f * f * (3.0 - 2.0 * f);
            let target = glide_sink * (1.0 - ease) + TD_SINK_TARGET_M_S * ease;
            let mut pitch = clamp(
                APPROACH_PITCH_RAD + PITCH_SINK_GAIN * (sink - target)
                    + FLARE_PITCH_GAIN * ease,
                -0.03, MAX_PITCH_CMD_RAD);
            /* Keep the nose up through the last few metres: a pure sink-rate
             * loop relaxes the pitch as soon as the sink briefly matches its
             * target, then the aircraft sinks again before the wheels touch. */
            if ease > 0.0 {
                pitch = pitch.max(FLARE_MIN_PITCH_RAD * ease);
            }
            /* Energy guard: with both engines below idle thrust the aircraft
             * must trade altitude for speed instead of stalling, so alpha is
             * capped at best-glide. Once thrust is back the guard relaxes and
             * the flare may use the higher alpha needed to arrest the sink. */
            let alpha_base = if s.thrust_n[0] + s.thrust_n[1] < LOW_THRUST_GUARD_N {
                ALPHA_APPROACH_TARGET_RAD
            } else {
                ALPHA_THRUST_TARGET_RAD
            };
            let alpha_target = alpha_base
                + (ALPHA_FLARE_TARGET_RAD - alpha_base) * ease;
            pitch = clamp(
                pitch.min(theta + alpha_target - s.alpha_rad),
                MIN_PITCH_CMD_RAD, MAX_PITCH_CMD_RAD);
            if s.thrust_n[0] + s.thrust_n[1] < LOW_THRUST_GUARD_N && ease == 0.0 {
                // Energy dive while both engines are out (pre-flare only).
                pitch = pitch.min(LOW_THRUST_DIVE_PITCH_RAD);
            }
            (pitch, target, ease)
        };

        let q_cmd = clamp(PITCH_RATE_KP * (pitch_cmd - theta),
            -PITCH_RATE_MAX_RAD_S, PITCH_RATE_MAX_RAD_S);
        let elevator = clamp(
            ELEVATOR_KQ * (q_cmd - s.pqr[1]) + ELEVATOR_FLAP_TRIM_RAD,
            -ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD);

        // Thrust: proportional + integral speed hold, idle in the flare.
        let speed_error = V_APP_M_S - speed;
        let throttle = if ra < IDLE_RA_M || on_ground {
            0.0
        } else {
            clamp(THROTTLE_TRIM + THROTTLE_KP * speed_error
                  + self.throttle_integral, THROTTLE_FLOOR, THROTTLE_MAX)
        };

        // Lateral guidance. In the air, a crab/track loop with rudder plus a
        // wings-level aileron hold nulls cross-track error and wind drift.
        // On the ground, nosewheel steering (routed through hydraulics) holds
        // the centreline. Steering is derived from a bounded desired YAW RATE,
        // not a large angle, so a high-speed rollout cannot be over-steered.
        let (rudder, steering) = if on_ground {
            // Runway-relative ground track; wind is already included, so
            // nulling track error also holds the centreline.
            let track_des = clamp(-NWS_K_TRACK * cross_track,
                -NWS_TRACK_MAX_RAD, NWS_TRACK_MAX_RAD);
            let track_err = wrap_pi(track_des - track);
            let r_des = clamp(
                NWS_K_YAW * track_err - NWS_K_PSI * psi
                    - NWS_KI * self.cross_track_integral,
                -NWS_YAW_RATE_MAX, NWS_YAW_RATE_MAX);
            let steer = clamp(
                (r_des * WHEELBASE_M / vx.max(10.0)).atan(),
                -NWS_MAX_RAD, NWS_MAX_RAD);
            (0.0, steer)
        } else {
            // Desired runway-relative track from cross-track error, then the
            // crab angle that cancels the CROSS-runway wind component:
            // psi_rel = track_des - asin(W_cross / V).
            let track_des = clamp(-AIR_K_TRACK * cross_track,
                -AIR_TRACK_MAX_RAD, AIR_TRACK_MAX_RAD);
            let wind_crab = (frame.crosswind_m_s(s) / speed.max(20.0))
                .clamp(-0.4, 0.4).asin();
            let psi_cmd = clamp(track_des - wind_crab,
                -AIR_PSI_CMD_MAX_RAD, AIR_PSI_CMD_MAX_RAD);
            let psi_err = wrap_pi(psi_cmd - psi);
            let r_cmd = clamp(
                AIR_K_PSI * psi_err + AIR_K_GAMMA * wrap_pi(track_des - track)
                    - 0.30 * s.pqr[2],
                -AIR_YAW_RATE_MAX, AIR_YAW_RATE_MAX);
            /* beta is the air-relative sideslip. A negative beta means the
             * nose is right of the relative wind, so a negative rudder turns
             * it INTO the wind. The old code used the opposite sign, opposing
             * the natural weathervane and causing large downwind drift. */
            let rud = clamp(
                AIR_K_R * (r_cmd - s.pqr[2]) + AIR_K_BETA * s.beta_rad,
                -AIR_SURFACE_LIMIT_RAD, AIR_SURFACE_LIMIT_RAD);
            (rud, 0.0)
        };
        /* Keep the wings level in the air: a sideslip excursion creates a
         * CL_beta rolling moment which, if unchecked, loses lift and converts
         * a lateral correction into a sink-rate spike before touchdown. */
        let aileron = if on_ground {
            0.0
        } else {
            clamp(AIR_K_PHI * roll_deg.to_radians() + AIR_K_P * s.pqr[0]
                    - AIR_BETA_ROLL_FEEDFORWARD * s.beta_rad,
                -AIR_AILERON_LIMIT_RAD, AIR_AILERON_LIMIT_RAD)
        };

        // Brake ramp after touchdown; hydraulics applies anti-skid modulation.
        let brake = if on_ground {
            clamp(BRAKE_TARGET * self.time_since_touchdown / BRAKE_RAMP_S,
                  0.0, BRAKE_TARGET)
        } else { 0.0 };

        // Speedbrakes deploy only AFTER gear contact: deploying them in the
        // last few feet dumps lift and causes a hard touchdown.
        let spoiler = if on_ground { 1.0 } else { 0.0 };
        // Full landing flaps (~35 deg), within the frozen sanitisation range.
        let flap_rad = 35.0_f64.to_radians();

        LandingCommand {
            elevator_rad: elevator,
            aileron_rad: aileron,
            rudder_rad: rudder,
            throttle,
            spoiler,
            flap_rad,
            gear_down: true,
            brake,
            steering_rad: steering,
            target_pitch_rad: pitch_cmd,
            pitch_rate_cmd_rad_s: q_cmd,
            target_sink_m_s: target_sink,
            flare_fraction,
        }
    }

    /// Record one post-step observation. `pre_step_sink_m_s` is the positive-down
    /// sink rate measured BEFORE the C++ step, which is the physically correct
    /// value at the instant of touchdown (the ground model damps it in-step).
    pub fn observe(&mut self, s: &A320PhysicsState, cmd: &LandingCommand,
                   pre_step_sink_m_s: f64, dt: f64) {
        let h = if dt.is_finite() && dt > 0.0 { dt } else { DT_DEFAULT_S };
        self.t_s += h;
        self.last_command = *cmd;
        let ra = radio_altitude_m(s);
        let sink = sink_rate_m_s(s);
        let on_ground = s.on_ground != 0 || s.contact != 0;
        let (_, pitch_deg, heading_deg) = euler_deg(&s.quat);

        let frame = self.frame(s);
        let cross_track = frame.cross_track_m(s);
        // Runway-relative distance from threshold; identical to NED x in the
        // north-aligned standalone range, but correct at any airport heading.
        let distance_m = frame.along_m(s) - frame.threshold_along_m;
        let speed = s.velocity_ned[0].hypot(s.velocity_ned[1]);

        // Phase state machine.
        match self.phase {
            LandingPhase::Approach => {
                if on_ground {
                    self.phase = LandingPhase::Touchdown;
                    self.time_since_touchdown = 0.0;
                } else if ra <= flare_entry_height_m(s) {
                    self.phase = LandingPhase::Flare;
                }
            }
            LandingPhase::Flare => {
                if on_ground {
                    self.phase = LandingPhase::Touchdown;
                    self.time_since_touchdown = 0.0;
                }
            }
            LandingPhase::Touchdown => {
                self.time_since_touchdown += h;
                if self.time_since_touchdown > 0.5 {
                    self.phase = LandingPhase::Braking;
                }
            }
            LandingPhase::Braking => {
                self.time_since_touchdown += h;
                if speed < STOP_SPEED_M_S {
                    self.phase = LandingPhase::Stopped;
                } else if self.time_since_touchdown > 3.0 {
                    self.phase = LandingPhase::Rollout;
                }
            }
            LandingPhase::Rollout => {
                self.time_since_touchdown += h;
                if speed < STOP_SPEED_M_S {
                    self.phase = LandingPhase::Stopped;
                }
            }
            LandingPhase::Stopped => {}
        }

        // Throttle integrator (anti-windup, only while airborne and tracking).
        if !on_ground {
            let e = V_APP_M_S - s.eas_m_s.max(1.0);
            self.throttle_integral = clamp(
                self.throttle_integral + THROTTLE_KI * e * h,
                -THROTTLE_I_LIMIT, THROTTLE_I_LIMIT);
        }
        // Ground steering integral removes the steady crosswind offset.
        if on_ground {
            self.cross_track_integral = clamp(
                self.cross_track_integral + cross_track * h,
                -NWS_I_LIMIT, NWS_I_LIMIT);
        }

        // Measured report values.
        if on_ground && self.report.touchdown_contact == 0 {
            self.report.touchdown_sink_rate_m_s = pre_step_sink_m_s.max(0.0);
            self.report.touchdown_speed_m_s = s.eas_m_s;
            self.report.touchdown_x_m = s.position_ned[0];
            self.report.touchdown_y_m = s.position_ned[1];
            self.report.touchdown_contact = s.contact;
            self.report.touchdown_distance_m = distance_m;
            self.report.touchdown_on_runway =
                (distance_m >= RUNWAY_THRESHOLD_X_M - 60.0)
                && (distance_m <= RUNWAY_THRESHOLD_X_M + RUNWAY_LENGTH_M)
                && cross_track.abs() <= RUNWAY_HALF_WIDTH_M;
        }
        self.report.max_approach_sink_m_s = self.report
            .max_approach_sink_m_s.max(sink);
        if self.phase == LandingPhase::Flare && !on_ground {
            self.report.min_flare_sink_m_s =
                self.report.min_flare_sink_m_s.min(sink);
        }
        self.report.max_cross_track_m =
            self.report.max_cross_track_m.max(cross_track.abs());
        if self.phase == LandingPhase::Stopped {
            self.report.stop_x_m = s.position_ned[0];
            self.report.stop_y_m = s.position_ned[1];
            self.report.stopping_distance_m =
                distance_m - self.report.touchdown_distance_m;
            self.report.stopped_on_runway =
                (distance_m >= RUNWAY_THRESHOLD_X_M)
                && (distance_m <= RUNWAY_THRESHOLD_X_M + RUNWAY_LENGTH_M)
                && cross_track.abs() <= RUNWAY_HALF_WIDTH_M;
        }
        self.report.elapsed_s = self.t_s;
        self.report.samples += 1;

        self.telemetry.push(LandingTelemetry {
            t_s: self.t_s,
            phase: self.phase,
            radio_altitude_m: ra,
            sink_rate_m_s: sink,
            target_sink_m_s: cmd.target_sink_m_s,
            eas_m_s: s.eas_m_s,
            pitch_deg,
            alpha_rad: s.alpha_rad,
            beta_rad: s.beta_rad,
            thrust_n: s.thrust_n[0] + s.thrust_n[1],
            target_pitch_deg: cmd.target_pitch_rad.to_degrees(),
            x_m: s.position_ned[0],
            cross_track_m: cross_track,
            heading_deg,
            ground_speed_m_s: speed,
            contact: s.contact,
            on_ground,
            elevator_rad: cmd.elevator_rad,
            rudder_rad: cmd.rudder_rad,
            throttle: cmd.throttle,
            brake: cmd.brake,
            steering_rad: cmd.steering_rad,
            g_load: s.g_load,
        });
    }
}

#[cfg(test)]
mod unit_tests {
    use super::*;

    fn seed() -> A320PhysicsState {
        let mut s = A320PhysicsState::default();
        s.quat[0] = 1.0;
        s.position_ned[0] = -1500.0;
        s.position_ned[2] = -80.0;
        s.velocity_ned = [V_APP_M_S, 0.0, V_APP_M_S * GLIDE_TAN];
        s.eas_m_s = V_APP_M_S;
        s.mass_kg = 64_000.0;
        s.gear_position = 1.0;
        s.rho_kg_m3 = 1.225;
        return s;
    }

    #[test]
    fn radio_altitude_uses_gear_height() {
        let mut s = seed();
        s.position_ned[2] = -80.0;
        assert!((radio_altitude_m(&s) - (80.0 - GEAR_HEIGHT_M)).abs() < 1e-9);
    }

    #[test]
    fn flare_command_reduces_target_sink_and_pitches_up() {
        let g = LandingGuidance::new();
        let mut s = seed();
        // On the 3 deg glide path at x = -1500 m: RA ~= 78.6 m.
        s.position_ned[2] = -(1500.0 * GLIDE_TAN + GEAR_HEIGHT_M);
        let approach = g.command(&s);
        // In the flare at x = -350 m: RA = 15 m (< FLARE_HEIGHT_M).
        s.position_ned[0] = -350.0;
        s.position_ned[2] = -(15.0 + GEAR_HEIGHT_M);
        let flare = g.command(&s);
        assert!(flare.target_sink_m_s < approach.target_sink_m_s,
            "flare target sink {} !< approach {}",
            flare.target_sink_m_s, approach.target_sink_m_s);
        assert!(flare.target_pitch_rad > approach.target_pitch_rad,
            "flare pitch {} !> approach {}",
            flare.target_pitch_rad, approach.target_pitch_rad);
        assert!(flare.elevator_rad >= 0.0, "flare must command nose-up elevator");
    }

    #[test]
    fn runway_frame_calibrates_to_a_non_north_approach() {
        let g = LandingGuidance::new();
        let mut s = seed();
        // Runway heading +90 deg (east); the fix is 1909 m west of the
        // threshold on a 3 deg path. The legacy north-aligned frame would
        // report ~1909 m of cross-track and command a full-scale turn.
        s.position_ned = [0.0, -(100.0 / GLIDE_TAN), -(100.0 + GEAR_HEIGHT_M)];
        s.velocity_ned = [0.0, V_APP_M_S, V_APP_M_S * GLIDE_TAN];
        let half = std::f64::consts::FRAC_PI_4; // 90 deg yaw, quaternion half angle
        s.quat = [half.cos(), 0.0, 0.0, half.sin()];
        let c = g.command(&s);
        assert!(g.cross_track_error_m(&s).abs() < 1e-6,
            "aligned approach must have no cross-track error");
        assert!(c.rudder_rad.abs() < 0.1,
            "aligned approach must not demand a large turn: {}", c.rudder_rad);
        assert!((c.target_sink_m_s - V_APP_M_S * GLIDE_TAN).abs() < 1.0,
            "glide-path sink must use the captured frame: {}", c.target_sink_m_s);
    }

    #[test]
    fn runway_frame_corrects_cross_track_in_rotated_frame() {
        let g = LandingGuidance::new();
        let half = std::f64::consts::FRAC_PI_4; // 90 deg yaw, quaternion half angle
        let mut s = seed();
        // Capture the runway frame on-centreline at the approach fix.
        s.position_ned = [0.0, -(100.0 / GLIDE_TAN), -(100.0 + GEAR_HEIGHT_M)];
        s.velocity_ned = [0.0, V_APP_M_S, V_APP_M_S * GLIDE_TAN];
        s.quat = [half.cos(), 0.0, 0.0, half.sin()];
        let _ = g.command(&s);
        // Now drift 20 m south of an eastbound centreline: +20 m cross-track.
        s.position_ned[0] = -20.0;
        let c = g.command(&s);
        assert!((g.cross_track_error_m(&s) - 20.0).abs() < 1e-6);
        assert!(c.rudder_rad.abs() > 1e-4, "cross-track must demand a correction");
    }

    #[test]
    fn ground_command_applies_brakes_spoiler_and_steering() {
        let mut g = LandingGuidance::new();
        g.phase = LandingPhase::Touchdown;
        g.time_since_touchdown = 1.0;
        let mut s = seed();
        s.on_ground = 1;
        s.contact = 6;
        s.position_ned[2] = -(GEAR_HEIGHT_M - 0.1);
        s.position_ned[1] = 3.0; // right of centreline
        let c = g.command(&s);
        assert!(c.brake > 0.0);
        assert_eq!(c.spoiler, 1.0);
        assert!(c.steering_rad < 0.0, "steering must turn back to centreline");
        assert_eq!(c.throttle, 0.0);
    }
}
