/*
 * engine_model.cpp -- Credible operational turbofan model (CFM56-5B class).
 * Owner: AGENT 06 (Engine Simulation).
 *
 * Implements the FROZEN class declared in cpp/include/a320_internal.hpp.
 * Because that class' private data members cannot be changed, all additional
 * state is encoded in the existing members:
 *   - n1_, n2_                 : spool speeds, percent of design RPM.
 *   - running_                 : self-sustaining combustion flag.
 *   - fuel_on_                 : current fuel lever state (and edge memory).
 *   - start_timer_             : PHASE-CODED timer (see state machine below).
 *   - egt_, fuel_flow_, thrust_, oil_pressure_psi, vibration : outputs.
 *
 * start_timer_ encoding:
 *   > 0  : start sequence in progress / recent start.
 *          (0, LIGHTOFF_DELAY_S)    -> starter crank (not yet lit).
 *          >= LIGHTOFF_DELAY_S      -> lit; value doubles as time since start
 *                                      for light-off transients and accel.
 *   == 0 : no active start (steady running or shut down).
 *   < 0  : failed-start latch / re-arm cooldown; magnitude = cooldown left.
 *
 * No global mutable state except the documented debug hook (engine_debug.cpp)
 * and the instance-to-slot registration that supports it (both documented in
 * cpp/engines/README.md). All outputs are finite and deterministic: no RNG,
 * no wall clock, no cross-module calls.
 */
#include "a320_internal.hpp"
#include "engine_debug.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace a320 {
namespace {

/* ------------------------------------------------------------------ data */
/* Provenance legend: [V] verified/standard, [E] engineering estimate from
 * open-source CFM56-5B / A320 literature, [P] placeholder chosen for stable
 * simulation behaviour. See cpp/engines/README.md for the full table. */
constexpr double kRhoSl          = 1.225;   // [V] ISA sea-level density, kg/m^3
constexpr double kN1Idle         = 20.0;    // [E] % N1, ground idle
constexpr double kN2Idle         = 60.0;    // [E] % N2, ground idle
constexpr double kN1Takeoff      = 88.0;    // [E] % N1, SL static takeoff
constexpr double kN2Takeoff      = 90.0;    // [E] % N2, SL static takeoff
constexpr double kN1Crank        = 3.0;     // [P] % N1 during starter crank
constexpr double kN2Crank        = 22.0;    // [E] % N2 during starter crank
constexpr double kLightoffDelay  = 8.0;     // [E] s from start initiation to light-off
constexpr double kStartAccelS    = 18.0;    // [E] s from light-off to stable idle
constexpr double kFailCooldownS  = 2.0;     // [P] s starter-off before re-arm
constexpr double kFailSentinel   = -kFailCooldownS;

constexpr double kIdleThrustFrac = 0.045;   // [E] idle fraction of static max thrust
constexpr double kThrustExp      = 2.0;     // [E] thrust vs N1 exponent
constexpr double kFfIdle         = 0.08;    // [E] kg/s per engine at idle (~290 kg/h)
constexpr double kFfTakeoff      = 0.75;    // [E] kg/s per engine at takeoff (~2700 kg/h)
constexpr double kFfCrank        = 0.008;   // [P] kg/s fuel during crank
constexpr double kEgtIdleC       = 420.0;   // [E] deg C
constexpr double kEgtTakeoffC    = 880.0;   // [E] deg C
constexpr double kEgtLightBoost  = 170.0;   // [E] deg C light-off excursion
constexpr double kEgtRiseTau     = 2.5;     // [E] s
constexpr double kEgtCoolTau     = 25.0;    // [E] s thermal inertia
constexpr double kOilIdlePsi     = 46.0;    // [E]
constexpr double kOilTakeoffPsi  = 57.0;    // [E]
constexpr double kVibBase        = 0.015;   // [P] synthetic vibration units
constexpr double kVibGain        = 0.11;    // [P]

/* ---------------------------------------------------------------- helpers */
double finite_or(double v, double fallback) noexcept {
    return std::isfinite(v) ? v : fallback;
}

double bounded(double v, double lo, double hi, double fallback) noexcept {
    return std::clamp(finite_or(v, fallback), lo, hi);
}

double first_order(double x, double target, double dt, double tau) noexcept {
    const double t = std::max(0.05, finite_or(tau, 1.0));
    return x + (target - x) * (1.0 - std::exp(-std::max(0.0, dt) / t));
}

/* EGT ambient reference from altitude (tropospheric ISA estimate [V/E]).
 * Only used as the cooling target when the engine is shut down. */
double ambient_c(double altitude_m) noexcept {
    const double t = T0_DEFAULT - LAPSE * bounded(altitude_m, 0.0, 11000.0, 0.0);
    return bounded(t - 273.15, -60.0, 50.0, 15.0);
}

/* Instance -> slot registration for the debug hook. Written only on the first
 * reset()/update() of each EngineModel instance; read-only afterwards. The
 * shipped integration calls engine 0 before engine 1, so registration order
 * matches the a320_engine_set_failure(engine, ...) index. */
const EngineModel *g_registered[2]{nullptr, nullptr};
int g_registered_count = 0;

int engine_slot(const EngineModel *self) noexcept {
    for (int i = 0; i < g_registered_count; ++i) {
        if (g_registered[i] == self) return i;
    }
    if (g_registered_count < 2) {
        g_registered[g_registered_count] = self;
        return g_registered_count++;
    }
    return 0; // deterministic fallback; not reached in normal integration
}

} // namespace

/* ------------------------------------------------------------------ reset */
void EngineModel::reset(double n1, double n2) {
    (void)engine_slot(this); // register identity for the failure hook
    n1_ = bounded(n1, 0.0, 110.0, 0.0);
    n2_ = bounded(n2, 0.0, 110.0, 0.0);

    /* A reset at approximately idle spool speeds represents an already-running
     * engine (e.g. loading a saved flight); reset() with no arguments is a
     * cold, shut-down engine (this is what the shipped a320_reset() uses). */
    running_ = (n1_ >= 0.9 * kN1Idle) && (n2_ >= 0.8 * kN2Idle);
    fuel_on_ = false;   // actual fuel state arrives via EngineControl each step
    start_timer_ = 0.0; // no active start attempt

    egt_ = running_ ? kEgtIdleC : 15.0;
    fuel_flow_ = running_ ? kFfIdle : 0.0;
    thrust_ = 0.0;      // recomputed on the next update()
    oil_pressure_psi = running_ ? kOilIdlePsi : 0.0;
    vibration = running_ ? kVibBase : 0.0;
}

/* ------------------------------------------------------------------ update */
void EngineModel::update(double dt, const EngineControl &ctl, const A320Config &cfg,
                         double rho, double mach, double altitude_m) {
    /* Guard the integrator: the FFI guarantees dt in (0, 0.1], but be robust to
     * hostile callers. Returning unchanged keeps every output finite. */
    if (!(dt > 0.0) || !std::isfinite(dt) || dt > 1.0) return;

    const int slot = engine_slot(this);
    const bool failed = a320_engine_failure_active(slot);

    /* Sanitise all external inputs. The model never sees NaN/Inf. */
    const double rho_e     = bounded(rho, 0.01, 1.5, kRhoSl);
    const double mach_e    = bounded(mach, 0.0, 3.0, 0.0);
    const double alt_e     = bounded(altitude_m, -2000.0, 30000.0, 0.0);
    const double t_ambient = ambient_c(alt_e);
    const double spool     = bounded(cfg.engine_spool_time_s, 0.1, 30.0, 1.2);
    const double thrust_max = bounded(cfg.thrust_max_per_engine_n, 0.0, 1.0e7, 120000.0);

    const double throttle = bounded(ctl.throttle, 0.0, 1.0, 0.0);
    const bool fuel = ctl.fuel_on;
    const bool starter = ctl.starter;
    const bool igniter = ctl.igniter;
    const bool start_command = starter && fuel && igniter;
    fuel_on_ = fuel;

    /* ------------------------------------------------ start/shutdown FSM */
    if (failed) {
        // Injected failure behaves as an unrecoverable flameout until cleared.
        running_ = false;
        if (start_timer_ >= 0.0) start_timer_ = kFailSentinel;
    }

    if (start_timer_ < 0.0) {
        // Failed-start / failure latch: starter must be released for a
        // cooldown period before a new attempt can be armed (or the hook must
        // be cleared first).
        if (!starter && !failed) {
            start_timer_ += dt;
            if (start_timer_ >= 0.0) start_timer_ = 0.0;
        } else if (failed) {
            start_timer_ = kFailSentinel; // hold while failure is active
        }
    } else if (running_) {
        if (!fuel) {
            // Fuel cut = flameout / shutdown.
            running_ = false;
            start_timer_ = 0.0;
        } else if (start_timer_ > 0.0) {
            start_timer_ += dt;
            // Keep the timer bounded; after the accel window the engine is
            // treated as a normal running engine.
            if (start_timer_ > kLightoffDelay + kStartAccelS) start_timer_ = 0.0;
        }
    } else {
        if (start_timer_ == 0.0 && start_command) {
            start_timer_ = dt; // arm a new start attempt
        } else if (start_timer_ > 0.0) {
            if (!start_command) {
                // Fuel, igniter or starter removed before light-off:
                // failed start. Latch until the starter is released.
                start_timer_ = kFailSentinel;
            } else {
                start_timer_ += dt;
                if (start_timer_ >= kLightoffDelay) running_ = true; // light-off
            }
        }
        // start_timer_ == 0 with no start command => shut down / windmilling.
    }

    /* ------------------------------------------------------ spool targets */
    const double n1_frac = bounded((n1_ - kN1Idle) / (kN1Takeoff - kN1Idle),
                                  0.0, 1.0, 0.0);
    const double lever = std::pow(throttle, 0.9); // mild nonlinearity [E]
    double n1_target = 0.0;
    double n2_target = 0.0;
    double tau_n1 = spool * 1.5;
    double tau_n2 = spool;

    if (running_) {
        n1_target = kN1Idle + (kN1Takeoff - kN1Idle) * lever;
        n2_target = kN2Idle + (kN2Takeoff - kN2Idle) * lever;
        const bool accelerating = (n1_target > n1_);
        if (start_timer_ >= kLightoffDelay) {
            // Post light-off: fuel-schedule-limited, slower than a throttle
            // slam in an already-stable engine [E].
            tau_n1 = std::max(tau_n1, 3.0);
            tau_n2 = std::max(tau_n2, 2.0);
        } else {
            tau_n1 *= accelerating ? 2.0 : 1.6; // [E] N1 (fan) is heavier
            tau_n2 *= accelerating ? 1.8 : 1.4; // [E] N2 (core) is lighter
        }
    } else if (start_timer_ > 0.0) {
        n1_target = kN1Crank;
        n2_target = kN2Crank;
        tau_n1 = 2.5; // [E] starter-driven crank
        tau_n2 = 1.5; // [E]
    } else {
        // Shutdown / failed start: spools wind down through zero [E].
        tau_n1 *= 2.0;
        tau_n2 *= 1.6;
    }

    n1_ = bounded(first_order(n1_, n1_target, dt, tau_n1), 0.0, 110.0, 0.0);
    n2_ = bounded(first_order(n2_, n2_target, dt, tau_n2), 0.0, 110.0, 0.0);

    /* --------------------------------------------------------- fuel flow */
    const double sigma = bounded(rho_e / kRhoSl, 0.15, 1.15, 1.0);
    const double ff_altitude = bounded(std::sqrt(sigma), 0.4, 1.1, 1.0);
    const double ff_frac = bounded((n1_ - kN1Idle) / (kN1Takeoff - kN1Idle),
                                   0.0, 1.0, 0.0);
    if (running_) {
        fuel_flow_ = (kFfIdle + (kFfTakeoff - kFfIdle) * std::pow(ff_frac, 1.3))
                     * ff_altitude;
        const double since_light = start_timer_ - kLightoffDelay;
        if (start_timer_ >= kLightoffDelay && since_light < 10.0) {
            fuel_flow_ += 0.10 * std::exp(-since_light / 5.0); // [E] accel flow
        }
    } else if (fuel && starter && start_timer_ > 0.0) {
        fuel_flow_ = kFfCrank; // [P] fuel flowing during crank
    } else {
        fuel_flow_ = 0.0;
    }
    fuel_flow_ = bounded(fuel_flow_, 0.0, 2.0, 0.0);

    /* ------------------------------------------------------------ thrust */
    /* Static SL max from config; corrected for density ratio (mass flow) and
     * Mach (ram recovery, decreasing at high subsonic Mach) [E]. */
    if (running_) {
        double thrust_frac = 0.0;
        if (n1_ < kN1Idle) {
            thrust_frac = kIdleThrustFrac *
                          std::pow(bounded(n1_ / kN1Idle, 0.0, 1.0, 0.0), 3.0);
        } else {
            thrust_frac = kIdleThrustFrac +
                          (1.0 - kIdleThrustFrac) * std::pow(n1_frac, kThrustExp);
        }
        const double mach_factor = bounded(1.0 + 0.15 * mach_e - 0.30 * mach_e * mach_e,
                                           0.6, 1.25, 1.0);
        thrust_ = bounded(thrust_max * thrust_frac * sigma * mach_factor,
                          0.0, thrust_max * 1.3, 0.0);
    } else {
        thrust_ = 0.0;
    }

    /* --------------------------------------------------------------- EGT */
    double egt_target = t_ambient;
    double egt_tau = kEgtCoolTau;
    if (running_) {
        egt_target = kEgtIdleC + (kEgtTakeoffC - kEgtIdleC) *
                     std::pow(n1_frac, 1.4); // [E]
        const double since_light = start_timer_ - kLightoffDelay;
        if (start_timer_ >= kLightoffDelay && since_light < 9.0) {
            egt_target += kEgtLightBoost * std::exp(-since_light / 3.0); // [E]
        }
        egt_tau = (egt_target > egt_) ? kEgtRiseTau : 2.0 * kEgtRiseTau;
    }
    egt_ = bounded(first_order(egt_, egt_target, dt, egt_tau),
                   t_ambient - 5.0, 1200.0, t_ambient);

    /* ---------------------------------------------- oil pressure / vib */
    if (running_) {
        oil_pressure_psi = kOilIdlePsi +
            (kOilTakeoffPsi - kOilIdlePsi) *
                bounded(n2_ / kN2Takeoff, 0.0, 1.2, 0.0);
    } else if (start_timer_ > 0.0) {
        oil_pressure_psi = 12.0 * bounded(n2_ / kN2Crank, 0.0, 1.2, 0.0); // [P]
    } else {
        oil_pressure_psi = 0.0;
    }
    oil_pressure_psi = bounded(oil_pressure_psi, 0.0, 80.0, 0.0);

    const double n2_frac = bounded(n2_ / 100.0, 0.0, 1.2, 0.0);
    vibration = running_ ? (kVibBase + kVibGain * std::pow(n2_frac, 2.2))
                         : (0.005 * n2_frac);
    vibration = bounded(vibration, 0.0, 0.5, 0.0);
}

/* ---------------------------------------------------------------- snapshot */
EngineSnapshot EngineModel::snapshot() const {
    EngineSnapshot s;
    s.n1 = finite_or(n1_, 0.0);
    s.n2 = finite_or(n2_, 0.0);
    s.egt_c = finite_or(egt_, 15.0);
    s.fuel_flow_kg_s = finite_or(fuel_flow_, 0.0);
    s.thrust_n = finite_or(thrust_, 0.0);
    s.oil_pressure_psi = finite_or(oil_pressure_psi, 0.0);
    s.vibration = finite_or(vibration, 0.0);
    s.running = running_ && std::isfinite(n1_) && std::isfinite(n2_);
    return s;
}

} // namespace a320
