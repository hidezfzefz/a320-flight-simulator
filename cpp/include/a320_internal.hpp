/*
 * a320_internal.hpp -- Internal C++ module interfaces.
 *
 * OWNERSHIP: principal architect. Subagents implement the .cpp files that
 * satisfy these declarations but must not change the declarations without
 * approval. All units SI. See docs/architecture/INTERFACES.md.
 */
#ifndef A320_INTERNAL_HPP
#define A320_INTERNAL_HPP

#include "a320_ffi.h"

namespace a320 {

/* Constants duplicated here so C++ needs no Rust headers. */
constexpr double P0_DEFAULT = 101325.0;
constexpr double T0_DEFAULT = 288.15;
constexpr double LAPSE = 0.0065;
constexpr double R_AIR = 287.05287;
constexpr double G0 = 9.80665;

/* ------------------------------------------------------------ atmosphere */
struct AtmosphereSample {
    double density = 0.0;       /* kg/m^3 */
    double temperature = 0.0;   /* K */
    double pressure = 0.0;      /* Pa */
    double speed_of_sound = 0.0;/* m/s */
};

/* ISA model. altitude_m is height above the sea-level datum. */
AtmosphereSample isa_atmosphere(double altitude_m,
                                double sea_level_pressure_pa = P0_DEFAULT,
                                double sea_level_temperature_k = T0_DEFAULT);
double dynamic_pressure(double rho, double speed);
double pressure_altitude_m(double static_pressure_pa);

/* --------------------------------------------------------- aerodynamics */
struct AeroInput {
    double alpha_rad = 0.0;
    double beta_rad = 0.0;
    double qbar_pa = 0.0;
    double mach = 0.0;
    double eas_m_s = 0.0;
    double elevator_rad = 0.0;
    double aileron_rad = 0.0;
    double rudder_rad = 0.0;
    double spoiler = 0.0;
    double flap_rad = 0.0;
    double slat_rad = 0.0;
    double gear_position = 0.0;
    double pqr[3] = {0.0, 0.0, 0.0};
    double uvw[3] = {0.0, 0.0, 0.0};
    bool on_ground = false;
    double ground_effect_height_m = 100.0;
};

struct AeroForces {
    /* Body-axis force and moment. */
    double fx = 0.0, fy = 0.0, fz = 0.0;
    double mx = 0.0, my = 0.0, mz = 0.0;
    double cl = 0.0, cd = 0.0, cy = 0.0;
    double cl_max = 1.0; /* current configuration CLmax, for stall logic */
};

AeroForces compute_aerodynamics(const AeroInput &in, const A320Config &cfg);

/* --------------------------------------------------------------- engines */
struct EngineControl {
    double throttle = 0.0; /* 0..1 lever */
    bool fuel_on = false;
    bool starter = false;
    bool igniter = false;
};

struct EngineSnapshot {
    double n1 = 0.0;
    double n2 = 0.0;
    double egt_c = 0.0;
    double fuel_flow_kg_s = 0.0;
    double thrust_n = 0.0;
    double oil_pressure_psi = 0.0;
    double vibration = 0.0;
    bool running = false;
};

class EngineModel {
public:
    EngineModel() = default;
    void reset(double n1 = 0.0, double n2 = 0.0);
    void update(double dt, const EngineControl &ctl, const A320Config &cfg,
                double rho, double mach, double altitude_m);
    EngineSnapshot snapshot() const;
private:
    double n1_ = 0.0;      /* % */
    double n2_ = 0.0;      /* % */
    double egt_ = 15.0;    /* deg C */
    double fuel_flow_ = 0.0;
    double thrust_ = 0.0;
    bool running_ = false;
    bool fuel_on_ = false;
    double start_timer_ = 0.0;
    double oil_pressure_psi = 0.0;
    double vibration = 0.0;
};

/* -------------------------------------------------------- ground contact */
/* Applies landing-gear contact, tyre friction, braking and nosewheel
 * steering to the state. Called before aerodynamic integration while the
 * aircraft is on ground. */
void apply_ground_contact(A320PhysicsState &s, const A320Config &cfg, double dt);

/* ------------------------------------------------------------ quaternions */
struct Vec3 { double x = 0, y = 0, z = 0; };
struct Quat { double w = 1, x = 0, y = 0, z = 0; };

Quat quat_normalize(const Quat &q);
Quat quat_multiply(const Quat &a, const Quat &b);
Vec3 quat_rotate(const Quat &q, const Vec3 &v);       /* rotate body vec by q */
Vec3 quat_conjugate_rotate(const Quat &q, const Vec3 &v); /* NED -> body */
void quat_to_euler(const Quat &q, double &phi, double &theta, double &psi);
Quat euler_to_quat(double phi, double theta, double psi);
/* Integrate q with body angular rates pqr over dt. */
Quat integrate_quaternion(const Quat &q, const Vec3 &pqr, double dt);

} /* namespace a320 */

#endif /* A320_INTERNAL_HPP */
