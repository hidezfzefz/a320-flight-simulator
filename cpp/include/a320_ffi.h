/*
 * a320_ffi.h -- Versioned C ABI between the C++ computational flight models
 * and the Rust simulation application.
 *
 * OWNERSHIP: This file is owned by the principal architect (AGENT 01).
 * No subagent may modify it. Requests for changes go through AGENT 01.
 *
 * UNITS: SI throughout. NED frame: x = North, y = East, z = Down (metres).
 * Body frame: x forward, y right, z down. Quaternion rotates body -> NED,
 * stored as (w, x, y, z). Angles in radians unless the name says _deg.
 *
 * MEMORY: All objects are created/destroyed through this API. The caller
 * never frees a handle with free(). All pointers in structs are owned by
 * the caller unless documented otherwise. No callbacks cross this boundary.
 */
#ifndef A320_FFI_H
#define A320_FFI_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define A320_FFI_API_VERSION 1

/* ---------------------------------------------------------------- status */
typedef enum A320Status {
    A320_OK                 = 0,
    A320_ERR_NULL_POINTER   = -1,
    A320_ERR_INVALID_ARG    = -2,
    A320_ERR_VERSION        = -3,
    A320_ERR_INTERNAL       = -4,
    A320_ERR_NOT_INITIALIZED= -5
} A320Status;

/* ------------------------------------------------- aircraft configuration */
/* Publicly documented / openly sourced A320-200 (CFM56-5B) approximations.
 * Every value here is an ENGINEERING ESTIMATE unless explicitly labelled
 * VERIFIED. See docs/data-sources/PERFORMANCE.md. Runtime-overridable. */
typedef struct A320Config {
    double mass_empty_kg;        /* ~42,100 kg (estimate)               */
    double mass_max_takeoff_kg;  /* 77,000 kg (estimate)                */
    double wing_area_m2;         /* 122.6 m^2 (estimate)                 */
    double wing_span_m;          /* 34.1 m (estimate)                    */
    double mac_m;                /* 4.19 m (estimate)                    */
    double cg_ref_x_m;           /* reference station                    */
    double ixx, iyy, izz, ixz;   /* kg m^2 (estimate)                    */
    double thrust_max_per_engine_n; /* CFM56-5B static SL ~120 kN (est)   */
    double engine_spool_time_s;  /* spool time constant (estimate)       */
    double cd0;                  /* parasite drag coefficient (estimate) */
    double oswald_efficiency;    /* (estimate)                           */
    double cl_alpha;             /* per rad (estimate)                   */
    double cl_max_clean;         /* (estimate)                           */
    double cl_max_landing;       /* (estimate)                           */
    double stall_alpha_deg;      /* (estimate)                           */
    double gear_height_m;        /* gear compression reference           */
    double wheelbase_m;          /* (estimate)                           */
    double track_m;              /* (estimate)                           */
} A320Config;

/* ----------------------------------------------------------------- state */
/* This is the single transfer buffer between Rust orchestration and C++
 * computation. Rust owns the "INPUT" block, C++ owns the "OUTPUT" block.
 * It is embedded verbatim in the Rust AircraftState (no copy/duplication). */
typedef struct A320PhysicsState {
    /* ---- Rust-owned INPUT: integration and kinematics seed ---- */
    double position_ned[3];      /* m        NED                         */
    double velocity_ned[3];      /* m/s      NED                         */
    double uvw[3];               /* m/s      body-frame                  */
    double quat[4];              /* body->NED, (w,x,y,z)                 */
    double pqr[3];               /* rad/s    body angular rates          */
    double mass_kg;              /* kg       current aircraft mass        */
    double cg_offset[3];         /* m        CG from reference            */
    double inertia[3];           /* Ixx,Iyy,Izz kg m^2                   */

    /* ---- Rust-owned INPUT: computed control surface deflections ---- */
    double elevator_rad;         /* effective elevator deflection         */
    double aileron_rad;          /* effective roll command (differential)  */
    double rudder_rad;           /* effective rudder deflection            */
    double spoiler;              /* 0..1                                   */
    double flap_rad;             /* effective high-lift setting            */
    double slat_rad;             /* effective high-lift setting            */
    double throttle[2];          /* lever 0..1                             */
    double gear_position;        /* 0 retracted .. 1 down & locked         */
    double brake[2];             /* 0..1 per wheel group                   */
    double steering_rad;         /* nosewheel steering                     */
    int32_t parking_brake;       /* 0/1                                    */
    int32_t on_ground;           /* 0/1 input seed, output is authoritative */

    /* ---- Rust-owned INPUT: environment ---- */
    double rho_kg_m3;            /* air density                            */
    double temperature_k;        /* static air temperature                 */
    double pressure_pa;          /* static pressure                        */
    double speed_of_sound;       /* m/s                                    */
    double wind_ned[3];          /* steady wind NED m/s                    */
    double turbulence_ned[3];    /* gust/disturbance NED m/s               */
    double ground_elevation_m;   /* terrain/runway height above datum (m) */

    /* ---- C++-owned OUTPUT: derived aerodynamics ---- */
    double qbar_pa;              /* dynamic pressure                       */
    double alpha_rad;            /* angle of attack                        */
    double beta_rad;             /* sideslip                                */
    double tas_m_s;              /* true airspeed                          */
    double eas_m_s;              /* equivalent airspeed                    */
    double mach;
    double lift_n, drag_n, side_force_n;
    double pitch_mom, roll_mom, yaw_mom; /* N m                            */

    /* ---- C++-owned OUTPUT: engines ---- */
    double n1[2];                /* % 0..100+                              */
    double n2[2];                /* %                                      */
    double egt_c[2];             /* deg C                                  */
    double fuel_flow_kg_s[2];
    double thrust_n[2];          /* per engine                             */
    double oil_pressure_psi[2];
    double vibration[2];
    int32_t engine_running[2];   /* 0/1                                    */

    /* ---- C++-owned OUTPUT: ground / integration ---- */
    double accel_body[3];        /* m/s^2 body                             */
    double gear_compression[4];  /* m (nose, L-main, R-main, spare)        */
    double wheel_speed[3];       /* rad/s                                  */
    double g_load;               /* load factor                            */
    int32_t contact;             /* bitmask: 1 nose, 2 L main, 4 R main    */
} A320PhysicsState;

typedef struct A320Handle A320Handle; /* opaque */

/* --------------------------------------------------------------- API ---- */
/* Library / ABI version. Returns A320_FFI_API_VERSION. */
int32_t a320_api_version(void);
/* Human-readable implementation version string, never null. */
const char *a320_version_string(void);

/* Fill cfg with documented default estimates. Returns A320_OK. */
A320Status a320_config_default(A320Config *cfg);

/* Create a model instance from cfg. cfg may be NULL to use defaults.
 * Returns NULL on failure. Destroy with a320_destroy. */
A320Handle *a320_create(const A320Config *cfg);

/* Destroy a model instance. Safe on NULL. */
void a320_destroy(A320Handle *handle);

/* Advance the model by dt seconds. state is read (INPUT block) and written
 * (OUTPUT block) in place. dt must be > 0 and <= 0.1. Fixed-step enforced
 * by the caller. Returns A320_OK on success. */
A320Status a320_step(A320Handle *handle, A320PhysicsState *state, double dt);

/* Hard-reset internal integrator state (engine spools, filters) from state.
 * Use when loading a saved flight or changing starting configuration. */
A320Status a320_reset(A320Handle *handle, const A320PhysicsState *state);

/* Set engine control (fuel on/off, starter, igniter) for engine index 0/1.
 * fuel_on/starter/igniter are 0 or 1. Engine thrust response is integrated
 * in a320_step. Returns A320_OK on success. */
A320Status a320_set_engine_control(A320Handle *handle, int32_t engine,
                                   int32_t fuel_on, int32_t starter,
                                   int32_t igniter);

#ifdef __cplusplus
}
#endif

#endif /* A320_FFI_H */
