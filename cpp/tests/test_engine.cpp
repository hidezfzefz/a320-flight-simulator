/*
 * Native tests for EngineModel (cpp/engines).
 *
 * Proves: the starter/fuel/igniter start sequence with its documented
 * light-off delay, the absence of a start without fuel, thrust production at
 * full throttle, fuel-cut shutdown, and reset semantics. Timings follow the
 * implementation constants in engine_model.cpp (light-off after 8 s).
 */
#include "a320_internal.hpp"
#include "test_support.hpp"

#include <cstdio>

using namespace a320;

static A320Config config() {
    A320Config cfg{};
    if (a320_config_default(&cfg) != A320_OK) {
        std::fprintf(stderr, "a320_config_default failed\n");
    }
    return cfg;
}

static void advance(EngineModel &e, double seconds, const EngineControl &ctl,
                    const A320Config &cfg) {
    const double dt = 0.01;
    const int steps = static_cast<int>(seconds / dt + 0.5);
    for (int i = 0; i < steps; ++i) e.update(dt, ctl, cfg, 1.225, 0.0, 0.0);
}

int main() {
    const A320Config cfg = config();

    // ---- Initial / reset state -------------------------------------------
    EngineModel e;
    e.reset();
    EngineSnapshot s = e.snapshot();
    CHECK(!s.running);
    CHECK_NEAR(s.n1, 0.0, 1e-9);
    CHECK_NEAR(s.thrust_n, 0.0, 1e-9);
    CHECK_NEAR(s.fuel_flow_kg_s, 0.0, 1e-9);

    // ---- Crank without fuel must never start -----------------------------
    EngineModel no_fuel;
    no_fuel.reset();
    EngineControl crank;
    crank.starter = true;
    crank.igniter = true;
    crank.fuel_on = false;
    advance(no_fuel, 12.0, crank, cfg);
    CHECK(!no_fuel.snapshot().running);
    CHECK_NEAR(no_fuel.snapshot().thrust_n, 0.0, 1e-9);

    // ---- Start sequence: crank, light-off, stable idle -------------------
    EngineControl start;
    start.starter = true;
    start.igniter = true;
    start.fuel_on = true;
    start.throttle = 0.0;

    advance(e, 2.0, start, cfg); // starter crank, not yet lighted
    s = e.snapshot();
    CHECK(!s.running);
    CHECK(s.n1 > 0.5 && s.n1 < 10.0); // starter drives N1, not combustion
    CHECK(s.n2 > s.n1);
    CHECK_NEAR(s.thrust_n, 0.0, 1e-9);
    CHECK(s.fuel_flow_kg_s > 0.0);    // fuel during crank

    advance(e, 12.0, start, cfg); // 14 s total: past 8 s light-off delay
    s = e.snapshot();
    CHECK(s.running);
    CHECK(s.n1 > 12.0);               // accelerating towards ground idle
    CHECK(s.n2 > s.n1);
    CHECK(s.egt_c > 100.0);           // hot after light-off

    // ---- Throttle up produces thrust and realistic instrument values -----
    EngineControl takeoff = start;
    takeoff.throttle = 1.0;
    advance(e, 10.0, takeoff, cfg);
    s = e.snapshot();
    CHECK(s.running);
    CHECK(s.n1 > 60.0);
    CHECK(s.thrust_n > 0.4 * cfg.thrust_max_per_engine_n);
    CHECK(s.thrust_n <= cfg.thrust_max_per_engine_n * 1.3);
    CHECK(s.fuel_flow_kg_s > 0.4);
    CHECK(s.egt_c > 500.0);
    CHECK(s.oil_pressure_psi > 40.0);
    CHECK(s.vibration > 0.0);
    CHECK_FINITE(s.thrust_n);

    // Less throttle at the same condition must give less thrust.
    EngineControl idle = takeoff;
    idle.throttle = 0.2;
    advance(e, 10.0, idle, cfg);
    CHECK(e.snapshot().running);
    CHECK(e.snapshot().thrust_n < s.thrust_n);

    // ---- Fuel cut shuts the engine down ----------------------------------
    EngineControl fuel_cut = idle;
    fuel_cut.fuel_on = false;
    fuel_cut.starter = false;
    fuel_cut.igniter = false;
    advance(e, 0.05, fuel_cut, cfg);
    CHECK(!e.snapshot().running);
    advance(e, 1.0, fuel_cut, cfg);
    CHECK_NEAR(e.snapshot().thrust_n, 0.0, 1e-9);

    // ---- reset semantics --------------------------------------------------
    e.reset();
    CHECK(!e.snapshot().running);
    CHECK_NEAR(e.snapshot().thrust_n, 0.0, 1e-9);

    // A reset at idle spool speeds seeds an already-running engine.
    EngineModel hot;
    hot.reset(80.0, 85.0);
    CHECK(hot.snapshot().running);

    return a320test::finish("engine");
}
