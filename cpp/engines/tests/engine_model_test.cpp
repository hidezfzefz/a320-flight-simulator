/*
 * Self-contained verification harness for the engines module.
 * Owner: AGENT 06 (Engine Simulation).
 *
 * This file lives under cpp/engines/tests/ and is deliberately NOT compiled
 * by cpp/CMakeLists.txt (which only globs the engines src directory and
 * cpp/tests directory, the latter owned by AGENT 19). Compile and run manually:
 *
 *   g++ -std=c++17 -Wall -Wextra -Wpedantic \
 *       -I cpp/include -I cpp/engines/include \
 *       cpp/engines/src/engine_model.cpp \
 *       cpp/engines/src/engine_debug.cpp \
 *       cpp/engines/tests/engine_model_test.cpp \
 *       -o /tmp/a320_engine_model_test && /tmp/a320_engine_model_test
 *
 * Uses one EngineModel instance for the stateful cases so the debug-hook slot
 * registration is deterministic (slot 0). See cpp/engines/README.md.
 */
#include "a320_internal.hpp"
#include "engine_debug.hpp"

#include <cmath>
#include <cstdio>
#include <string>

namespace {

int g_failures = 0;

void check(bool ok, const std::string &what) {
    if (!ok) {
        std::printf("FAIL: %s\n", what.c_str());
        ++g_failures;
    } else {
        std::printf("ok  : %s\n", what.c_str());
    }
}

A320Config cfg_default() {
    A320Config c{};
    c.thrust_max_per_engine_n = 120000.0;
    c.engine_spool_time_s = 1.2;
    return c;
}

a320::EngineControl ctl(double throttle, bool fuel, bool starter, bool igniter) {
    a320::EngineControl ec;
    ec.throttle = throttle;
    ec.fuel_on = fuel;
    ec.starter = starter;
    ec.igniter = igniter;
    return ec;
}

constexpr double kDt = 1.0 / 120.0;

void run(a320::EngineModel &m, double seconds, const a320::EngineControl &ec,
         const A320Config &c, double rho = 1.225, double mach = 0.0,
         double alt = 0.0) {
    const int steps = static_cast<int>(std::round(seconds / kDt));
    for (int i = 0; i < steps; ++i) m.update(kDt, ec, c, rho, mach, alt);
}

bool finite_snapshot(const a320::EngineSnapshot &s) {
    return std::isfinite(s.n1) && std::isfinite(s.n2) && std::isfinite(s.egt_c) &&
           std::isfinite(s.fuel_flow_kg_s) && std::isfinite(s.thrust_n) &&
           std::isfinite(s.oil_pressure_psi) && std::isfinite(s.vibration);
}

} // namespace

int main() {
    using namespace a320;
    A320Config cfg = cfg_default();
    a320_engine_set_failure(0, false);
    a320_engine_set_failure(1, false);

    EngineModel m;

    // 1. cold start state
    m.reset();
    EngineSnapshot s = m.snapshot();
    check(finite_snapshot(s), "default snapshot finite");
    check(!s.running && s.n1 == 0.0 && s.n2 == 0.0, "cold engine off");

    // 2. start sequence to idle
    const EngineControl starting = ctl(0.0, true, true, true);
    run(m, 3.0, starting, cfg);
    s = m.snapshot();
    check(!s.running, "not lit before light-off delay");
    check(s.n2 > 10.0 && s.n2 < 25.0, "N2 cranked by starter");
    run(m, 57.0, starting, cfg);
    s = m.snapshot();
    check(s.running, "engine self-sustaining after start");
    check(s.n1 > 18.0 && s.n1 < 23.0, "N1 settles near idle 20%");
    check(s.n2 > 55.0 && s.n2 < 65.0, "N2 settles near idle 60%");
    check(s.egt_c > 380.0 && s.egt_c < 480.0, "EGT near idle value");
    check(s.fuel_flow_kg_s > 0.05 && s.fuel_flow_kg_s < 0.12, "idle fuel flow");
    check(s.thrust_n > 4000.0 && s.thrust_n < 7000.0, "idle thrust ~5 kN");
    check(s.oil_pressure_psi > 40.0 && s.oil_pressure_psi < 55.0, "idle oil pressure");
    check(s.vibration > 0.0 && s.vibration < 0.2, "vibration in range");

    // 3. throttle slam to takeoff
    const EngineControl takeoff = ctl(1.0, true, false, false);
    run(m, 30.0, takeoff, cfg);
    s = m.snapshot();
    check(s.n1 > 86.0 && s.n1 < 90.0, "N1 near takeoff 88%");
    check(s.n2 > 88.0 && s.n2 < 92.0, "N2 near takeoff 90%");
    check(s.thrust_n > 118000.0 && s.thrust_n < 122000.0, "SL static thrust ~120 kN");
    check(s.egt_c > 850.0 && s.egt_c < 910.0, "takeoff EGT");
    check(s.fuel_flow_kg_s > 0.68 && s.fuel_flow_kg_s < 0.82, "takeoff fuel flow");

    // 3b. altitude derate (density ratio)
    run(m, 25.0, takeoff, cfg, 0.38, 0.0, 10000.0);
    s = m.snapshot();
    check(s.thrust_n > 30000.0 && s.thrust_n < 50000.0, "thrust derates with density");

    // 4. shutdown / cooldown
    const double egt_before = s.egt_c;
    const EngineControl fuel_off = ctl(0.0, false, false, false);
    run(m, 120.0, fuel_off, cfg);
    s = m.snapshot();
    check(!s.running && s.n1 < 1.0 && s.n2 < 1.0, "spools wind down after fuel cut");
    check(s.thrust_n == 0.0 && s.fuel_flow_kg_s == 0.0 && s.oil_pressure_psi == 0.0,
          "no thrust/fuel/oil when shut down");
    check(s.egt_c < egt_before && s.egt_c >= -70.0, "EGT cools toward ambient");
    check(finite_snapshot(s), "shutdown snapshot finite");

    // 5. failed start: remove fuel before light-off
    m.reset();
    const EngineControl crank_only = ctl(0.0, false, true, true);
    run(m, 3.0, starting, cfg);
    run(m, 60.0, crank_only, cfg);
    s = m.snapshot();
    check(!s.running, "early fuel removal => no light-off");
    check(s.n1 < 1.0 && s.n2 < 1.0, "failed start spools wind down");
    // release starter for re-arm cooldown, then retry
    run(m, 3.0, ctl(0.0, false, false, false), cfg);
    run(m, 60.0, starting, cfg);
    check(m.snapshot().running, "start succeeds after re-arm");

    // 6. failure injection hook (this instance is slot 0)
    m.reset();
    run(m, 60.0, starting, cfg);
    check(m.snapshot().running, "engine running before failure injection");
    a320_engine_set_failure(0, true);
    m.update(kDt, takeoff, cfg, 1.225, 0.0, 0.0);
    s = m.snapshot();
    check(!s.running && s.thrust_n == 0.0, "injected failure flames out engine");
    run(m, 30.0, takeoff, cfg);
    check(!m.snapshot().running, "failure remains latched while hook active");
    a320_engine_set_failure(0, false);
    run(m, 3.0, ctl(0.0, false, false, false), cfg);
    run(m, 60.0, starting, cfg);
    check(m.snapshot().running, "restart works after hook cleared + re-arm");

    // 7. determinism: two fresh model instances follow identical trajectories
    EngineModel a, b; // register as remaining slots (failure flags all false)
    a.reset(); b.reset();
    bool identical = true;
    for (int i = 0; i < 3000; ++i) {
        a.update(kDt, (i < 2000) ? starting : takeoff, cfg, 1.225, 0.1, 100.0);
        b.update(kDt, (i < 2000) ? starting : takeoff, cfg, 1.225, 0.1, 100.0);
        const auto sa = a.snapshot(), sb = b.snapshot();
        if (sa.n1 != sb.n1 || sa.n2 != sb.n2 || sa.egt_c != sb.egt_c ||
            sa.fuel_flow_kg_s != sb.fuel_flow_kg_s || sa.thrust_n != sb.thrust_n ||
            sa.oil_pressure_psi != sb.oil_pressure_psi ||
            sa.vibration != sb.vibration || sa.running != sb.running) {
            identical = false;
            break;
        }
    }
    check(identical, "identical inputs give bit-identical snapshots");

    // 8. hostile / non-finite inputs never poison outputs
    a.reset();
    A320Config bad_cfg = cfg_default();
    bad_cfg.engine_spool_time_s = std::nan("");
    bad_cfg.thrust_max_per_engine_n = std::nan("");
    a.update(kDt, ctl(std::nan(""), true, true, true), bad_cfg,
             std::nan(""), std::nan(""), std::nan(""));
    a.update(std::nan(""), starting, cfg, 1.225, 0.0, 0.0);
    a.update(0.0, starting, cfg, 1.225, 0.0, 0.0);
    a.update(-1.0, starting, cfg, 1.225, 0.0, 0.0);
    check(finite_snapshot(a.snapshot()), "non-finite inputs produce finite outputs");

    std::printf("\n%s (%d failure(s))\n", g_failures == 0 ? "ALL PASS" : "FAILED",
                g_failures);
    return g_failures == 0 ? 0 : 1;
}
