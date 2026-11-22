/*
 * engine_debug.hpp -- OPTIONAL debug / integration hook for engine failures.
 *
 * Owner: AGENT 06 (Engine Simulation). This header is NOT part of the frozen
 * C ABI (cpp/include/a320_ffi.h) and NOT part of the frozen internal contract
 * (cpp/include/a320_internal.hpp). It exists because those headers cannot be
 * changed, yet the simulation needs a way to inject an engine failure.
 *
 * The effect of the hook is confined to the engines module: the flags live in
 * cpp/engines/src/engine_debug.cpp and are read only by EngineModel::update().
 * No frozen header is modified and no C ABI signature changes.
 *
 * Usage (C++ integration):
 *     #include "engine_debug.hpp"
 *     a320_engine_set_failure(0, true);   // flame out engine 0
 *     a320_engine_set_failure(0, false);  // clear; a normal start is required
 *
 * Integration contract: the two EngineModel instances owned by the flight
 * model must be created/reset in index order (engine 0 before engine 1), as
 * the shipped cpp/flight_dynamics/src/flight_model.cpp does. The module maps
 * an instance to a slot on its first reset()/update() using that order.
 *
 * Threading: the failure flags are std::atomic<bool> and may be written from
 * a UI thread; the change takes effect on the next engine update (fixed step).
 */
#ifndef A320_ENGINE_DEBUG_HPP
#define A320_ENGINE_DEBUG_HPP

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Set/clear the failure (flameout) latch for engine 0 or 1. Out-of-range
 * indices are ignored. Safe to call from any thread. */
void a320_engine_set_failure(int engine, bool failed);

/* Internal to a320_physics: query the failure latch for a slot. Declared here
 * so engine_model.cpp can read it without exposing new state in frozen
 * headers. Not a public API; may change without notice. */
bool a320_engine_failure_active(int engine);

#ifdef __cplusplus
}
#endif

#endif /* A320_ENGINE_DEBUG_HPP */
