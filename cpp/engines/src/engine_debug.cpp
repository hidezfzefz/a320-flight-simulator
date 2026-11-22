// Debug / integration hook state for engine failure injection.
// Owner: AGENT 06 (Engine Simulation). See cpp/engines/include/engine_debug.hpp
// and cpp/engines/README.md ("Engine failure injection hook").
#include "engine_debug.hpp"

#include <atomic>

namespace {
/* The ONLY intentional global mutable state in the engines module. It is the
 * debug hook: atomics so a UI thread can toggle a failure safely. */
std::atomic<bool> g_engine_failed[2]{false, false};
} // namespace

void a320_engine_set_failure(int engine, bool failed) {
    if (engine < 0 || engine > 1) return;
    g_engine_failed[engine].store(failed, std::memory_order_relaxed);
}

bool a320_engine_failure_active(int engine) {
    if (engine < 0 || engine > 1) return false;
    return g_engine_failed[engine].load(std::memory_order_relaxed);
}
