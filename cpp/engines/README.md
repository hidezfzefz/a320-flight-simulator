# Engines module — CFM56-5B class turbofan operational model

Owner: AGENT 06. Implements the **frozen** class `a320::EngineModel` and structs
`EngineControl` / `EngineSnapshot` declared in `cpp/include/a320_internal.hpp`.
No frozen header was modified. SI units, `double` precision, C++17.

Files owned by this module:

| File | Purpose |
|---|---|
| `src/engine_model.cpp` | spool dynamics, start/shutdown FSM, performance, instruments |
| `src/engine_debug.cpp` | failure-injection hook state (the only intentional global mutable state) |
| `include/engine_debug.hpp` | optional debug hook declaration (not part of the C ABI) |
| `tests/engine_model_test.cpp` | self-contained verification harness (31 checks) |
| `README.md` | this document |

`include/engine_model.hpp` and `include/engines.hpp` are pre-existing thin
wrappers over `a320_internal.hpp`; they are unchanged.

---

## 1. Model overview

Two independent spools (N1 fan / N2 core), a discrete start/shutdown state
machine, and quasi-static performance maps. Outputs are `n1`, `n2`, `egt_c`,
`fuel_flow_kg_s`, `thrust_n`, `oil_pressure_psi`, `vibration`, `running`.

The engine is a **schedule-based operational model**, not a thermodynamic
cycle deck: there is no station-by-station gas-path solution, no surge/stall
model, no compressor map, and no bleed/VBV scheduling. Thrust, EGT and fuel
flow are calibrated functions of N1 (and ambient density/Mach), while N1/N2
have first-order lag dynamics.

### State encoding (constrained by the frozen class)

The frozen `EngineModel` has a fixed set of private members, so all extra
state is encoded in them:

- `n1_`, `n2_` — spool percent RPM.
- `running_` — combustion is self-sustaining.
- `fuel_on_` — last commanded fuel state.
- `start_timer_` — phase-coded timer:
  - `> 0` : start in progress; `(0, 8 s)` = starter crank, `>= 8 s` = lit
    (the value then doubles as time-since-start for light-off transients).
  - `== 0` : no active start (steady running or shut down).
  - `< 0` : failed-start / injected-failure latch; magnitude = re-arm cooldown.
- `egt_`, `fuel_flow_`, `thrust_`, `oil_pressure_psi`, `vibration` — outputs.

No state is persisted between steps outside the object, except the documented
debug hook below.

---

## 2. Equations

Notation: `u = clamp(throttle, 0, 1)`, `σ = clamp(ρ / 1.225, 0.15, 1.15)`,
`M = clamp(mach, 0, 3)`, `x⁺` denotes saturation to the valid output range.

### Spool dynamics

First-order response, distinct time constants; `τ_base = engine_spool_time_s`
(config, default 1.2 s):

```
target_N1 = 20 + (88 - 20) · u^0.9          (running)
target_N2 = 60 + (90 - 60) · u^0.9          (running)
target    = (3%, 22%)                        (starter crank, pre light-off)
target    = (0%, 0%)                         (shut down / failed)

τ_N1 = 1.5·τ_base · (2.0 accel / 1.6 decel)  [running]
τ_N2 =      τ_base · (1.8 accel / 1.4 decel)  [running]
τ_N1 = 2.5 s, τ_N2 = 1.5 s                    [crank]
τ_N1 = 3.0 s, τ_N2 = 2.0 s                    [post light-off accel]
τ_N1 = 3.0·τ_base, τ_N2 = 1.6·τ_base          [wind-down]

x[k+1] = x[k] + (target - x[k]) · (1 - exp(-dt / τ))
```

N1 is deliberately slower than N2 (larger fan inertia). Acceleration and
deceleration use different constants. Spool speeds are clamped to `[0, 110] %`.

### Start / shutdown sequence

1. **Arm**: `starter && fuel_on && igniter` with no active start and not running
   ⇒ `start_timer_ = dt`.
2. **Crank**: for `start_timer_ < 8 s`, N2 is driven toward 22 % by the starter;
   N1 windmills at ~3 %; a small fuel flow is present.
3. **Light-off**: at `start_timer_ >= 8 s`, `running_ = true`; EGT and fuel flow
   receive decaying light-off excursions for the next ~9 / 10 s; spools
   accelerate toward idle over ~18 s.
4. **Failed start**: if any of starter / fuel / igniter is removed during crank
   (before light-off), `start_timer_` latches negative. The engine will not
   light until the starter is released for a 2 s re-arm cooldown, then all
   three controls are reapplied.
5. **Shutdown / flameout**: `fuel_on` going false while running, or an injected
   failure, sets `running_ = false`; spools wind down and EGT cools with a
   25 s thermal time constant toward ISA ambient at `altitude_m`.

### Thrust

```
f_N1    = clamp((N1 - 20) / (88 - 20), 0, 1)
frac    = 0.045 + (1 - 0.045) · f_N1^2.0          (N1 >= idle)
frac    = 0.045 · (N1/20)^3                       (N1 < idle)
Mfactor = clamp(1 + 0.15·M - 0.30·M², 0.6, 1.25)
thrust  = thrust_max_per_engine_n · frac · σ · Mfactor
```

At sea-level static, full throttle gives ≈ `thrust_max_per_engine_n`
(120 kN with the shipped default config); idle gives ≈ 5.4 kN. Reverse thrust
is not modelled.

### Fuel flow

```
ff = (0.08 + (0.75 - 0.08) · f_N1^1.3) · clamp(sqrt(σ), 0.4, 1.1)
     + 0.10·exp(-(t - 8)/5)   during the first 10 s after light-off
```

(kg/s per engine; ≈ 290 kg/h idle, ≈ 2700 kg/h takeoff at SL.)

### EGT, oil, vibration

```
EGT_target = 420 + (880 - 420) · f_N1^1.4        (+ light-off excursion)
EGT_target = ISA ambient (deg C)                  when shut down
τ_EGT      = 2.5 s rising, 5 s falling, 25 s cooling when shut down

oil_psi    = 46 + (57 - 46) · N2/90              running
           = 12 · N2/22                           during crank
           = 0                                    shut down

vibration  = 0.015 + 0.11 · (N2/100)^2.2          running
           = 0.005 · N2/100                       not running
```

Vibration is a **synthetic health indicator in arbitrary units**, not a
measured acceleration. Ambient temperature uses the tropospheric ISA lapse
(`T0_DEFAULT - LAPSE·altitude`, capped at 11 km) and is only the EGT cooling
target.

### Numerical safety / determinism

- `dt` outside `(0, 1]` or non-finite ⇒ no state change.
- All external inputs (`rho`, `mach`, `altitude_m`, throttle, config fields)
  are sanitised with `isfinite` + clamp before use; every output is bounded
  and finite on every path, including the default-constructed object.
- No RNG, no wall-clock reads, no cross-module calls, no `static local`
  caches. Identical inputs produce bit-identical outputs (verified).

---

## 3. Parameter provenance

Legend: **verified** = standard/physical constant or directly documented;
**estimated** = engineering estimate from openly published CFM56-5B / A320
performance ranges; **placeholder** = chosen for plausible simulation
behaviour without a source.

| Parameter | Value | Class | Note |
|---|---|---|---|
| ISA sea-level density `ρ₀` | 1.225 kg/m³ | verified | standard atmosphere |
| ISA `T₀`, lapse rate | 288.15 K, 0.0065 K/m | verified | from frozen header constants |
| Idle N1 / N2 | 20 % / 60 % | estimated | typical CFM56 ground idle |
| Takeoff N1 / N2 | 88 % / 90 % | estimated | SL static rating, below redline |
| Crank N2 | 22 % | estimated | starter cut-out region |
| Crank N1 | 3 % | placeholder | small windmilling assumption |
| Light-off delay | 8 s | estimated | time from fuel/ignition to light-off |
| Start accel to idle | 18 s | estimated | total start ≈ 26 s |
| Re-arm cooldown | 2 s | placeholder | anti-abort latch |
| Base spool time | 1.2 s (config) | estimated | from `a320_config_default()` |
| Spool factors (N1 slower, accel/decel split) | 1.5–2.0 | estimated | qualitative inertias |
| Idle thrust fraction | 4.5 % | estimated | ≈5 kN idle |
| Thrust exponent vs N1 | 2.0 | estimated | monotonic convex map |
| Mach thrust factor | `1 + 0.15M − 0.30M²` | placeholder | simple ram-recovery fit |
| Density thrust scaling | linear in `σ`, clamped | estimated | mass-flow scaling |
| Idle / takeoff fuel flow | 0.08 / 0.75 kg/s | estimated | ≈290 / 2700 kg/h |
| Crank fuel flow | 0.008 kg/s | placeholder | visual/cockpit indication |
| Idle / takeoff EGT | 420 / 880 °C | estimated | below ~950 °C redline |
| Light-off EGT excursion | +170 °C | estimated | transient shape |
| EGT time constants | 2.5 / 5 / 25 s | estimated | thermal lag |
| Oil pressure | 46 / 57 psi | estimated | idle / takeoff |
| Vibration coefficients | 0.015 / 0.11 | placeholder | synthetic units |
| `thrust_max_per_engine_n` | 120 kN | estimated | from `a320_config_default()` |

Per INTERFACES.md §9, none of the estimated values are presented as verified
type/test data. A companion `PROVENANCE.md` under `docs/data-sources/` is owned
by the dataset owner, not this module.

---

## 4. Engine failure injection hook

The frozen headers cannot be extended, so the hook is a **separate, optional
header** `cpp/engines/include/engine_debug.hpp`:

```cpp
void a320_engine_set_failure(int engine, bool failed);  // engine = 0 or 1
bool a320_engine_failure_active(int engine);            // internal query
```

`a320_engine_set_failure()` is implemented in `cpp/engines/src/engine_debug.cpp`
and writes atomics private to this module; `EngineModel::update()` reads them
on the next step. The failure is a **flameout latch**: the affected engine
immediately loses thrust/fuel, spools down, and cannot be restarted until the
hook is cleared **and** the start sequence is re-armed (starter released for
2 s, then starter + fuel + igniter reapplied). Out-of-range indices are ignored.

**Integration wiring (no frozen file changes):**

1. `rust/app` (or a C++ integration layer) declares the two functions with
   C linkage, e.g. in Rust:

   ```rust
   unsafe extern "C" {
       fn a320_engine_set_failure(engine: i32, failed: bool);
   }
   // call from an input/UI handler, never from the physics step:
   // unsafe { a320_engine_set_failure(1, true); }
   ```

   The symbols are emitted into the static `a320_physics` library by the
   existing CMake glob, so no build-file change is required.
2. Because `EngineModel::update()` receives no engine index, the module maps an
   instance to a slot on its first `reset()`/`update()` by registration order.
   The shipped `cpp/flight_dynamics/src/flight_model.cpp` calls
   `engines[0].reset()` before `engines[1].reset()` and updates 0 then 1, so
   `engine = 0/1` corresponds to the left/right engine as expected. **Any new
   integration must preserve that 0-before-1 order** for the hook to target the
   right engine.
3. Call the hook from the UI/input thread; the change takes effect at the next
   fixed step. Keep the flag clear for normal operation.

### Global mutable state (explicit disclosure)

- `g_engine_failed[2]` in `engine_debug.cpp` — `std::atomic<bool>`, the debug
  hook itself. This is the only state written from outside the engine objects.
- `g_registered[2]` / `g_registered_count` in `engine_model.cpp` — instance
  identity used solely to route the hook to the right engine. Written only
  once per instance on first `reset()`/`update()`; never written during
  steady-state stepping. Both are documented here as part of the debug hook.

No other global mutable state exists in this module.

---

## 5. Tests

A self-contained harness (`tests/engine_model_test.cpp`) exercises cold start,
crank, light-off, idle settle, throttle slam to takeoff, density derate,
shutdown/cooldown, early-fuel-removal failed start and re-arm, injected failure
and restart, bit-exact determinism, and non-finite input hardening. It is not
built by the workspace CMake (which globs `cpp/tests/`, owned by AGENT 19), so
run it directly:

```sh
g++ -std=c++17 -Wall -Wextra -Wpedantic \
    -I cpp/include -I cpp/engines/include \
    cpp/engines/src/engine_model.cpp \
    cpp/engines/src/engine_debug.cpp \
    cpp/engines/tests/engine_model_test.cpp \
    -o /tmp/a320_engine_model_test && /tmp/a320_engine_model_test
```

Result in this workspace: **31 / 31 checks pass** (clean `-Wall -Wextra
-Wpedantic` compile).

The workspace-level checks requested for this task were also run:
`cargo build --workspace` and `cargo test -p a320-ffi` (see final report).

---

## 6. Limitations

- Quasi-static schedules, **not** a thermodynamic gas-path model: no
  compressor/turbine maps, surge margin, variable bleed valves, or FADEC
  control laws.
- Fixed start timing (8 s to light-off, ~26 s to idle) independent of ambient
  temperature, altitude, battery/APU bleed availability or cross-bleed.
- No windmilling/in-flight relight envelope, no compressor stall, no surge,
  no overtemperature or oil-pressure warnings; EGT is not limit-protected by
  a FADEC model.
- No reverse thrust, no thrust reverser deployment, no propeller/other engine
  types, no engine anti-ice bleed extraction penalty.
- Mach correction is a simple polynomial placeholder; thrust at high Mach and
  altitude is indicative only.
- Density and Mach arrive from the caller (`rho`, `mach`, `altitude_m`); the
  module does not compute atmosphere itself and assumes consistent inputs.
- Oil pressure and vibration are synthetic indications, not failure diagnoses;
  vibration has no bearing/rotor-unbalance fault modes.
- Instance-to-slot mapping for the failure hook depends on 0-before-1
  reset/update order (see §4); this is an integration contract, not enforced
  by the frozen API. Only the first two `EngineModel` instances ever created
  in a process are registered (the normal single-`FlightModel` case); creating
  additional model instances later makes the hook target the wrong object.
  Do not use failure injection with multiple simultaneous flight-model
  instances.
- The config's generic `engine_spool_time_s` is reused as the N2 base time
  constant; no dedicated N1/N2 time constants exist in the frozen config.
