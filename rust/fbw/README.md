# `fbw` — Airbus-style fly-by-wire command path (AGENT 07)

Converts sidestick, rudder-pedal and pitch-trim commands into effective
elevator, aileron and rudder deflections, writes them into
`AircraftState::physics`, and exposes law/protection/rate telemetry.

## Public API

| Item | Purpose |
|---|---|
| `FlyByWire` (`Fbw`, `FbwSystem`) | Subsystem struct; `new()`, `Default` |
| `set_sidestick(pitch, roll)` | `[-1, 1]`; pitch `+1` = nose-up, roll `+1` = right wing down |
| `set_rudder(value)` | `[-1, 1]`; `+1` = nose right |
| `set_pitch_trim(value)` | `[-1, 1]`; `+1` = nose-up trim |
| `law()` | `ControlLaw::{Normal, Alternate, Direct}` |
| `protection_flags()` | `ProtectionFlags { load_factor, angle_of_attack, bank_angle }` |
| `demanded_rates()` | `DemandedRates` (p, q, r in rad/s; zero in Direct) |
| `surface_commands()` | Effective deflections in radians |
| `bank_angle_deg()` | Bank derived from the state quaternion (positive = right) |
| `reset()` | Centre inputs and reset all filters/surfaces |

Implements `sim_types::Subsystem` (`name() == "fbw"`) and `module_name()`.
Crate is `#![forbid(unsafe_code)]`, allocation-free in `update`, deterministic
(no RNG, no wall-clock, no global state).

## Command path (per fixed step)

1. **Law selection** from `state.electrical` / `state.hydraulic`:
   - Normal: AC bus available, at least 2 of 3 hydraulic systems ≥ 10 MPa.
   - Alternate: DC-only (battery) power, or exactly 1 hydraulic system.
   - Direct: no bus power, or no hydraulic pressure.
2. **Input filtering** — first-order, dt-aware filters on all pilot inputs.
3. **Rate demands** — normal law: pitch 15 °/s, roll 30 °/s at full stick;
   alternate law: 10 °/s and 15 °/s with a 0.7 gain scale; direct law: none.
4. **Protections** — smooth (C¹) fade-out of the relevant demand, never of the
   recovery command. Bank protection only opposes *increasing* bank.
5. **Surface conversion** — `elevator = Kq (q_dem − q)`, `aileron = −Kp(p_dem − p)`,
   `rudder = Kr(r_dem − r) − Kβ·beta`; the aileron sign is inverted to match the
   aerodynamic model (positive aileron produces a negative roll moment).
6. **Smoothing + rate limiting** — first-order lag then per-step slew limits;
   only `elevator_rad`, `aileron_rad`, `rudder_rad` are written.
7. Deflection limits: elevator ±25°, aileron ±20°, rudder ±30°. Slew limits:
   60 / 80 / 40 °/s. Pitch trim adds up to ±5° of elevator.

## Documented approximations — no Airbus proprietary data used

**All numbers and behaviours below are engineering estimates chosen for stable,
smooth simulation. They are NOT verified Airbus control-law values.**

1. **Control-law architecture.** The three-law structure (Normal / Alternate /
   Direct) and the general idea of rate-demand control with envelope
   protections are public-domain concepts. The internal gains, time constants,
   and the exact mapping from bus/hydraulic availability to law are invented.
2. **Law-selection thresholds.** 100 V AC, 20 V DC and 10 MPa hydraulic are
   plausible but arbitrary; the real A320 uses complex computer/voting logic
   (3 FCPCs, 2 FCCs, multiple power sources) which is not modelled.
3. **Load-factor protection.** The seed integrator reports an unsigned
   `g_load`, so a signed load factor is *estimated* as
   `n ≈ 1 − az_body / g`. The +2.5 g / −1.0 g limits fade in over 2.3–2.5 g and
   −0.8…−1.0 g. Real load-factor protection acts on normal acceleration with
   feed-forward and gust rejection; none of that is reproduced.
4. **Angle-of-attack protection.** Fixed 15° onset / 17° hard limit, applied
   only to nose-up demand. Real alpha protection uses speed-, configuration-
   and Mach-dependent thresholds, alpha-dot and a priority logic, and can
   override the sidestick to drive alpha to alpha-target regardless of input.
   Here the demand is merely faded out; pitch attitude is not actively driven.
5. **Bank-angle protection.** Smooth fade from 45° to a 67° hard limit, and
   only when the command would increase the existing bank. The 67° value is a
   widely published A320 normal-law feature; the fade and recovery logic are
   approximations. No high-speed/low-speed bank modifications are modelled.
6. **Rate demands.** Constant 15/30 °/s maxima, independent of speed, mass,
   CG and configuration. Real normal law scales roll rate with speed and
   modifies pitch response with load factor, speed and flight phase.
7. **Turn coordination.** A single feed-forward `g·tan(bank)/V`, clamped to
   ±0.3 rad/s, plus pedal input. Real turn coordination is a dedicated
   rudder servo law using sideslip and body-rate feedback.
8. **Surface conversion.** Simple proportional inner loops on body-rate error
   with a single sideslip damping term. Actual flight-control computers use
   multi-loop compensators, filter banks, gain scheduling and surface
   allocation across ailerons, spoilers and elevators. Spoiler surface
   commands are out of scope for this module.
9. **Mechanical/direct path.** "Direct law" here is a proportional electrical
   mapping through the same rate limiter, not a simulation of the A320's
   mechanical backup (trim wheel and rudder pedals only).
10. **No failure transients.** Law switches are instantaneous in the selector,
    but the filters and slew limiters prevent surface steps. Real systems
    have fault-detection delays, latches and ECAM annunciations (not modelled).
11. **Ground/low-speed behaviour.** No special ground law, rotation logic,
    flare mode or landing-approach mode is implemented.
12. **Autoflight override.** `autoflight` (AGENT 13) runs after `fbw` and may
    overwrite the surface commands; this module has no awareness of AP state.

## Tests

`cargo test -p fbw` — 12 tests (3 numerical helper unit tests + 9 integration
tests) covering normal-law response, bank-angle clamp at 67°, AoA protection,
law downgrade on power/hydraulic loss, direct-law proportionality,
deterministic replay, input clamping/invalid dt, and per-step rate limiting.
