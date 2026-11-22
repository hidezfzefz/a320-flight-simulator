# `cpp/flight_dynamics` — 6-DOF integrator and C ABI

**Owner:** AGENT 04. **Frozen contracts (never edited here):**
`cpp/include/a320_ffi.h`, `cpp/include/a320_internal.hpp`, ABI version 1.

This module owns the `extern "C"` entry points declared in `a320_ffi.h`, the
shared quaternion helpers declared in `a320_internal.hpp`, the default A320
configuration, all finite-value guards, and the rigid-body state propagation.
Forces/moments come from `compute_aerodynamics()` (AGENT 05), engine state from
`EngineModel` (AGENT 06), and gear contact from `apply_ground_contact()`
(AGENT 08). Units are SI, `double` precision, NED frame x=North/y=East/z=Down,
body frame x=forward/y=right/z=down; the quaternion `(w,x,y,z)` rotates **body
vectors into NED**.

## Files

| File | Contents |
|---|---|
| `src/flight_model.cpp` | quaternion helpers, config defaults, finite guards, `Impl`, all `extern "C"` functions, single-step 6-DOF dynamics |
| `include/flight_dynamics.hpp` | module header (declarations remain in the frozen `a320_internal.hpp`) |
| `README.md` | this file |

No global mutable state exists: every piece of mutable per-aircraft state
(config, two engine models, engine command flags, initialization flag) lives in
the opaque `Impl` behind `A320Handle`. All functions are deterministic and
allocation-free after `a320_create` (no exceptions, no RNG, no clock reads).

## Integration method: semi-implicit (symplectic) Euler

Per step of size `dt` (nominal `dt = 1/120 s`):

1. sanitize all Rust-owned inputs;
2. `apply_ground_contact()` — authoritative gear geometry, sets `contact` and
   `on_ground`, applies tyre/brake constraint (`on_ground := (contact != 0)`);
3. air data from `V_rel = V_ned - W_ned` (steady wind **+ gusts/turbulence**);
4. engine model update (spool N1/N2, thrust, instruments) — one call per step;
5. `compute_aerodynamics()` — one call per step;
6. Euler's rotational equations → advance `(p,q,r)`;
7. translational EOM with the **new** rates in the transport term → advance
   body velocity `V_b`;
8. exact exponential-map quaternion update with the new rates;
9. rotate `V_b` back to NED, integrate position;
10. derive telemetry, final finite guard over the whole transfer struct.

Updating the generalized velocities before the configuration is the
Euler–Cromer / semi-implicit (symplectic) form. It is first-order accurate
globally, needs exactly **one** evaluation of each submodule per step, and is
the standard cheap integrator for real-time rigid-body flight dynamics.

### Why not RK4 here

The engine model and the ground-contact routine are **stateful** (spool timers,
starter timer, contact geometry). Classical RK4 would require four evaluations
of those stateful modules per step or a substantial refactor of modules owned
by other agents; naive re-evaluation double-integrates their internal state and
breaks determinism. At 120 Hz the O(dt) discretization error (≈0.8 % of a 1 s
transient) is far below the uncertainty of the aerodynamic estimates, so the
extra RK4 evaluations buy no fidelity that the data supports. Attitude itself
is integrated with the **exact** exponential map for piecewise-constant rates,
so the dominant first-order error is confined to translational/acceleration
terms. The design keeps one-force-per-step reproducibility and makes the
finite-output guard a single, auditable point.

### Stability at dt = 1/120 s

Let `h = 1/120 ≈ 8.33e-3 s`. Relevant rigid-body time scales of a transport
aircraft: short period `ω_n ≈ 1.5–3 rad/s` (period ≈ 2–4 s), Dutch roll
`ω_n ≈ 0.5–1 rad/s`, roll subsidence `τ ≈ 0.3–1 s`, engine spool `τ ≈ 1.2 s`.

* Symplectic Euler applied to an undamped linear oscillator is neutrally stable
  for `h·ω_n < 2` (energy preserved in a modified Hamiltonian); here
  `h·ω_n ≈ 0.025` for the fastest (≈3 rad/s) mode — roughly an **80× margin**.
* Explicit damping/relaxation terms (aero damping derivatives, ground braking,
  command filters) are stable when `h/τ ≪ 1`; here `h/τ ≈ 0.008` (spool) to
  `0.028` (fast roll mode).
* The engine model uses an exact exponential relaxation `1 - exp(-dt/tau)`,
  unconditionally stable for `dt > 0`.
* The quaternion update uses the exact exponential map and renormalizes, so
  attitude cannot drift or lose unit norm.
* `dt` is validated to `(0, 0.1]`; at the maximum allowed 0.1 s the short-period
  product `h·ω_n ≈ 0.3` is still well inside the stability domain.

Safety clamps (applied to *inputs and outputs*, not part of the model) bound
position to ±1e7 m, speed to 400 m/s, angular rates to 5 rad/s, acceleration to
100 m/s², and forces/moments to 1e7 N / 1e8 N·m. These are far outside the A320
envelope and exist only to make corrupt or adversarial input deterministic.

## Equations and conventions

Body axes are principal axes; `R = R(q)`. Gravity is rotated into body axes:
`g_b = R^T (0,0,g0)`. Thrust from both engines acts along body `+x`.

* Translational EOM (inertial body velocity `V_b = R^T V_ned`):
  `dV_b/dt = (F_aero + F_thrust + m g_b)/m − ω × V_b`.
  The transport/Coriolis term uses the **inertial** velocity `V_b`; the seed
  used the air-relative velocity and the **wrong sign** for this term — both
  fixed. Components: `(q w − r v, r u − p q_u, p v − q u)` (with `q_u` denoting
  body pitch rate to avoid clash with quaternion `q`).
* Rotational EOM (Euler equations, product of inertia neglected):
  `p_dot = (L + (Iyy−Izz) q r)/Ixx`,
  `q_dot = (M + (Izz−Ixx) r p)/Iyy`,
  `r_dot = (N + (Ixx−Iyy) p q)/Izz`.
  Mass and diagonal inertia are taken from the transfer state each step
  (`mass_kg`, `inertia[3]`); the config is only a fallback for invalid inputs.
* Attitude: `q(k+1) = normalize(q(k) ⊗ exp(½[0, ω dt]))`.
* Position: `p_ned(k+1) = p_ned(k) + V_ned(k+1) dt` (symplectic choice).

### Wind / gust conversion (the seed bug)

Aerodynamics needs air-relative velocity; the propagated state is inertial.
The two body-frame velocities are kept strictly separate:

```
V_rel_ned = V_ned − wind_ned − turbulence_ned   // air-relative, NED
Va_b      = R^T V_rel_ned    // ONLY air data + AeroInput.uvw
V_b       = R^T V_ned        // propagated state + Coriolis term
V_ned_new = R(q_new) V_b_new // NO wind added back
```

Wind enters **once**, through `Va_b` → α, β, qbar, TAS/EAS/Mach and the
aerodynamic forces. It is deliberately *not* re-added to the integrated
inertial velocity (the seed did this, which is only valid under a constant,
non-rotating wind approximation and conflicts with the transport term). The
seed also rebuilt body velocity after ground contact as `R^T V_ned` **without**
subtracting wind and fed it to aerodynamics; that inconsistency is removed.
`A320PhysicsState::uvw` is written as `V_b` (inertial velocity in body axes),
matching the ground-contact module's convention.

Air data: `TAS = |Va_b|`, `EAS = TAS·√(ρ/1.225)`, `Mach = TAS/a`,
`α = atan2(w_a, |u_a|)`, `β = atan2(v_a, |u_a|)`, `qbar = ½ρ·TAS²`.
The `|u_a|` denominator preserves α/β continuity in reverse-flight transients.
### NED ground-height sign convention (confirmed)

NED `z` is **positive down**. Therefore `ground_elevation_m` is a height
**above** the datum (positive up) per the frozen header, and:

```
ground surface   : z_ned = −ground_elevation_m
CG at rest (gear) : z_ned = −(ground_elevation_m + gear_height_m)
altitude AGL      : −z_ned − ground_elevation_m   (> 0 above the surface)
```

This module already uses that convention throughout: altitude passed to the
engine model is `−position_ned[2]`, and ground-effect height sent to
aerodynamics is `clamp(−z_ned − ground_elevation_m, 0, 100)`. At zero terrain
elevation the parked CG rests at `z_ned = −gear_height_m` (i.e. **negative**,
not `+gear_height_m` as the seed's ground helper implied). No sign flip is
applied to `position_ned[2]` inside the integrator; the integrator simply
propagates the authoritative contact constraint supplied by the ground module.

## Default configuration (`a320_config_default`)

All values remain the seeded **engineering estimates** for an A320-200 /
CFM56-5B (empty 42 100 kg, MTOW 77 000 kg, S = 122.6 m², b = 34.1 m,
MAC = 4.19 m, Ixx/Iyy/Izz ≈ 1.4/3.1/4.1 × 10⁶ kg·m², static thrust ≈ 120 kN
per engine, spool τ ≈ 1.2 s, CD0 ≈ 0.022, e ≈ 0.80, CLα ≈ 4.9 /rad,
CLmax ≈ 1.35 clean / 2.10 landing, stall ≈ 15°). They are **not verified
performance data**; see `docs/data-sources/PERFORMANCE.md` (provenance owned by
AGENT 01). Two geometry values are **verified public figures** sourced from
`data/aircraft/a320/aircraft.json`: `wheelbase_m = 12.64` (published 12.64 m;
the seed's 12.6 was a rounding) and `track_m = 7.59` (published 7.59 m; the
seed's 4.7 was incorrect). `gear_height_m = 2.45` remains a model-internal
placeholder, not a measured dimension. Caller-supplied configurations are
range-checked; invalid entries silently fall back to these values.

## Modelled vs. approximated

**Modelled:** full 6-DOF rigid-body translation and rotation about the CG with
state-dependent mass and diagonal inertia; gravity in body axes; thrust along
body +x; aerodynamic force/moment from the (separate) aero module using proper
air-relative velocity including steady wind and gusts; transport (Coriolis)
and gyroscopic coupling; quaternion attitude with exact exponential update;
engine spool state and command flags; gear-contact constraint delegated to the
ground module; authoritative `on_ground` from `contact`; NaN/Inf containment.

**Approximated / out of scope (do not claim verified fidelity):**

* Flat, constant gravitational field; no Earth rotation, Coriolis due to Earth,
  curvature, or geodetic navigation coupling. NED is treated as inertial.
* Inertia tensor is diagonal from `inertia[3]`; the `ixz` product of inertia in
  `A320Config` cannot be represented in the transfer state and is neglected
  (small for a near-symmetric airframe).
* No aeroelasticity, propulsive gyroscopics, thrust misalignment, fuel slosh,
  or control-surface actuator dynamics inside this module.
* Aerodynamic fidelity, including stall/ground effect, is entirely the aero
  module's responsibility; these estimates are not validated against flight
  test data.
* Ground reaction, braking, steering and gear dynamics are the ground module's
  responsibility; this module preserves that module's `accel_body`/`g_load`
  while in contact and applies its velocity constraint before integrating.
  In flight, `g_load` is `|F_non-gravitational| / (m·g0)`.
* Clamps are numerical safety rails, not an aerodynamic envelope model.

## Validation performed

See the final hand-off message to AGENT 01 for the exact commands, C++/Rust
test results, and known limitations observed at integration time.

## Interface clarification for AGENT 01 (no header edits made)

1. `A320PhysicsState::uvw` is treated here as **inertial (ground-relative)
   body velocity**, consistent with the ground-contact module. Air-relative
   body velocity is internal. If instruments require air-relative components,
   expose a new field in an ABI version bump rather than reusing `uvw`.
2. NED ground-height sign: **resolved in this module** — CG at rest is at
   `z_ned = −(ground_elevation_m + gear_height_m)`, never `+gear_height_m`.
   The seed's ground-contact helper used the opposite sign; AGENT 08 owns
   `cpp/ground_physics` and has been notified separately to correct it. Until
   that fix lands, integrator telemetry (altitude, ground-effect height) is
   correct but the contact decision itself inherits the ground module's sign.
