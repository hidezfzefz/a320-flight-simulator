# Aerodynamics module (AGENT 05)

Continuous, stateless, quasi-steady aerodynamic force and moment model for the
A320 simulator. Implements the frozen contract in `cpp/include/a320_internal.hpp`:

```cpp
AeroForces compute_aerodynamics(const AeroInput &in, const A320Config &cfg);
```

All inputs and outputs are SI, `double`. Body axes: **x forward, y right,
z down**; qbar = ½ρV². Lift is `-fz`, drag is `-fx`, side force is `+fy`;
moments are body-axis (`mx` roll, `my` pitch, `mz` yaw). `A320Config` is the
global C struct from the frozen `a320_ffi.h` — its geometry/aero fields are
already labelled *estimates* by the principal architect.

**This is not certified or verified A320 data.** Every coefficient below is an
engineering estimate. See "Coefficient provenance" and "Limitations".

---

## Model equations

### 0. Sanitisation and non-dimensionalisation

Every input is checked with `isfinite` and clamped before use. Geometry floors:
`S ∈ [1, 1e5] m²`, `b ∈ [1, 1e4] m`, `c̄ ∈ [0.1, 1e3] m`, `AR = b²/S ∈ [1, 20]`.
Control inputs are clamped to plausible ranges (elevator/aileron/rudder ±30°,
spoiler/gear/flap/slat fractions to 0…1). Reference speed for rate terms:

```
V_ref = max( EAS_from_integrator, sqrt(2·qbar/1.225), 1.0 m/s )
p̂ = p·b /(2 V_ref)      q̂ = q·c̄/(2 V_ref)      r̂ = r·b/(2 V_ref)
```

with rate estimates clamped to ±5. The `1.0 m/s` floor makes all divisions safe
at zero speed. `qS = qbar·S`.

### 1. Configuration and ground effect

```
fl = clamp( flap_rad / 40° , 0, 1 )       sl = clamp( slat_rad / 25° , 0, 1 )
ge = exp( -h_AGL / (0.25·b) )             h_AGL = max(0, ground_effect_height_m)
```

`ge → 1` at contact and fades over roughly one wingspan. This is a heuristic
fade, not a fitted height-dependent flow solution.

### 2. Lift

```
CLmax = [ CLmax_clean + fl·(CLmax_landing − CLmax_clean) + 0.15·sl ] · (1 + 0.05·ge)
β_PG  = sqrt( max(1 − M², 0.04) )                 (Prandtl–Glauert, floored near M=1)
CLα   = clamp( cl_alpha·(1 − 0.10·fl) / β_PG , 0.5, 12 )
CLlin = [ CLα·(α − α_L0) + 0.85·fl + 0.20·sl + 0.35·δe − 0.30·δsp ] · (1 + 0.12·ge)
α_L0  = −2°   (zero-lift angle-of-attack estimate)
```

Smooth stall envelope (C¹ continuous; identity inside the limits, smooth
monotone roll-off outside):

```
CL = CLlin                                    if −0.8·CLmax ≤ CLlin ≤ CLmax
CL = x·exp(−½[(x/limit)² − 1]), x = CLlin     otherwise (limit = CLmax or −0.8·CLmax)
```

The derivative of the roll-off branch is zero exactly at the limit, so the lift
curve peaks smoothly at `CLmax` instead of kinking. `AeroForces::cl_max` reports
the current (configuration + ground-effect) value; `A320Config::stall_alpha_deg`
is **not** used by the envelope — the peak is determined by `CLmax / CLα`.

### 3. Drag

Always strictly positive (`CD ≥ 0.001`):

```
AR  = b²/S          e = clamp(oswald_efficiency, 0.2, 1.0)
k_i = 1/(π e AR)
Mcrit = 0.72 − 0.05·fl − 0.02·sl
CD  = CD0
    + k_i·CL²·(1 − 0.35·ge)          induced, reduced in ground effect
    + 0.055·gear                     landing gear
    + 0.040·fl + 0.006·sl            high-lift device parasite drag
    + 0.060·δsp                      speedbrakes / spoilers
    + 0.15·max(0, M − Mcrit)²        transonic wave-drag rise (smooth at Mcrit)
    + 0.30·max(0, |CLlin| − CLmax)²  stall drag
```

`CD0 = clamp(cfg.cd0, 0.005, 0.2)`. The `max(0,x)²` terms are C¹ continuous at
zero. Induced drag uses the post-stall `CL`, with explicit stall drag added
separately.

### 4. Side force

```
CY = clamp( −1.0·sin β − 0.35·δr , −3, 3 )
```

Sine keeps `CY` bounded for any finite `β`. The rudder term is **negative** by
principal-architect arbitration (see "Control-sign conventions"): in this body
frame a nose-right rudder command produces a fin force toward `−y`.

### 5. Moments

Nondimensional coefficients, then dimensionalised with `qS·b` (roll) and
`qS·c̄` (pitch/yaw):

```
Cm = −0.15·(α − α_L0) + 0.90·δe − 0.08·fl − 0.04·ge − 12.0·q̂
Cl = −0.10·sin β − 0.08·δa − 0.40·p̂          (dihedral, aileron, roll damping)
Cn = +0.12·sin β + 0.45·δr − 0.80·r̂          (weathervane, rudder, yaw damping)

mx = qS·b·Cl      my = qS·c̄·Cm      mz = qS·c̄·Cn
```

`Cmα < 0` gives positive static pitch stability; all three rate derivatives are
negative (stabilising). The seed's positive pitch-damping sign was a bug and was
corrected. The `−0.04·ge` term is a crude downwash/tail ground-effect shift.

### 6. Forces

```
fx = −qS·CD        fy = qS·CY        fz = −qS·CL
```

Before returning, every field is passed through an `isfinite` guard: a NaN or
∞ anywhere in the inputs (including the config) results in finite outputs.

### Control-sign conventions

| Input | Effect |
|---|---|
| `elevator_rad > 0` | `+my` (nose up) |
| `aileron_rad > 0` | `−mx` (roll-left command — seed convention) |
| `rudder_rad > 0` | **`−cy` and `+mz`** — nose-right yaw, fin force toward `−y` |
| `beta_rad > 0` (relative wind from the right) | `−cy`, `+mz` (weathervane), `−mx` (dihedral) |

**Rudder arbitration (principal architect, binding for AGENT 07 / FBW):** in our
body frame (x forward, y right, z down; positive rotation about +z takes +x
toward +y), positive `rudder_rad` must produce a **positive `mz`** (nose right).
The corresponding aerodynamic force on the vertical fin acts toward `−y`, so
the side-force contribution is **negative**: `CY ⊃ −0.35·δr` and `Cn ⊃ +0.45·δr`.
The seed placeholder had the inconsistent pairing `+cy` with `+mz`; that has
been corrected. FBW must map a nose-right pedal/rudder command to positive
`rudder_rad`.

Elevator and aileron directions are inherited from the seed so modules written
against it do not invert their response. These are **conventions, not verified
A320 FBW laws**.

### Dihedral effect / `CL_BETA` sign (integration investigation, 2026-11-22)

`CL_BETA` is **negative** (`−0.10`) and must stay negative. The reasoning:

1. `beta = atan2(v_body, u_body)`. `beta > 0` means the aircraft's velocity
   vector points to the **right** of the nose. By the Galilean transform
   `v_air/aircraft = v_aircraft/air − v_wind/ground`, the relative wind then
   arrives from the **front-right**, not the front-left. (A 270° meteorological
   wind with a northerly heading gives `beta ≈ −90°`, i.e. wind from the left;
   this was confirmed with a C-ABI probe.)
2. With dihedral, the upwind (right) panel sees a higher local AoA: its lift
   normal is `n_R = (0, −sinΓ, −cosΓ)` and `W_rel · n_R = +v·sinΓ > 0` for
   positive `v`. The right wing lifts more and **rises**, rolling the aircraft
   **left**. With `+mx = right wing down`, that is a **negative** `mx`.
   Equivalently this is the textbook `C_lβ < 0` for a dihedral wing (alongside
   `C_nβ > 0` for the weathervane already in this model). The negative sign is
   *stabilising*: a right bank produces right sideslip, which rolls the aircraft
   back to level.

**Integration finding:** in the fully integrated 8 kt crosswind takeoff, bank
diverges 0° → −20° → −80° → −126°. This is **not** caused by `CL_BETA`. A
controlled experiment flipping `CL_BETA` to `+0.10` and re-running the same
scenario did **not** fix it: it merely reversed the initial roll direction
(+1° → +11°) before diverging again (−15° → −54° → −41°). The actual mechanism
is that `ground.cpp` applies **no roll restraint from the landing gear**, so a
steady aerodynamic rolling moment integrates into an unrestricted roll rate
(roll damping limits `p`, not `phi`). The proper fix belongs in AGENT 08's
ground-contact module (gear roll moment / roll-angle constraint on ground),
not in the aerodynamic derivatives. No change was made to `CL_BETA`.

---

## Coefficient provenance and confidence tiers

No A320 wind-tunnel data, CFD solution, flight-test envelope or qualified
aerodynamic database was available to this agent. No such data is claimed.

| Tier | What | Confidence | Basis |
|---|---|---|---|
| **A — standard relations** | `qS` non-dimensionalisation; induced drag `1/(πeAR)`; Prandtl–Glauert lift-slope correction; drag-polar form `CD0 + kCL²` | High in *form*, not in constants | Textbook aerodynamics (e.g. Anderson, *Fundamentals of Aerodynamics*, subsonic lift/drag and compressibility corrections). The numerical constants plugged into these forms are still estimates. |
| **B — plausible engineering form** | exponential stall roll-off; ground-effect exponential; quadratic transonic drag rise; linear control and damping derivative structure; dihedral/weathervane signs | Moderate | Common flight-dynamics modelling practice; chosen for continuity, stability and plausible transport behaviour, **not** fitted to A320 data. |
| **C — numeric magnitudes (all of them)** | `FLAP_MAX_RAD`, `SLAT_MAX_RAD`, `α_L0`, `0.15/0.85/0.20` flap/slat lift increments, `0.35` elevator lift, `0.30` spoiler lift loss, `0.055/0.040/0.006/0.060` drag increments, `0.72` Mcrit, `0.15` wave-drag factor, `0.30` stall-drag factor, all side-force/moment derivatives, ground-effect gains, control-angle guards | **Low — estimates** | Ordered-of-magnitude choices for a ~78 t, 122.6 m² swept-wing transport. Tune against real data if it becomes available. |
| **D — not modelled** | verified A320 coefficients, buffet boundaries, CG/mac shifts, Reynolds effects, icing | None | Out of scope / no data. |

Geometry values (`wing_area_m2`, `wing_span_m`, `mac_m`, `cd0`,
`oswald_efficiency`, `cl_alpha`, `cl_max_clean`, `cl_max_landing`,
`stall_alpha_deg`) come from the frozen `A320Config` defaults, which the header
itself marks as estimates; they are runtime-overridable by AGENT 01.

---

## Testing

`cpp/aerodynamics/tests/aero_selftest.cpp` is a standalone test (not built into
the static library). Build and run:

```bash
cd /home/user/a320-flight-simulator
g++ -std=c++17 -Wall -Wextra -Wpedantic \
    -I cpp/include -I cpp/aerodynamics/include \
    cpp/aerodynamics/src/aerodynamics.cpp \
    cpp/aerodynamics/tests/aero_selftest.cpp -o /tmp/aero_selftest
/tmp/aero_selftest
```

Coverage: zero-input behaviour; NaN/∞ poisoning of every input and config field;
pre-stall monotonicity, smooth CL peak and monotone post-stall roll-off; 0.05°
alpha-sweep continuity; flap/slat CLmax and CL increments; spoiler drag/lift;
gear drag; positive drag polar; transonic drag rise; ground-effect lift/drag and
monotone fade; side-force, control and damping moment signs; qbar scaling and
force/coefficient axis conventions.

`cargo build --workspace` and `cargo test -p a320-ffi` are also run by this
agent to confirm the module compiles and links through the frozen C ABI.

---

## Explicit limitations

1. **No empirical data.** No wind-tunnel, CFD or flight-test data; nothing here
   is validated against a real A320. All numbers are engineering estimates.
2. **No icing, contamination or Reynolds-number effects.** CLmax is a constant
   for a given configuration; no leading-edge roughness or heavy-rain penalty.
3. **Compressibility is intentionally crude.** Prandtl–Glauert applies only to
   the lift-curve slope and is floored near M = 1; wave drag is a simple
   quadratic above an estimated Mcrit. No Mach tuck, no shock-induced separation,
   no buffet onset, no transonic CLmax drop beyond the drag-rise proxy.
4. **Quasi-steady only.** No unsteady terms (`α̇`/`q̇` history, Wagner/Küssner),
   no gust-penetration model, no hinge-moment/aeroelastic effects. Turbulence
   enters only through the integrator's relative-wind computation.
5. **Stall is simple and symmetric.** Static, symmetric CL envelope; no spin,
   departure, asymmetric stall, tailplane stall or deep-stall behaviour.
6. **Ground effect is heuristic.** An exponential in `h/b` adjusts CL, CLmax,
   induced drag and a pitch term; no proper image-system or tail-downwash model,
   and no runway-height/terrain interaction beyond the AGL input.
7. **Control-surface modelling is first-order.** Flaps/slats/spoilers are
   uniform whole-wing increments; no spanwise lift distribution, no flap
   hinge/deflection-rate effects, no differential spoiler/aileron blending,
   no adverse yaw from ailerons.
8. **Propulsion/airframe interactions absent.** No thrust-induced lift, no
   asymmetric thrust moments, no intake/pylon interference.
9. **Reference speed is approximate.** Rate damping uses the EAS supplied by
   the integrator (with a qbar-derived fallback), not a full body-axis velocity
   magnitude; damping at high alpha or in strong crosswind is approximate.
10. **`A320Config::stall_alpha_deg` is informational only — unused by design.**
    Per principal-architect arbitration the frozen header is **not** to be
    changed. The actual CL peak is determined by the configuration `CLmax` and
    the effective `CLα` (roughly `α_peak ≈ CLmax/CLα + α_L0`), so it moves with
    Mach and with flap/slat/ground-effect state. The config field is advisory
    metadata for instruments/documentation; this module deliberately ignores
    it and no downstream code should treat it as the enforced stall angle.
11. **Stateless.** No hysteresis or configuration-transition dynamics; a
    commanded flap/spoiler setting takes effect instantly.

Suggested next step when data is available: replace Tier B/C constants with
identified derivatives from a validated A320 aerodynamic database and add a
per-coefficient provenance entry in `docs/data-sources/`.
