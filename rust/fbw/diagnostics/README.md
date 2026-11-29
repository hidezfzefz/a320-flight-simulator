# FBW lateral-directional diagnostics (DIAGNOSTIC TOOLKIT — not a control law)

**Owner:** TEAM C / ROLE 2 (manual-flight validation and roll/yaw instability diagnosis).
**Status:** diagnostic analysis helpers and small-input probes only. This module does
**not** change, wrap, or override any FBW control law, and it is not part of the
simulated aircraft. It must never be presented as an implemented aircraft system.

## What is here

`mod.rs` contains deterministic, dependency-free (beyond `sim-types`) re-derivations
of the lateral-directional model pieces that the integrated loop couples together:

| Section | Mirrors | Purpose |
|---|---|---|
| `AeroLateral` | `cpp/aerodynamics/src/aerodynamics.cpp` | roll/yaw/side-force derivatives (CL_BETA, CN_BETA, CL_P, CN_R, control derivatives) |
| `fbw_aileron_command`, `fbw_rudder_command` | `rust/fbw/src/fbw.rs::surface_targets` | rate-to-surface allocation and the sideslip feedback term |
| `yaw_beta_stiffness`, `LateralMode` | linearisation of the above | sign/stability audit of the coupled (r, beta) mode |
| `surface_step` | `rust/fbw/src/limits.rs` | actuator first-order lag + slew-limit response |
| `wrap_heading_deg_shipped/correct` | `rust/navigation/src/subsystem.rs` | unit-convention audit (radians wrapped as degrees) |
| `body_from_ned`, `bank_angle_rad` | `cpp/flight_dynamics/src/flight_model.cpp`, `rust/fbw/src/limits.rs` | body-vs-world transform and sign convention audit |

## Fidelity and approximations

- All aerodynamic constants are **engineering estimates copied from the shipped
  C++ model** so the audit describes *this* simulator, not a real A320. They are
  not verified aircraft data.
- The linearised two-state `(r, beta)` model uses `beta_dot ≈ Fy/(m V) − r`.
  It is a stability *audit*, not a replacement for the 6-DOF integrator; the
  full-range growth is confirmed by the integration tests in
  `rust/app/tests/manual_flight_diag.rs` and by `docs/development/ROLL_YAW_DIAGNOSIS.md`.
- No gain is tuned here. The module only reports signs and stability margins.

## Wiring / test bridge

`cargo test -p fbw` discovers the tests through
`rust/fbw/tests/diagnostics_tests.rs`, which includes this module with
`#[path = "../diagnostics/mod.rs"]`. If the principal prefers, this bridge can be
replaced by `pub mod diagnostics;` in `rust/fbw/src/lib.rs` and a unit-test target;
no other change is needed.

## APPR / LOC / G-S audit (added for the C2 approach path)

`approach_audit.rs` (included from `mod.rs`) is a second **diagnostic-only**
section:

| Item | Purpose |
|---|---|
| `FmaSnapshot`, `audit_approach_sequence` | Validates recorded `ApState` mode codes against the explicit `APPR armed → LOC active → G/S active` path; later FLARE is allowed. It reads telemetry only and never drives modes. |
| `ap_course_correction_stick` | Mirrored autoflight LOC gain + disclosed AP→FBW stick adapter, to check that a course correction is signed, bounded and finite. |
| `ap_course_stick_reaches_the_surfaces_with_the_documented_sign` | Test-only probe through the real `fbw::FlyByWire` setter/update path: a right-turn demand yields negative aileron, which produces a positive right-wing-down roll moment in the shipped aero derivative model. FBW writes only the three surfaces it owns; no physics state is written by the test. |
| `FcuLatchSnapshot`, `audit_fcu_mode_latches` | Telemetry-only audit of the **mode-latch contract**: a held/raised HDG latch must not replace captured LOC, and an ALT latch must not replace captured G/S/FLARE. Strict (no explicit release is visible in telemetry). The owned contract itself is `rust/autoflight/src/latch.rs`. |

The mode codes are simulator-defined copies of `autoflight`'s stable `u8`
codes (no new dependency between the crates). The approach capture surrogate
itself lives in `rust/autoflight/src/approach.rs`; this module only audits its
annunciations and FBW hand-off. It is **not** an approach control law and makes
no claim about ILS or certified FMA behaviour.

## Finding (evidence, not a guess)

The shipped FBW yaw allocation is
`rudder = gain * (K_YAW_RATE*(r_dem − r) − K_BETA*beta)`. With the C++ convention
`CN_BETA > 0` (weathervane) and `CN_RUDDER > 0` (positive rudder → nose right), a
positive sideslip should command a **positive** rudder to align the nose with the
relative wind. The shipped `−K_BETA*beta` does the opposite: it cancels and then
reverses the weathervane stiffness (effective coefficient
`CN_BETA − K_BETA*CN_RUDDER*gain = 0.12 − 0.36 = −0.24`). The linearised mode has
negative determinant and the integrated small-input test diverges. Removing, or
flipping, the beta term makes both the determinant and the integrated response
stable. See `docs/development/ROLL_YAW_DIAGNOSIS.md` for measured onset times.
