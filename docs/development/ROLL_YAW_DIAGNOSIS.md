# Roll / yaw instability diagnosis (TEAM C / ROLE 2)

**Status: diagnosis complete; no control-law change applied.** This is a
non-certified engineering simulator. Every number below is a measurement from a
test that was run against *this* workspace, not an A320 flight-test figure. The
integrated autopilot referenced here is **EXPERIMENTAL / NOT PRODUCTION READY**.
No gain was tuned, and no app-level hold was added or strengthened to mask the
instability.

## 1. Finding

The instability is caused by a **sign error in the FBW sideslip feedback**, not
by the aerodynamics, the actuators, the allocation gains, or the AP attitude
loop.

`rust/fbw/src/fbw.rs::surface_targets` commands

```text
rudder = gain * ( K_YAW_RATE * (r_dem - r)  -  K_BETA * beta )
```

while the C++ aerodynamic model uses `CN_BETA = +0.12` (weathervane: positive
sideslip → nose-right moment) and `CN_RUDDER = +0.45` (positive rudder →
nose-right moment). With `K_BETA = 0.8` and `gain = 1`, positive beta commands a
**negative** rudder, which cancels and then reverses the weathervane:

```text
effective yaw stiffness in beta = CN_BETA - K_BETA * CN_RUDDER * gain
                                = 0.12  - 0.8 * 0.45
                                = -0.24        (unstable)
```

The yaw-rate term `- K_YAW_RATE * r` is correctly signed (damping). Flipping
only the beta term gives `0.12 + 0.36 = +0.48` (stable). This is a sign
convention error, not a gain that needs random retuning.

The roll divergence is a *consequence*: growing beta drives the dihedral term
`CL_BETA = -0.10` into the roll moment, which is why the symptom was described
as a dutch-roll / roll coupling instability.

## 2. Method

- Repeatable scenarios are built with **`CockpitAction`s only** in
  `rust/app/src/manual_flight.rs`: `Taxi`, `Takeoff`, `Climb`, `PitchChange`,
  `BankedTurn`, `HeadingChange`, `LevelFlight`, `Descent`. Feedback in those
  scenarios only chooses the numeric value of a `Sidestick` / `ThrottleLever` /
  `RudderPedal` action; it is a labelled scripted demonstrator, not an aircraft
  system. The AP is explicitly disengaged via FCU cockpit actions at scenario
  start, so no hold can hide lateral divergence.
- Telemetry (state/CSV) is recorded by
  `rust/app/tests/manual_flight_diag.rs::all_manual_scenarios_record_finite_telemetry`
  into `target/diag/<scenario>.csv` (header in `TelemetrySample::csv_header`).
  `scenario_schedule_is_repeatable` asserts bit-identical replays.
- Small-input probes use the real C++ model through `a320-ffi` and the real
  `fbw` command path; they are reported below one candidate at a time.

## 3. Candidate-by-candidate evidence

| Candidate | Isolation test | Result | Verdict |
|---|---|---|---|
| Aero roll/yaw derivatives | Central differences of `roll_mom`, `yaw_mom`, `side_force` at 280 kt EAS / 3000 m | `dMx/dAileron ≈ -3.15e6`, `dMz/dRudder ≈ +2.18e6`, `dFy/dRudder ≈ -4.05e5`, `dMx/dbeta ≈ -3.94e6`, `dMz/dbeta ≈ +5.81e5`, `dFy/dbeta ≈ -1.16e6` N·m (or N) per rad | **Correct signs**; matches the documented estimates |
| Damping | `dMx/dp ≈ -2.17e6`, `dMz/dr ≈ -5.33e5` N·m per rad/s | Both negative (stabilising) | **Not the cause** |
| Sideslip path | 1 kt lateral perturbation with shipped FBW, then with the beta sign flipped | shipped: beta 0.20°→0.99° (10 s)→8.89° (20 s)→tumble (peak ~89.8°); flipped: beta ≤0.20°, decays to ~0° | **Culprit: shipped beta sign** |
| FBW allocation | Small stick (0.02) / pedal (0.02) inputs, 200 steps | roll demand +0.0105 rad/s → aileron -0.0052 rad; yaw demand +0.0042 rad/s → rudder +0.0021 rad; yaw-rate damping negative rudder | Allocation signs and magnitudes correct |
| Actuator response | One 1/120 s step and 1 s convergence | First-order lag (`tau=0.05 s`), slew bound `< 80 deg/s * dt`, monotone convergence, no overshoot | **Not the cause** |
| AP feedback | `LevelFlight` (AP off, pitch-only demonstrator) vs `EXPERIMENTAL_integrated_ap`, 60 s, in-repo CSV tests | peak `|beta|` = **36.1°** with AP off (pitch hold) vs **44.3°** with the EXPERIMENTAL AP | AP changes the *forcing*, not the sign of the mode; **not the root cause** |
| Unit / sign conventions | Heading wrap audit | `navigation::heading_true_deg_from_quaternion` applies `rem_euclid(360.0)` to **radians** before `* RAD_TO_DEG`: a -2 rad heading reports ~20512° instead of 245.4°. `Simulator::heading_deg()` also applies `rad_to_deg` a second time to an already-degree value. AP guidance uses its own correctly wrapped heading, so this is a telemetry/FCU-display defect, not the divergence cause | Defect found; separate from root cause |
| Body-vs-world transform | NED velocity rotated by quaternion conjugate; compare `beta`, `uvw` | Identity quat + east velocity → positive beta; 90° yaw quat + north velocity → beta < -1 rad; `uvw == R^T V_ned` to 1e-3 | **Correct** (`Va_b` for air data, inertial `V_b` for state) |

## 4. Linearised stability proof

Around wings-level flight with zero pedal/roll demand, linearising
`r_dot = Mz/Izz` and `beta_dot ≈ Fy/(m V) - r` (280 kt EAS, 3000 m, 64 t,
`S=122.6 m²`, `b=34.1 m`, `cbar=4.19 m`, `Izz=4.1e6 kg·m²`) gives the matrix
`[a_rr a_rb; a_br a_bb]`:

| Feedback sign | `a_rb` (r←beta) | determinant | Mode |
|---|---|---|---|
| shipped (`-K_BETA beta`) | -0.382 | **-0.309** | one positive eigenvalue → **unstable** |
| flipped (`+K_BETA beta`) | +0.764 | **+0.851** | stable (trace < 0) |

The fbw diagnostics test
`linearised_lateral_mode_is_unstable_only_with_the_shipped_sign` asserts these
signs; `shipped_sideslip_feedback_reverses_weathervane_stiffness` asserts
`-0.24` vs `+0.48`.

## 5. Measured divergence onset

Diagnostic probe: clean aircraft, 280 kt EAS, 3000 m, gear up, neutral
sidestick/pedal, a single lateral velocity perturbation, real C++ integrator at
1/120 s with the shipped FBW loop. Onset is the first time `|beta| > 2°`.

| Initial perturbation | Onset of `|beta| > 2°` | Peak `|beta|` in 120 s |
|---|---|---|
| 1.0 kt | **13.5 s** | ~89.8° (tumble) |
| 0.5 kt | 16.7 s | ~88.7° |
| 0.2 kt | 20.6 s | ~89.2° |
| 0.1 kt | 23.4 s | ~89.4° |
| 0.05 kt | 26.0 s | ~89.5° |
| 0.01 kt | **31.5 s** | ~89.7° |

Growth rate is ≈0.15–0.16 s⁻¹ (e-folding ≈6–7 s), so the ~60 s onset reported
for the fully integrated demonstrator (with continuous turbulence and pitch/throttle
coupling; `docs/LIMITATIONS.md` §3.9) is consistent with a much smaller initial
sideslip. The in-repo 60 s integrated comparison confirms this: the AP-off
pitch-hold scenario still reaches peak `|beta|` 36.1°, and the EXPERIMENTAL AP
run 44.3° — the app-level pitch hold does **not** suppress the lateral mode.
In the `fly --scenario flight --ap --seconds 120` CLI run the aircraft reached
roll ≈21.7°, ~-16400 ft and 902 kt IAS; the `--cruise-hold` run still reached
roll ≈19.1° (the in-flight preset leaves the EXPERIMENTAL AP engaged in
`main.rs`; this is a wiring issue for the principal).

## 6. Corrective direction (NOT applied)

1. Flip the sideslip feedback sign in `rust/fbw/src/fbw.rs::surface_targets`
   to `+ K_BETA * beta` (or remove the term and rely on `CN_BETA` +
   yaw-rate damping). This is a **sign fix**, not gain tuning.
2. Re-run all tests in §7 and confirm the linearised determinant is positive;
   do not change `K_BETA`, `K_YAW_RATE`, `CN_BETA`, `CN_RUDDER` as a workaround.
3. Do not add or strengthen an app-level roll/yaw hold: it would hide the
   defect rather than fix it. Keep the integrated AP labelled EXPERIMENTAL
   until the fix is validated.
4. Separately, fix the heading unit order in
   `rust/navigation/src/subsystem.rs` (`(rad * RAD_TO_DEG).rem_euclid(360.0)`)
   and the double conversion in `Simulator::heading_deg()`.

Ownership note: `rust/fbw/src/fbw.rs`, `rust/navigation/src/subsystem.rs` and
`rust/app/src/main.rs` are **not** owned by this role; the changes above are
handed to the principal, not applied here.

## 7. Reproduce

```bash
cargo test -p fbw           # 3 unit + 8 diagnostics + 9 integration tests
cargo test -p sim-core      # unchanged, still green
cargo test -p a320-sim --test manual_flight_diag -- --nocapture
# CSV telemetry: target/diag/{taxi,takeoff,climb,pitch_change,banked_turn,
#                            heading_change,level_flight,descent,
#                            EXPERIMENTAL_integrated_ap}.csv
```

The decisive tests are:

- `aero_roll_yaw_derivatives_have_the_documented_signs`
- `shipped_sideslip_feedback_diverges_flipped_sign_is_stable`
- `fbw_allocation_and_actuator_response_are_small_input_consistent`
- `heading_unit_conventions_are_audited`
- `body_world_velocity_transform_is_consistent_with_alpha_beta`

## 8. Limitations / integration needs

- The linearised model omits `ixz`, compressibility and stall; it is used only
  for the sign/margin audit. Full-range growth is measured with the 6-DOF model.
- The peak-beta numbers come from a deterministic diagnostic probe using the
  same FFI model and FBW path (run outside the workspace while other agents'
  crates were temporarily uncompilable); the in-repo test reproduces the
  shipped-vs-flipped comparison qualitatively (peak > 5° vs < 0.5° over 40 s).
- `rust/app/src/manual_flight.rs` is not wired into `main.rs`; the principal
  owns that integration. The scenario tests include both files via `#[path]`.
- The 30 s `Takeoff` scenario stays on the runway (rotation authority is
  limited without the app's pitch-trim feed-forward, which is not a
  `CockpitAction`). It is still a deterministic, finite, recorded scenario; a
  longer takeoff run with a trim-capable controller is an integration need.
- `rust/fbw/tests/diagnostics_tests.rs` is a test bridge for
  `rust/fbw/diagnostics/mod.rs`; it can be replaced by `pub mod diagnostics;`
  in `rust/fbw/src/lib.rs`.
- Coordination: `rust/app/tests/` is owned by role 9; this role only added the
  permitted diagnostic file `manual_flight_diag.rs`. Team E's
  `gates_b_manual_flight.rs` owns the manual-flight *acceptance gate*; the two
  files are complementary (diagnosis vs acceptance) and the principal should
  keep both. The experimental-AP status declaration in
  `docs/development/EXPERIMENTAL_AP.md` (Team E / Role 2) is consistent with
  the labelling used here.
- All aerodynamic constants are engineering estimates from the shipped model,
  not certified data. No claim of A320 fidelity is made.
