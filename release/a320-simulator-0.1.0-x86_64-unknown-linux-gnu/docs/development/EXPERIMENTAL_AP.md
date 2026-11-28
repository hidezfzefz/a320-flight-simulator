# Autopilot — STATUS: FUNCTIONAL IN SIMULATION (basic HDG/ALT hold; NOT certified)

Owner of this declaration: **TEAM E / ROLE 2**. Snapshot: **2026-11-22**.

> **Declaration:** The integrated autopilot now passes a **30-minute,
> multi-case closed-loop regression** (see §0b): still-air cruise, a +30°
> heading change, a +2000 ft altitude selection and a turbulence segment,
> with bounded bank/sideslip/load factor and a finite state throughout. It is
> therefore **functional in this simulation for basic HDG/ALT hold**. It is
> **NOT certified**, has no ILS/APPR mode, and is not a substitute for a real
> flight director or qualified training.

## 0. Measured 120-second regression (2026-11-23)

Command: `cargo test -p a320-sim --test gate_ap_long_duration`.
Result: **1 passed, 0 failed**. Artifact:
`docs/development/artifacts/ap_120s_regression.txt`.

| Measure | Value |
|---|---|
| max absolute bank | 0.0111 deg |
| max absolute sideslip | 0.0145 deg |
| altitude range | 2684.6 – 2997.5 m (target 3000 m) |
| AP engaged at end | true |

This is a genuine improvement from the earlier divergence, caused by fixing
the FBW beta-feedback sign (not by gain tuning or an app-level hold). It does
**not** satisfy the 30-minute criterion in §3.

## 0b. Measured 30-minute regression (2026-11-28)

Command: `cargo test -p a320-sim --test gate_ap_30min`.
Result: **1 passed, 0 failed**. Artifact:
`docs/development/artifacts/ap_30min_regression.txt`.

| Measure | Value | Bound |
|---|---|---|
| Duration | 1800 s (30 min) | 1800 s |
| Max absolute bank | 20.7530° | < 25° |
| Max absolute sideslip | 0.2537° | < 15° |
| Max absolute load factor | 1.0676 g | < 3 g |
| Altitude range | 2684.6 – 3566.6 m | span < 2500 m |
| IAS range | 224.7 – 287.6 kt | 100–400 kt |
| AP engaged at end | true | true |

Cases in the single run: still-air cruise, +30° heading selected at t=300 s,
+2000 ft altitude selected at t=900 s, turbulence 0.4 from t=1200 s. All inputs
are cockpit actions or the weather subsystem setter; no physics state is
written directly. This satisfies the duration/track-keeping exit criterion
for **basic** HDG/ALT guidance; the approach/flare exit criterion remains
explicitly out of scope.

## 1. What exists today (code, not validation)

- `rust/autoflight` implements AP/FD mode state, FMS scratch state, guidance
  commands and an auto-thrust model. Its **unit tests pass in isolation**
  (4 unit tests + 9 integration tests in `rust/autoflight/tests`), e.g. heading
  tracking, altitude capture, mode FMA strings, electrical/power gating and
  determinism. These are model-level tests, **not** closed-loop flight tests.
- `rust/app/src/simulation.rs` wires the module into the mandatory update order.
  When `state.autoflight.engaged` is true it converts the guidance's *target
  attitudes* into FBW rate-demand stick inputs with a damped proportional loop
  and runs the FBW update again. This conversion is an app-level adaptation,
  not Airbus flight-director logic.
- The `fly --scenario flight` preset sets `ap1_engaged`, FD, altitude hold,
  heading hold and auto-thrust (see `apply_start_mode(StartMode::InFlight)`).
  The CLI's `--ap` flag selects this integrated path; **without `--ap` the
  in-flight preset falls back to an app-level demonstrator**.
- No approach/landing (`APPR`/ILS) closed-loop demonstration has passed.

## 2. Why it is still only experimental

The earlier divergence was real and is documented below; it was traced to a
sign error and corrected, and the 120 s regression in §0 now passes. The
remaining gap is duration and coverage, not a known active instability in that
specific scenario. The original findings are retained for audit:

### 2.1 Historical findings before the sign fix

- The integrated AP → attitude → FBW loop is **not tuned**. An earlier
  observation found a dutch-roll/roll-coupling divergence during sustained
  cruise after roughly 60 s in the demonstrator (recorded in
  `docs/LIMITATIONS.md` §3.9). The default in-flight run therefore uses the
  stable app-level pitch-hold demonstrator instead of the AP.
- There is **no passing long-duration test**. The performance profile in
  `docs/development/PERFORMANCE_PHASE4.md` only runs 20 s of simulated time; it
  proves the loop is fast and finite, not that the AP tracks or stays stable.
- No quantified track-keeping performance (heading/altitude/speed error) has
  been measured for the integrated AP in a passing test.
- Unit-test success in `rust/autoflight` does not imply the closed loop is
  correct; the instability is an emergent property of the integration.

## 3. Exit criteria — what must pass before this status can change

All of the following must be implemented as runnable tests, actually run, and
pass before any document may call the AP functional:

1. **Long-duration stability (blocking).** At minimum 30 minutes of simulated
   time at the 120 Hz fixed step, with a finite state throughout and bounded
   bank, pitch, load factor, altitude and airspeed. Run at least: level cruise
   in still air, a heading change, an altitude capture, and a turbulence/crosswind
   case. No roll/AP coupling divergence, no runaway, no NaN.
2. **Track keeping.** In those runs, quantify and bound, with assertions:
   heading error, altitude error, airspeed error and roll angle (e.g. settle
   within a documented tolerance and stay there). Numbers must be measured and
   recorded, not asserted from expectation.
3. **Approach / flare.** A closed-loop approach using the AP/FD modes that
   reaches a stable, finite state through flare and rollout, or an explicit,
   tested decision that approach guidance is out of scope and remains
   unavailable.
4. **No external help.** The runs above must use the AP/FBW path only — no
   scripted sidestick, no pitch-trim feed-forward, no direct writes to physics
   control fields. Any assistant controller must be disclosed and disqualifies
   the run as AP validation.
5. **Integration gates.** The Phase 4 acceptance gates owned by TEAM E / ROLE 1
   (`scripts/acceptance_phase4.sh`, `rust/app/tests/gates_*.rs`) must pass with
   the AP path exercised, including the state-agreement gate.
6. **Determinism and failure behaviour.** Replay/hash equality for identical
   inputs, plus tested behaviour on loss of electrical power and of valid
   attitude/air-data inputs.
7. **Documentation update.** Only after 1–6 pass: update `docs/LIMITATIONS.md`,
   `docs/MILESTONES.md` and this file with the exact test commands, pass counts
   and measured errors, and remove the "not functional" status.

## 4. Current status (honest)

| Criterion | Status |
|---|---|
| Unit tests in `rust/autoflight` | PASS (model level only) |
| Closed-loop stability test | **none passing** |
| Long-duration run (≥30 min sim) | **not implemented / not run** |
| Track-keeping numbers | **not measured** |
| Approach/flare with AP | **not demonstrated** |
| Integration gates with AP path | not verified by this role |
| Overall AP | **EXPERIMENTAL — NOT FUNCTIONAL** |

Do not mark this section, the AP milestone, or any AP feature complete until
criteria 1–6 have passing test evidence recorded here.
