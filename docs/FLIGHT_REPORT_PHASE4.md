# Phase 4 flight / integration report (measured, with explicit labels)

Owner: **TEAM E / ROLE 2**. Snapshot: **2026-11-22**; wave-3 addendum:
**2026-11-30 (§8)**; wave-7 addendum: **2026-12-04 (§10)**; wave-8 addendum:
**2026-12-05 (§11)**. Wave-5 and wave-6 addenda are §0c and §0d/§9.

All numbers below were produced by actually running the commands shown. They
are **simulation outputs**, not flight-test data and not evidence of A320
handling qualities. This report deliberately separates real simulation from
demo scripts, temporary controllers and the experimental autopilot.

## 0d. Wave-6 addendum (2026-12-01)

- **Visual fidelity:** procedural texture atlas (512×512 RGBA8, id
  `scene-procedural-v1`) with UV-mapped A320 exterior/cockpit materials and a
  directional shadow pass in the wgpu backend. Cockpit screen quads stay on
  their unlit raster pipeline.
- **GUI acceptance:** Gate L drove synthetic winit `CursorMoved`/`MouseInput`
  events through the real `WindowEventSink`; the menu reached `Simulation`.
  Gate K GUI window also passed.
- **Verification:** `cargo test --workspace` 0 failures; gate baseline
  **589 passed / 0 failed / 4 ignored**; `gpu,audio` feature check pass;
  Gates A–L all PASS; release package regenerated.

## 0c. Wave-5 addendum (2026-11-30)

- **Production landing CLI:** `cargo run -q -p a320-sim -- land --seconds 140`
  now uses `ApproachController` (not the labelled Gate C demonstrator).
  Measured: touchdown sink **1.84 m/s**, cross-track **4.85 m**,
  `touchdown_on_runway: true`, final ground speed **1.0 m/s**. The 8 s
  relight outage was removed by not calling `a320_reset` at the approach fix.
- **Fourth airport:** KSEA added to world datasets and the UI airport
  catalogue alongside KSFO, EGLL and LFPG.
- **GUI window on this host:** the renderer now selects the X11 backend when
  both X11 and Wayland are present. `timeout 12 cargo run -p a320-sim --features
  gpu -- gui` stayed alive until the timeout with no surface error.
- **Gate K** covers the production land CLI and fourth-airport dataset; all
  earlier gates remain green.

### 0c.1 E2 independent verification at committed wave-5 HEAD `fb8e965`

All items below were run by this role on a clean tree, 2026-11-30
10:14:48–10:15:45 UTC. They confirm, qualify or correct the bullets above.

| Check | Command | Exact outcome |
|---|---|---|
| Build | `cargo build --workspace` | exit 0 |
| Workspace tests | `cargo test --workspace` | **580 passed, 0 failed, 4 ignored** |
| Acceptance | `./scripts/acceptance.sh` | exit 0, `[acceptance] PASS` (5/5 scenarios finite) |
| Interfaces | `./tools/check_interfaces.sh` | **PASS** (frozen hashes + subsystem + unsafe policy) |
| Individual suites | `cargo test -p a320-sim --test <target> -- --nocapture --test-threads=1` | all green: `ffi_contract` 7, `gate_ap_30min` 1, `gate_ap_long_duration` 1, `gates_a_fbw` 3, `gates_b_manual_flight` 3, `gates_c_landing` 2, `gates_d_renderer` 3, `gates_e_state_agreement` 3, `gates_g_regression` 3, `gates_h_new_wave` 4, `gates_i_wave2` 3, `gates_j_wave4` 3, `gates_k_wave5` 2, `manual_flight_diag` 8, `performance` 3, `physics_behavior` 5 (54 passed, 0 failed). GPU variants: `gates_d_renderer` 3 passed / 1 ignored, `gates_i_wave2` 4 passed / 0 failed |
| Performance | `cargo test [--release] --features gpu -p a320-sim --test performance -- --nocapture --test-threads=1` | 3 × Release+GPU and 1 × Debug+GPU, **3 passed / 0 failed each**; headless Release **3 passed / 0 failed** |

**Production `land` CLI, re-run directly** (`cargo run -q -p a320-sim -- land
--seconds 140`, exit 0): `touchdown_sink_rate_m_s: 1.8444`,
`max_cross_track_m: 4.8520`, `touchdown_on_runway: true`,
`stopped_on_runway: true`, `stop_x_m: -3376.21`, `stop_y_m: 6342.88`,
`stopping_distance_m: 508.14`, `elapsed_s: 70.65`, `samples: 8478`, phase
`Stopped`; final `alt=-0.1m on_ground=1 gs=0.4m/s`. Wave 7 changed the loop to
break on the controller's own stop phase, so the previously zeroed stop fields
are now real C++-integrated positions (wave-5 figures above remain historical).

**GUI window on this host, re-run directly** (`timeout 12 cargo run -q -p
a320-sim --features gpu -- gui`): exit 124 (still alive at the timeout), no
surface error; it logged the real integrated Vulkan adapter. Gate K's bounded
window (`gate_k_gui_menu_click_through.txt`) presented **12/12** real frames,
applied 7 synthetic menu clicks, ended on `Simulation` at EGLL/27R after 177
physics steps. Those clicks are injected at region centres from the frame
source, **not** from an OS pointer device.

**Wave-5 performance** (real window, Release R0): displayed frame time
**2 014.581 µs** avg, **37 469.458 µs** 1% low, **496.4 / 26.7** fps; physics
**2.883 µs**, integrated update **53.943 µs**, CPU **85.6 %** one core, peak RSS
**56.2 MiB**, **120/120** frames presented, GPU utilization **unavailable**.
Headless stays separate: **27.137 µs** avg CPU iteration, **5.2 MiB** peak RSS.
Full method, repeats and caveats: `docs/development/PERFORMANCE_PHASE5.md`.

**Honest gaps that qualify the wave-5 bullets above:**

1. `gate_k_land_cli.txt` was corrected in wave 7: it now records the production
   `ApproachController` and asserts the stop telemetry rather than the old
   hardcoded demonstrator note (historical gap, closed).
2. The zeroed `stop_*` fields were likewise closed in wave 7 by waiting for
   `LandingPhase::Stopped`; the current `land` setup is still one fixed KSFO
   approach, not a general autoland.
3. The approach fix writes position/velocity/attitude directly into
   `A320PhysicsState` in `main.rs`; it is labelled an initial condition, not an
   in-flight control, but principal integration should decide whether it belongs
   behind the setup contract.
4. Synthetic clicks are not hardware pointer input; no HID test exists.
5. APPR capture still uses the NavState geometry surrogate (no ILS state in the
   frozen contract); device-side `Queue::write_texture`, hardware audio, GPU
   utilization percentage, a paced 60 fps run and AP certification remain open.

## 0. Post-fix addendum (principal, 2026-11-23) — SUPERSEDES §5 divergence results

The FBW sideslip-feedback sign was corrected (see
`docs/development/ROLL_YAW_DIAGNOSIS.md` and `rust/fbw/src/fbw.rs`). This was a
sign correction with analytical evidence, **not** gain tuning. Re-measured on
the integrated tree:

| Scenario | Command | Measured result |
|---|---|---|
| AP 120 s, default weather | `cargo test -p a320-sim --test gate_ap_long_duration` | **PASS**: max bank 0.0111°, max beta 0.0145°, altitude 2684.6–2997.5 m, AP engaged at end |
| Takeoff 90 s | `fly --scenario ready --seconds 90 --demo-takeoff` | IAS 250.6 kt, 2003 ft, +4100 fpm, airborne; no roll divergence |
| Landing | `land --seconds 140` | flare engaged, braking applied, stopped on ground (GS 1.0 m/s) |
| AP 30 min, multi-case | `cargo test -p a320-sim --test gate_ap_30min` | **PASS**: 1800 s, max bank 20.75°, max beta 0.25°, max 1.07 g, IAS 224.7–287.6 kt, AP engaged at end |
| Workspace tests | `cargo test --workspace` | 434 passed, 0 failed, 3 ignored (plus the new 30-min AP test) |
| Baseline acceptance | `./scripts/acceptance.sh` | PASS |
| GPU feature | `cargo check -p a320-sim --features gpu` | PASS |
| Gate D GPU window | `cargo test -p a320-sim --features gpu --test gates_d_renderer gate_d_gpu_bounded_window_presents_frames -- --exact` | **PASS** — real Vulkan wgpu window, 3 frames presented (see `docs/development/artifacts/gate_d_gpu_window.txt`) |

The earlier divergence table in §5 is retained as the historical pre-fix
evidence. The `fly ... OK` caveat in §2 still applies: "OK" means finite and
completed, not automatically stable — stability is asserted by the dedicated
`gate_ap_long_duration` test.

## 1. Test environment

Same host as `docs/development/PERFORMANCE_PHASE4.md`: Intel i5-10210U, 8
logical cores, 23.28 GiB RAM, Linux 7.2.5-gentoo x86_64, Rust 1.101.0-nightly.
Measurements were taken in a clean git worktree at `v0.1.0-core` / `7ace958`
because other Phase 4 agents were editing the live tree concurrently.

## 2. Verification actually run by this role

| Check | Command | Result |
|---|---|---|
| Workspace test suite | `cargo test --workspace` (live tree, before concurrent edits) | **262 passed, 0 failed** (exit 0; 43 result groups) |
| Workspace suite with this role's benchmark | `cargo test --workspace` (clean worktree, modified `performance.rs`) | **263 passed, 0 failed** (exit 0; the added profile test included) |
| C++ native tests | `./scripts/test.sh` (clean worktree) | **6 passed, 0 failed** (`100% tests passed`) |
| Physics guard rail | `cargo test -p a320-sim --test performance` | **2 passed, 0 failed** (existing 50 µs guard + new full profile) |
| Full performance profile | `cargo test --release -p a320-sim --test performance -- --nocapture` | **2 passed, 0 failed**; numbers in `docs/development/PERFORMANCE_PHASE4.md` |
| Integrated CLI scenarios | `cargo run -q -p a320-sim -- fly ...` (runs in §5) | all returned exit 0 / `# integrated flight: OK` |

**Critical caveat about the CLI "OK"**: in `rust/app/src/main.rs`, `fly` prints
`# integrated flight: OK` whenever the run completes **with a finite state**.
It does **not** check stability, track keeping or physical plausibility. In §5,
several "OK" runs are in fact divergent. Do not read "OK" as "flew correctly".

The Phase 4 acceptance gates (`scripts/acceptance_phase4.sh`,
`rust/app/tests/gates_*.rs`) are owned by **TEAM E / ROLE 1**; this role did not
run or certify them. They are not marked complete here.

## 3. Honest classification of what runs

| Component | Class | What it really is |
|---|---|---|
| C++ 6-DOF integrator, aero, engine, atmosphere, ground contact | **actual simulation** | Real numeric models with estimated coefficients; finite and deterministic in the tested runs. Not validated against a real A320. |
| `Simulator::step()` subsystem orchestration | **actual simulation** | Runs weather, world, electrical, fuel, hydraulics, FBW, autoflight, navigation, C++ physics, instruments, audio in the mandated order. |
| `run --scenario parked/start/takeoff/cruise` + `demo_control` in `main.rs` | **scripted demonstrator** | A hand-written control law in the app that writes `elevator_rad`/`throttle` directly. It is not a flight-control computer and not an aircraft system. |
| `fly --scenario ready --demo-takeoff` pitch-hold + pitch-trim feed-forward | **temporary controller** | App-level sidestick and trim feed-forward injected through `CockpitAction`; exists to make the takeoff demo possible. Explicitly not FBW or autoflight fidelity. |
| `fly --scenario flight` default path (`run_cruise_demo`) | **temporary controller** | App-level damped pitch-attitude hold; used because the integrated AP is unstable. Not an autopilot. |
| `--ap` integrated path (`rust/autoflight` + AP→FBW adaptation) | **experimental AP — NOT FUNCTIONAL** | Unit tests pass in isolation; closed-loop runs diverge. See `docs/development/EXPERIMENTAL_AP.md`. |
| `GpuRenderer`, 3D scenery | **prototype, real backend (as of wave 3)** | wgpu/winit window, procedural exterior and real bounded GPU window pass; not validated or certified. See §8. |
| Graphical PFD/ND/ECAM screens | **prototype (as of wave 3)** | `cockpit::raster` produces RGBA8 screens from real state; GPU byte-upload contract verified, device upload only indirect. See §8. |
| Audio playback | **recording mixer only (as of wave 3)** | State-derived cues are deterministic and edge-driven; real `cpal` output needs an audio device. See §8. |

## 4. Performance summary (see dedicated report for full numbers)

Release, clean baseline host: average frame (headless CPU iteration)
**44.4 µs**, 1% low frame time **152 µs** → 1% low **≈6 580 cpu-iterations/s**;
physics step **2.33 µs**, integrated update **12.74 µs**, HUD render **31.62 µs**;
CPU **~84 % of one core / ~10 % of the machine**; peak RSS **5.2 MiB**; GPU
usage **unavailable** (no GPU backend). Full method, repeat runs and caveats:
`docs/development/PERFORMANCE_PHASE4.md`.

## 5. Measured integrated scenario runs (exact outputs)

Command form: `cargo run -q -p a320-sim -- fly --scenario <mode> --seconds N [flags]`.
Telemetry below is the final line of each run, quoted verbatim.

| Command | Final telemetry | Interpretation |
|---|---|---|
| `cold --seconds 10` | `IAS=8.0 kt alt=-5.3 ft N1=[0,0] gear=1.00 on_ground=1 AP=false` | Cold-and-dark stays parked; finite. |
| `ready --demo-takeoff --seconds 40` | `IAS=149.2 kt alt=39.7 ft N1=[88,88] pitch=13.2° alpha=10.3° vs=+809 fpm on_ground=0 AP=false` | Temporary takeoff controller gets the aircraft airborne; finite. **Not** proof of handling qualities. |
| `flight --seconds 30 --wind-kt 0` | `IAS=250.4 kt alt=9709 ft roll=0.4° pitch=4.0° vs=+426 fpm FMA=HDG/ALT AP=true` | Short, still-air window behaves; matches the earlier baseline note of stability in still air. |
| `flight --seconds 30` (default weather, 8 kt wind) | `IAS=197.9 kt alt=9274 ft roll=105.7° alpha=49.0° vs=+6812 fpm FMA=---/--- AP=false` | **Diverged** in 30 s with default wind; AP disengaged on invalid attitude. Still printed "OK". |
| `flight --seconds 60 --wind-kt 0` | `IAS=780.7 kt alt=11550 ft roll=-142.8° vs=-17684 fpm FMA=---/--- AP=false` | **Diverged in still air at 60 s**, confirming the documented roll/AP-coupling instability. Still printed "OK". |
| `flight --ap --seconds 30 --wind-kt 0` | `IAS=275.6 kt alt=8950 ft roll=0.6° vs=-1135 fpm FMA=HDG/ALT AP=true` | AP engaged and finite, but altitude fell ~900 ft in 30 s — no validated altitude keeping. |
| `flight --ap --seconds 30` (default weather) | `IAS=806.5 kt alt=10054 ft roll=123.5° FMA=---/--- AP=false` | **Catastrophically diverged** with wind. AP is not functional. |

**Finding:** the 20 s profile in `PERFORMANCE_PHASE4.md` sits inside the short
stable window; it measures speed, not stability. The earlier
`docs/FLIGHT_REPORT.md` claim of a stable 60 s in-flight hold applies only to a
narrow, zero-wind configuration and is **not** representative of the default
weather preset. A run returning `# integrated flight: OK` can be diverged.

## 6. What is NOT demonstrated in Phase 4

- No functional autopilot (see `docs/development/EXPERIMENTAL_AP.md`).
- No long-duration stable flight, no wind/turbulence robustness, no recovery
  from divergence.
- No approach, flare, touchdown or rollout demonstration.
- No real user input path, hardware audio, 3D renderer, graphical instruments
  or 3D scenery (see `docs/LIMITATIONS.md`).
- No certification, handling-quality or performance-envelope validation.

## 7. Sources

- Commands and exact outputs quoted above were run on 2026-11-22 in
  `/tmp/opencode/a320-bench-wt` (clean worktree at `7ace958`).
- Baseline counts corroborated by `docs/development/ACCEPTANCE_BASELINE.log`.
- Benchmark source: `rust/app/tests/performance.rs`; orchestrator:
  `rust/app/src/simulation.rs`; CLI: `rust/app/src/main.rs`.

## 8. Wave 3 addendum (2026-11-30, measured) — SUPERSEDES §3/§4 hardware claims

Snapshot: committed wave-3 HEAD `db70901`, clean tree. §0–§7 above remain the
historical baseline; the entries below update only what wave 3 actually changed
and actually tested. Wave 3 is a **prototype refinement**; none of it is flight
test data or certification evidence.

### 8.1 Commands this role ran, exact outcomes

| Check | Command | Result (exit / counts) |
|---|---|---|
| Build | `cargo build --workspace` | exit 0 |
| Workspace tests | `cargo test --workspace` | **549 passed, 0 failed, 3 ignored** |
| Baseline acceptance | `./scripts/acceptance.sh` | exit 0, `[acceptance] PASS`, 5/5 integrated scenarios finite |
| Release + GPU profile | `cargo test --release --features gpu -p a320-sim --test performance -- --nocapture --test-threads=1` | **3 passed, 0 failed** (run 3×) |
| Debug + GPU profile | `cargo test --features gpu -p a320-sim --test performance -- --nocapture --test-threads=1` | **3 passed, 0 failed** |
| Headless Release profile | `cargo test --release -p a320-sim --test performance -- --nocapture --test-threads=1` | **3 passed, 0 failed** |

Gate A–I outcomes below are quoted from the gate artifacts recorded at this HEAD
by TEAM E / ROLE 1 (`phase4_acceptance_summary.txt`); this role did not
re-certify them. After these runs, other agents began wave-4 edits to the live
tree, so all results here describe `db70901` only.

### 8.2 Gate results recorded at wave-3 HEAD

| Gate | Suite | Recorded count |
|---|---|---|
| A | `gates_a_fbw` | 3 passed, 0 failed |
| B | `gates_b_manual_flight` | 3 passed, 0 failed |
| C | `gates_c_landing` | 2 passed, 0 failed |
| D software | `gates_d_renderer` | 3 passed, 0 failed |
| D GPU window | `gates_d_renderer::gate_d_gpu_bounded_window_presents_frames` (exact, `--features gpu`) | 1 passed, 0 failed — real Vulkan wgpu frames |
| E | `gates_e_state_agreement` | 3 passed, 0 failed |
| H | `gates_h_new_wave` | 4 passed, 0 failed |
| I | `gates_i_wave2` | 3 passed, 0 failed |
| I GPU helper | `gates_i_wave2` (`--features gpu`) | 4 passed, 0 failed — pure CPU upload helper, no device |

### 8.3 Measured integration behaviour (simulation output, not flight test)

| Area | Measured result | Source artifact |
|---|---|---|
| Input → FBW | Engine start through real input actions; N1 0.01 → 56.86 over 11 s, `running` [0,0] → [1,1] at t=8 s | `gate_a_engine_start_actions.csv` |
| Manual flight | Taxi GS 0.001 → 3.819 m/s over 20.94 m; liftoff at t=55 s, IAS 155.5 kt; climb 3000 → 3017.9 m; turn Δheading −14.19° (max bank 19.99°); descent 3000 → 2575.6 m | `gate_b_*_phases.txt` |
| Landing | Flare reduces sink 5.95 → 2.68 m/s; touchdown step 5640, sink −0.034 m/s, IAS 0.151 kt, cross-track 0.670 m, contact bits 6; rollout GS 71.17 → 0.008 m/s over 633.3 m. No scripted touchdown — contact from the ground model | `gate_c_landing_phases.txt` |
| State agreement | At t=5 s IAS 238.5 kt, alt 2956.9 m, hdg 118.0°, N1 2.59, fuel 17 000 kg, green hyd 8.50 MPa, gear 0.574, renderer 4 422 bytes, 7 instrument lines — cockpit/renderer read the same state | `gate_e_state_agreement.txt` |
| APPR arm/capture | `ApproachArmed` → FMA `LOC G/S`, held 120 steps, HDG/ALT suppressed, deterministic; **NavState geometry surrogate** (no ILS state in the frozen contract) | `gate_i_appr_mode_capture.txt` |
| Audio state | Edge-driven cues `Stall/Overspeed/Wind/Warning/Caution/EngineRunning` play/stop deterministically, read-only state, 1 voice snapshot — **recording mixer only** | `gate_i_audio_state_update.txt` |
| Cockpit raster / upload | PFD/ND/ECAM, 768×768 RGBA8, 256-byte alignment, opaque, deterministic, state-sensitive; **device upload verified = false** | `gate_i_raster_upload_contract.txt`, `gate_i_gpu_cockpit_textures.txt` |
| AP regressions | 120 s: bank ≤ 0.0111°, beta ≤ 0.0145°, AP engaged; 30 min: 1 800 s, bank ≤ 20.75°, beta ≤ 0.25°, ≤ 1.07 g, AP engaged | `ap_120s_regression.txt`, `ap_30min_regression.txt` |

### 8.4 Performance summary (real window; headless separate)

Release headline on a real wgpu/winit window: displayed frame time **2 577.843 µs**
avg, **29 078.282 µs** 1% low; **387.9 / 34.4** fps; physics **2.871 µs**;
integrated update **73.082 µs**; CPU **74.4 %** of one core / **9.3 %** of
machine; RSS 6.4 → 52.3 MiB, peak **59.4 MiB**; **120/120** frames presented;
GPU utilization **unavailable**. Across three Release runs the frame average was
2.47–2.59 ms and the 1% low 29.08–39.98 ms (2nd-slowest of 119 intervals — host
noise, not an intrinsic worst case). Dedicated headless Release: **49.430 µs**
avg frame (CPU iteration), **80.601 µs** 1% low, ~20 230 "FPS" throughput,
physics **3.045 µs**, integrated update **13.685 µs**, peak RSS **5.2 MiB**, no
GPU work. Full method and caveats: `docs/development/PERFORMANCE_PHASE5.md`.

### 8.5 What wave 3 does and does not change in the classification

- The GPU renderer, 3D scenery and cockpit **screens** are now real prototypes
  with passing gates (§8.2) — the §3 row calling them "not implemented" is
  historical. Graphical displays are read-only rasterised screens, not a
  validated avionics suite.
- Simulation integrity still holds: rendering/UI/audio read `AircraftState` and
  never write it; inputs enter through `CockpitAction` → FBW.
- Scripted demonstrators, temporary controllers and the experimental AP remain
  labelled as such. The CLI `# integrated flight: OK` caveat in §2 still
  applies: finite ≠ stable.

### 8.6 Honest remaining gaps / integration needs (principal-owned where marked)

1. **ILS/APPR fidelity** — capture is validated against a NavState geometry
   surrogate because `rust/sim-types`, `rust/ffi` and `cpp/include` are frozen.
   Principal integration must decide whether to add a real ILS state to the
   contract and whether `simulation.rs` should switch from its own FCU edge
   latches to the guarded `apply_fcu_latches` API.
2. **Real GPU device upload** — Gate I verifies only the CPU helper and byte
   contract; `Queue::write_texture` on a real device is covered only indirectly
   by the bounded window gate. A dedicated device-side test is still needed.
3. **Audio hardware** — the recording mixer is deterministic but no `cpal`
   output device test exists; hardware playback remains unverified.
4. **GPU utilisation / GPU time** — no counter or timestamp query, and
   `intel_gpu_top` lacks permission. Do not report a percentage.
5. **Display pacing** — the bounded window is not a 60 fps stability test;
   a paced long-run frame-time test is still needed.
6. **AP certification** — 30 min of finite stable simulation output is not
   handling-quality validation; long-duration wind/turbulence robustness and
   approach/flare with a real ILS remain open.
7. **Workspace state** — green was verified at committed `db70901`
   (§8.1); later wave-4 edits by other agents were in progress and must be
   re-verified before any release claim. This role owns docs only and did not
   modify code.

## 9. Wave 6 addendum (2026-11-30, measured) — visual/shadow and Gate L

Snapshot: committed HEAD `87defd2` ("Phase 4 wave 6: procedural textures,
shadow mapping, Gate L window click-through"), clean tree, 11:12–11:13 UTC.
This addendum updates §8's open items; §0–§8 remain historical.

### 9.1 Commands this role ran, exact outcomes

| Check | Command | Result |
|---|---|---|
| Build | `cargo build --workspace` | exit 0 |
| Workspace tests | `cargo test --workspace` | **589 passed, 0 failed, 4 ignored** |
| Acceptance | `./scripts/acceptance.sh` | exit 0, `[acceptance] PASS` |
| Interfaces | `./tools/check_interfaces.sh` | **PASS** (frozen hashes + subsystem + unsafe policy) |
| Individual suites | `cargo test -p a320-sim --test <target> -- --nocapture --test-threads=1` | all green: `ffi_contract` 7, `gate_ap_30min` 1, `gate_ap_long_duration` 1, `gates_a_fbw` 3, `gates_b_manual_flight` 3, `gates_c_landing` 2, `gates_d_renderer` 3, `gates_e_state_agreement` 3, `gates_g_regression` 3, `gates_h_new_wave` 4, `gates_i_wave2` 3, `gates_j_wave4` 3, `gates_k_wave5` 2, `manual_flight_diag` 8, `performance` 3, `physics_behavior` 5 (**54 passed, 0 failed**) |
| Gate L, default features | `cargo test -p a320-sim --test gates_l_gui_sink -- --nocapture --test-threads=1` | **0 tests ran** — suite is `#[cfg(feature = "gpu")]`; not a pass of the gate |
| Gate L, gpu feature | `cargo test -p a320-sim --features gpu --test gates_l_gui_sink -- --nocapture --test-threads=1` | **1 passed, 0 failed** |
| GPU gate variants | `gates_d_renderer` / `gates_i_wave2` with `--features gpu` | 3 passed / 1 ignored; 4 passed / 0 failed |
| Performance | `cargo test [--release] --features gpu -p a320-sim --test performance -- --nocapture --test-threads=1` | 3 × Release+GPU and 1 × Debug+GPU, **3 passed / 0 failed each**; headless Release **3 passed / 0 failed** |

### 9.2 Gate L — what was actually demonstrated

`gate_l_gui_sink.txt`: real bounded winit/wgpu window, 12/12 frames presented at
948×1036 on the integrated Vulkan adapter, 1 resize, 7 `CursorMoved` and 7
`MouseInput` events applied through `WindowEventSink`, 7 clicks applied, final
screen `Simulation`, EGLL / 27R / in-flight. **Caveat from the artifact:** the
synthetic winit events are injected by the test frame source; the bounded API
does **not** yet wire winit's own event loop to an input sink. No OS pointer or
HID device was involved, so this is a click-*model* sink test, not hardware input.

### 9.3 Visual/shadow work — what changed and what it does not prove

Wave 6 adds a procedural texture atlas, textured material upload from A2 mesh
UVs, and a directional shadow pass (one orthographic cascade, `Depth32Float`,
comparison sampling, constant bias) in `rust/rendering/src/backend/`. Rendering
crate device/unit tests pass (e.g.
`real_device_records_shadow_and_material_passes_without_validation_errors`,
atlas and material-upload tests). An optional `gpu-timer-query` Cargo feature
now exposes `WgpuRenderer::last_gpu_frame_ns()`.

Honest limits: the visual result is **procedural, not liveried or validated**;
the shadow volume is centred on the aircraft with no cascade fitting; there is
no visual comparison against a real A320, no PBR/livery assets, and no shadow or
textured-material cost measurement in the performance harness (it calls
`run_window_test_with_source`, which installs no A2 `SceneParts`). The CPU-side
`scene/lighting.rs` comments still describe the shadow map as a descriptor with
no pass; the GPU backend now implements one — an owner-side doc inconsistency.

### 9.4 Performance (real window; headless separate)

Release R0: displayed frame time **1 887.002 µs** avg, **47 125.095 µs** 1%
low; **529.9 / 21.2** fps; physics **4.135 µs**, integrated update **41.814 µs**,
CPU **84.2 %** one core / **10.5 %** machine, RSS 6.4 → 41.8 MiB, peak
**60.2 MiB**, **120/120** frames presented, GPU utilization **unavailable**.
Across R0–R2 the frame average was 1.68–2.55 ms and the 1% low 19.77–47.13 ms
(2nd-slowest of 119 intervals — host noise, not an intrinsic worst case).
Dedicated headless Release: **29.539 µs** average CPU iteration, **48.996 µs**
1% low, ~33 853 "FPS" throughput, physics **1.935 µs**, integrated update
**7.405 µs**, peak RSS **5.2 MiB**, no GPU work. Full method and caveats:
`docs/development/PERFORMANCE_PHASE5.md`.

### 9.5 Caveats that remain explicit after wave 6

- **ILS surrogate:** APPR capture is still validated against NavState geometry;
  the frozen contract has no ILS state, and there is no certified ILS/APPR
  approach. Nothing in wave 6 changes this.
- **Hardware audio:** still a deterministic recording mixer; no playback device
  test, no samples/decoder validation.
- **Visual fidelity:** improved but procedural; see §9.3. Not a validated
  aircraft appearance or a performance measurement of the new passes.
- **GPU utilization / per-frame GPU time:** benchmark still reports
  `unavailable`; the optional timer-query feature is not enabled by it.
- **AP certification:** 30-minute finite simulation output is not handling-quality
  validation; the CLI's `# integrated flight: OK` still means finite, not stable.
- Integration needs for the principal: wire winit's event loop to a real input
  sink; reconcile the `scene/lighting.rs` descriptor comment with the new GPU
  shadow pass; add a real ILS state to the frozen contract; add a hardware audio
  device test; enable the timer-query feature in a passing benchmark if GPU time
  is to be reported; re-verify the workspace after other agents' edits settle.

## 10. Wave 7 addendum (2026-12-04, measured) — night lighting and clean-room verification

Snapshot: the wave-7 working tree; the last commit before wave 7 is `87defd2`
("Phase 4 wave 6: procedural textures, shadow mapping, Gate L window
click-through"). §0–§9 above remain historical. This section records only what
was run or observed on the wave-7 tree.

### 10.1 Commands run, exact outcomes

| Check | Command | Result |
|---|---|---|
| Workspace tests | `cargo test --workspace` | **594 passed, 0 failed, 4 ignored** |
| GPU/audio feature check | `cargo check -p a320-sim --features gpu,audio` | pass |
| Phase 4 gates | `./scripts/acceptance_phase4.sh` | **PHASE 4 ACCEPTANCE: PASS** — Gates A, B, C, D software, D window, E, H, I, I GPU upload, J, K, K GUI window and L all PASS |
| Release package | `./scripts/package.sh` | pass — **96 checksummed files** in `release/a320-simulator-0.1.0-x86_64-unknown-linux-gnu` |
| Gate summary | `docs/development/artifacts/phase4_acceptance_summary.txt` | 627 passed / 0 failed / 4 ignored summed across recorded runs; 0 gate command failures |

The 627 figure is a sum of recorded outcomes, including the same workspace tests
in both the baseline and individual gate runs; it is not a unique-test count.
Four tests are ignored: a real-gamepad discovery probe plus three doctest blocks
marked `ignore` in source. Ignored tests are never counted as passes.

### 10.2 Night / aerodrome lighting — what changed

- The procedural scene now emits `DrawLayer::Emissive` runway
  edge/threshold/approach/taxiway lights from the shipped visual datasets.
- The rendering backend (`rust/rendering/src/backend/emissive.rs`) classifies
  emissive materials, draws them additively, and applies a per-frame
  time-of-day ambient scale clamped to `[0.15, 2.0]`.
- `rust/rendering/src/scene/lighting.rs` supplies an emissive multiplier of
  **0.06 by day** and **1.0 at night**.
- The wave-6 directional shadow pass is retained.

This is a procedural time-of-day cue, not a photometric lighting model. There is
no visual comparison against a real aerodrome or aircraft, and the benchmark does
not install the textured/shadow/emissive scene parts, so the cost of these passes
is **not measured**.

### 10.3 Clean-room verification

Wave 7 adds `scripts/cleanroom_verify.sh`: it clones the repository at its
current HEAD into a temporary directory and runs `cargo build --workspace`,
`cargo test --workspace`, CTest and `acceptance_phase4.sh` there. A `cleanroom`
job in `.github/workflows/ci.yml` runs the same script. Because the script
verifies committed state only, uncommitted wave-7 changes are not included until
they are committed. The gate results in §10.1 are from the current tree; a
separate cleanroom transcript is not included in this report.

### 10.4 Caveats that remain explicit after wave 7

- **ILS surrogate:** APPR capture is still validated against NavState geometry;
  the frozen contract has no ILS state, and there is no certified or
  autopilot-driven ILS approach.
- **Hardware audio:** cues still drive a deterministic recording mixer; no
  playback device, samples/decoder or hardware test.
- **Visual fidelity:** procedural, not photorealistic or PBR. The night lighting
  is an emissive/ambient approximation, not a validated lighting model, and its
  cost is not profiled.
- **Input:** Gate L uses synthetic winit events through `WindowEventSink`; there
  is no real OS pointer or HID device test.
- **GPU time/utilization:** unavailable; the optional `gpu-timer-query` feature
  is not enabled by the benchmark. The 60 fps target is unpaced.
- **AP:** the 30-minute finite regression is not handling-quality validation;
  the CLI's `# integrated flight: OK` still means finite, not stable.
- **Telemetry/documentation debt:** landing `stop_*` fields are unpopulated, the
  Gate K artifact carries a stale note, `scene/lighting.rs` module comments still
  say no shadow pass is implemented while the GPU backend has one, and
  `INSTALLATION.md` / `USER_GUIDE.md` predate the GUI.
- **Release engineering:** no wave-7 commit, tag, version bump or package. The
  manifest remains 0.1.0; the published tag `v0.2.0-phase4` points at `87defd2`
  and excludes wave 7; there is no `v0.3.0` tag or 0.3.0 package.

## 11. Wave 8 addendum (2026-12-05, measured) — input identities, parametric approach, night profile

Snapshot: the wave-8 working tree on top of the wave-7 commit `fd308bb`. All
numbers below were produced by the commands shown on this tree.

| Check | Command | Result |
|---|---|---|
| Workspace suite | `cargo test --workspace` | **608 passed / 0 failed / 4 ignored** (68 test-result groups) |
| Phase-4 gates | `./scripts/acceptance_phase4.sh` | **PASS** — Gates A, B, C, D software, D window, E, H, I, I GPU upload, J, K, K GUI window, L and **M** all PASS; **657 passed / 0 failed / 4 ignored** summed across recorded runs; **0** gate command failures |
| Input identities | `cargo test -p input-audio --test winit_to_cockpit_actions -- --nocapture` | **8 passed / 0 failed** — OS-shaped winit cursor/mouse/wheel/top-level events and winit/gilrs key/axis identities reach `CockpitAction` and `Cockpit`, replay deterministically, and never write physics state |
| Approach controller | `cargo test -p a320-sim --bin a320-sim approach::tests -- --nocapture` | **8 passed / 0 failed** — includes ICAO/runway construction, selection and rejection, cross-track sign, no caller-state writes, plus the historical flare/command tests |
| Land regression | `cli_land_scenario_touches_down_and_stops` | PASS — real touchdown/stop telemetry retained; Gate K also PASS |
| Interface check | `tools/check_interfaces.sh` | PASS — frozen hashes, subsystem and unsafe policy |
| Feature check | `cargo check -p a320-sim --features gpu,audio` | PASS (warnings only) |
| Night scene profile | `cargo test --release --features gpu -p a320-sim --test performance -- --nocapture --test-threads=1` | **3 passed / 0 failed** — 120/120 frames; midnight **0** shadow passes, dusk **60**; frame avg **3162.5 µs** / p99 **22439.1 µs**; work avg **2966.0 µs**; GPU timestamps unavailable |

### 11.1 What wave 8 actually demonstrated

- **Input mapping is now proven end to end without hardware.** The test uses
  real winit `WindowEvent` values and the crate's winit/gilrs adapters, then
  runs `InputHub::poll_with_dt` and asserts the action stream. Keyboard events
  use `from_winit_key_parts` because winit 0.30 has no public `KeyEvent`
  constructor; that function is exactly what `from_winit_key_event` calls.
- **A real throttle bug was found and fixed.** The default config binds the
  first joystick's throttle axes; an absent joystick read `0.0` and overwrote
  keyboard throttle commands every frame. Absolute axes now override only when
  the device has reported that axis, and a present axis still wins.
- **The approach controller is reusable across shipped airports.** Frames come
  from `world` datasets and prime the frozen guidance with a synthetic on-axis
  fix state; the controller never writes caller physics. `new()` and the
  shipped `land` fixture are unchanged.
- **The night scene profile is real and bounded.** The benchmark presents 120
  real wgpu frames, splits them midnight/dusk, and verifies the shadow pass is
  skipped at midnight and submitted once per dusk frame.

### 11.2 Caveats after wave 8

- APPR is still a NavState surrogate; the new frame API is not approach-procedure
  validation and there is no certified ILS/autoland.
- Input is adapter-level proof, not a physical HID device, live event loop or
  window keyboard event.
- The night profile is one KSFO scene on one Intel UHD host at 320x240; GPU
  timestamps/utilization are unavailable and no photometric or smoothness claim
  is made.
- The manifest stays 0.1.0; no `v0.3.0` tag or package exists. Wave 8 is
  republished under the rolling `v0.2.0-phase4` tag.

## 12. Wave 9 addendum (2026-12-06, measured) — four-airport landings and GPU timestamps

Wave 9 runs on top of wave-8 commit `87b2a2b`. It closes the "land only at
KSFO" limitation with measured multi-airport runs and enables the optional GPU
timestamp path. It found and fixed two real sign errors in the terrain /
altitude plumbing; both are bug fixes, not new flight models.

### 12.1 Commands run and exact outcomes

| Check | Command | Result |
|---|---|---|
| Workspace suite | `cargo test --workspace` | **611 passed / 0 failed / 4 ignored** |
| C++ native suite | `ctest` in `target/cpp-tests` | **6/6 PASS** (including the corrected ground-contact elevation case) |
| Interfaces | `tools/check_interfaces.sh` | PASS — 14 frozen hashes, subsystem and unsafe policy |
| Phase-4 gates | `./scripts/acceptance_phase4.sh` | **PASS** — Gates A–N; **665 passed / 0 failed / 4 ignored** summed across recorded runs; **0** gate command failures |
| Gate N landings | `gate_n_multi_airport` | **4 passed / 0 failed** — KSFO 10L, EGLL 27R, LFPG 26R, KSEA 34R |
| Gate N GPU time | `gate_n_gpu_time` | **1 passed / 0 failed** — `gpu.timer_available = true`, **MEASURED** |

### 12.2 Measured four-airport landings

| Airport / end | Runway | Touchdown sink | Peak cross-track | Touchdown distance | Stop distance | Contact |
|---|---|---|---|---|---|---|
| KSFO 10L | 3618 m / 118.0° | 1.865 m/s | 2.697 m | 2063.8 m | 681.6 m | mains (`contact=6`) |
| EGLL 27R | 3901 m / 270.0° | 0.835 m/s | 0.028 m | 2029.6 m | 564.3 m | mains |
| LFPG 26R | 4215 m / 265.0° | 1.170 m/s | 0.505 m | 1885.9 m | 576.0 m | mains |
| KSEA 34R | 3627 m / 0.0° | 2.052 m/s | 5.164 m | 1354.6 m | 637.9 m | mains |

All four stop on the modelled runway. The demonstrator flares early and floats,
so touchdown is **1355–2064 m past the threshold** rather than at a normal
aiming point; the runs are within each runway, but this is not a normal landing
profile. These are engineering-guidance results on a flat terrain platform at
field elevation; they are not approach-procedure, obstacle-clearance, ILS or
autoland validation.

### 12.3 Bugs found and fixed

- **Ground contact used the elevation with the wrong sign.**
  `cpp/ground_physics/src/ground.cpp` set `ground_z = +ground_elevation_m`,
  treating a height above the datum as a down-positive NED coordinate. Every
  other consumer (`flight_model` AGL, instruments, autoflight, the world
  assertion and `parked()`) treats it as positive up. At LFPG the contact plane
  was 239 m too low, so the aircraft flared correctly, then fell through the
  visual surface and recorded a ~26 m/s "touchdown"; at KSFO (3.96 m) the error
  was small enough to hide. Fixed to `ground_z = -ground_elevation_m` and the
  native contact-test helper was aligned with the documented convention.
- **Radio altitude added the field elevation.** `radio_altitude_m` used
  `-z + elevation - gear`, inflating RA by twice the field elevation and
  preventing the guidance from ever capturing at LFPG/KSEA. Now
  `-z - elevation - gear`.
- **The approach fix was downwind of the threshold.** `from_end` and
  `setup_land_sim_for` now place the fix at `-distance * heading_direction` with
  velocity toward the threshold, and pass the field elevation
  (`airport_elevation_m`) to the primer so priming and the terrain platform use
  the same reference.

### 12.4 GPU timestamp measurement (optional feature)

`--features "gpu,rendering/gpu-timer-query"` enables real Vulkan
`TIMESTAMP_QUERY` readbacks without touching the frozen app manifest. The
direct Gate N run reported **117/120** completed readbacks, main-colour-pass
average **20.428 µs**, p99 **67.332 µs**, midnight **17.477 µs** (n=57) and
dusk **23.231 µs** (n=60). The clean-room run on commit `207a386` measured
**32.524 µs** / **101.501 µs**, and across four runs the average ranged
16.6–32.5 µs, so short-run variance is material; see
`docs/development/GPU_TIMING_WAVE9.md`.

### 12.5 Caveats that remain explicit after wave 9

- Multi-airport guidance is still a surrogate: no STAR/IAP, obstacle, terrain or
  certified ILS/autoland validation. APPR remains a NavState surrogate.
- The terrain is a flat platform at field elevation; runway threshold elevation
  and field elevation differ by ~23 m at LFPG, so touchdown distances are
  measured from the flat-platform threshold, not a surveyed profile.
- GPU timestamps cover only the main colour pass on one Intel UHD/Vulkan host at
  320x240; the shadow pass is not timed and GPU utilization remains unavailable.
- Clean-room verification passed all four stages on commit `207a386` (611
  workspace tests, 6/6 CTest, Gates A–N with 665 outcomes and 0 failures);
  the wave-9 package smoke test verifies 104 checksummed files and all five
  headless CLI commands. Transcripts: `cleanroom_207a386.txt`,
  `package_smoke_wave9.txt`.
- The frozen CLI `help` text does not list the working `land` subcommand.
- The manifest stays 0.1.0; wave 9 is republished under the rolling
  `v0.2.0-phase4` tag, with no `v0.3.0` tag or 0.3.0 package.
