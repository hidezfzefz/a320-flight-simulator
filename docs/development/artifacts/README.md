# Phase 4 acceptance telemetry artifacts (TEAM E / ROLE 1)

All files in this directory are produced by the runnable gates in
`rust/app/tests/gates_*.rs` and by `scripts/acceptance_phase4.sh`. They are
**simulation outputs**, not flight-test data. Every value is traceable to the
`AircraftState` snapshot that produced it.

| Artifact | Gate | Contents |
|---|---|---|
| `gate_a_click_to_fbw.csv` | A | Pointer-click action → cockpit controls → FBW surface commands (per step). |
| `gate_a_integrated_fbw.csv` | A | Integrated `Simulator` forward path; baseline / commanded / reversed surface commands. |
| `gate_a_engine_start_actions.csv` | A | Overhead selector actions → N1 / engine-running state. |
| `gate_b_taxi_takeoff.csv` | B | Taxi, brake and takeoff phase telemetry. |
| `gate_b_taxi_takeoff_phases.txt` | B | Measured taxi distance, stop speed, liftoff time/IAS. |
| `gate_b_climb_turn_descent.csv` | B | Climb / banked turn / descent phase telemetry. |
| `gate_b_climb_turn_descent_phases.txt` | B | Altitude gains/losses, heading delta, maximum bank. |
| `gate_c_landing.csv` | C | Approach → flare → touchdown → rollout telemetry. |
| `gate_c_landing_phases.txt` | C | Flare sink-rate change, touchdown sink/centreline, stopping distance. |
| `gate_d_display_capability.txt` | D | Honest display/backend capability report (never a pass claim). |
| `gate_d_software_scene.txt` | D | State-derived software text scene; explicitly **not** a GPU window. |
| `gate_d_gpu_window.txt` | D | Only written when the ignored GPU window test actually runs and passes. |
| `gate_e_cockpit_systems.csv` | E | Cockpit action → owned subsystem field agreement. |
| `gate_e_state_agreement.txt` | E | Instrument data, renderer frame and shared state cross-check. |
| `gate_e_state_change_consistency.csv` | E | Two snapshots and their matching instrument/renderer outputs. |
| `phase4_acceptance_summary.txt` | all | Script summary: per-gate results, ignored test reasons, totals. |
| `gate_*.log` | all | Full stdout/stderr of each gate command. |

## Honesty notes

- The GPU window test is `#[ignore]`d with an explicit reason. A stub backend
  returning `NotImplemented`, or an ASCII renderer, is **never** counted as a
  window pass. The script only changes the Gate D label to `PASSED` after the
  ignored test actually ran and returned success.
- Gate B's "pilot" issues only `CockpitAction`s; it never writes flight-control
  state and never calls an app demo/trim helper.
- Gate C's guidance mirrors the role-7 controller contract
  (`command(&AircraftState) -> CockpitAction`). Contact, braking and stopping
  come from the physical model, not from a scripted position change.
