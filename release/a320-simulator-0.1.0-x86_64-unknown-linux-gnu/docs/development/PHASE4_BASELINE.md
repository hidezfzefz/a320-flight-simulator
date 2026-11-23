# Phase 4 baseline preservation record

Recorded before any Phase 4 implementation began.

- Acceptance suite: `./scripts/acceptance.sh` — **PASS** (exit 0).
- Full raw output: `docs/development/ACCEPTANCE_BASELINE.log` (565 lines).
- Rust tests: **262 passed, 0 failed**; C++ CTest: **6 passed, 0 failed**.
- Interface check: `tools/check_interfaces.sh` — PASS.
- Git commit: `7ace958ac1fac6e4e3d27a4515c55f4c4b5d032d`
- Tag: `v0.1.0-core` (annotated, "Working core milestone before Phase 4").
- Working tree at tagging: clean (0 modified files).
- Release package: `release/a320-simulator-0.1.0-x86_64-unknown-linux-gnu/`
  (26 checksummed files; `sha256sum -c SHA256SUMS` verified).
- No physics parameter was changed to make an acceptance test pass.

## Known limitations carried into Phase 4
See `docs/LIMITATIONS.md` §3.9: no 3D renderer, no real user input, no
approach/landing scenario, experimental AP with roll/yaw instability, app-level
demo controllers explicitly not aircraft systems.

## Orchestration note
Up to 10 nodeterm stations were opened for Phase 4 work, arranged into two
labelled groups ("A320 Phase 4 - Teams A-D" and "A320 Phase 4 - Team E").
Convio team creation was attempted but refused: the account already has 5
open teams and no tool is available to enumerate or finish them. The
`PHASE4_INTERFACES.md` contract was broadcast to all 10 stations.
