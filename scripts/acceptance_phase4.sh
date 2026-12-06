#!/usr/bin/env bash
# Phase 4 acceptance gates A-E, G-N -- TEAM E / ROLE 1.
# (Gate F is intentionally absent; gate letters follow the milestone board.)
#
# Runs the real thing and reports REAL results. It does not turn a skipped
# test into a pass: Gate D's GPU window proof is only executed when an
# interactive display, a real wgpu/winit backend and a bounded window self-test
# (rendering::app::run_window_test + its Gate D test) all exist. Otherwise the
# script prints an explicit IGNORED line with the real reason. A stub renderer,
# an ASCII text scene or an unbounded GUI loop is never accepted as a pass.
#
# Telemetry/logs: docs/development/artifacts/
# Usage: ./scripts/acceptance_phase4.sh

set -uo pipefail
cd "$(dirname "$0")/.." || exit 2

ARTIFACTS="docs/development/artifacts"
mkdir -p "$ARTIFACTS"
SUMMARY="$ARTIFACTS/phase4_acceptance_summary.txt"
: > "$SUMMARY"

PASS_TOTAL=0
FAIL_TOTAL=0
IGNORED_TOTAL=0
GATE_FAILURES=0

log() { printf '%s\n' "$*" | tee -a "$SUMMARY"; }

# Sum "test result: ok. N passed; M failed; K ignored" lines in a log file.
# Prints "passed failed ignored" on one line.
sum_test_results() {
    awk '
        /test result:/ {
            for (i = 1; i < NF; i++) {
                if ($i ~ /^[0-9]+$/) {
                    if ($(i+1) == "passed;")  p += $i
                    if ($(i+1) == "failed;")  f += $i
                    if ($(i+1) == "ignored;") g += $i
                }
            }
        }
        END { printf "%d %d %d\n", p+0, f+0, g+0 }
    ' "$1"
}

# Run one gate command, capture its full output as an artifact, and record the
# authoritative exit status (PIPESTATUS, not tee's status).
run_recorded() {
    local gate="$1" label="$2"
    local logfile="$ARTIFACTS/$gate.log"
    shift 2
    log ""
    log "=== $gate: $label ==="
    log "\$ $*"
    "$@" 2>&1 | tee "$logfile"
    local rc=${PIPESTATUS[0]}
    local counts passed failed ignored
    counts=$(sum_test_results "$logfile")
    read -r passed failed ignored <<< "$counts"
    PASS_TOTAL=$((PASS_TOTAL + passed))
    FAIL_TOTAL=$((FAIL_TOTAL + failed))
    IGNORED_TOTAL=$((IGNORED_TOTAL + ignored))
    if [[ $rc -eq 0 && $failed -eq 0 ]]; then
        log "RESULT $gate: PASS (exit=$rc; rust tests $passed passed / $failed failed / $ignored ignored)"
    else
        log "RESULT $gate: FAIL (exit=$rc; rust tests $passed passed / $failed failed / $ignored ignored)"
        GATE_FAILURES=$((GATE_FAILURES + 1))
    fi
    return 0
}

# Gate D capability detection -------------------------------------------------
display_available() {
    [[ -n "${DISPLAY:-}" || -n "${WAYLAND_DISPLAY:-}" ]] || return 1
    if compgen -G '/tmp/.X11-unix/X*' > /dev/null; then return 0; fi
    if [[ -n "${WAYLAND_DISPLAY:-}" && -S "${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/${WAYLAND_DISPLAY}" ]]; then
        return 0
    fi
    return 1
}

gpu_backend_real() {
    # The real backend is `rust/rendering/src/backend/` (wgpu + winit).
    # `gpu_backend.rs` is the deliberately retained legacy stub used by the
    # default build's contract test; its "not implemented" text must NOT be
    # used to deny the existence of the real feature-gated backend.
    [[ -f rust/rendering/src/backend/event_loop.rs ]] || return 1
    grep -q 'run_window' rust/rendering/src/backend/event_loop.rs || return 1
    grep -Eq '^[[:space:]]*wgpu[[:space:]]*=' rust/rendering/Cargo.toml || return 1
    grep -Eq '^[[:space:]]*winit[[:space:]]*=' rust/rendering/Cargo.toml || return 1
    return 0
}

# A real backend alone is not enough: the window must be reachable through a
# bounded, self-terminating entry point *and* an actual Gate D test that calls
# it. The legacy GpuRenderer stub or the unbounded interactive GUI loop must
# never satisfy this check.
gpu_feature_wired() {
    grep -Eq '^gpu[[:space:]]*=[[:space:]]*\["rendering/gpu"' rust/app/Cargo.toml || return 1
    return 0
}

window_test_source_exists() {
    grep -q 'pub fn run_window_test' rust/rendering/src/app.rs || return 1
    grep -q 'pub struct WindowTestReport' rust/rendering/src/app.rs || return 1
    grep -q 'pub fn run_bounded_window' rust/rendering/src/backend/event_loop.rs || return 1
    grep -q 'fn gate_d_gpu_bounded_window_presents_frames' rust/app/tests/gates_d_renderer.rs || return 1
    grep -q 'run_window_test_with_source' rust/app/tests/gates_d_renderer.rs || return 1
    # The old stub-based "window" proof must be gone, not merely ignored.
    if grep -q 'gate_d_gpu_backend_creates_real_window_and_presents_scene' rust/app/tests/gates_d_renderer.rs; then
        return 1
    fi
    return 0
}

log "A320 Phase 4 acceptance gates A-E and G"
log "Started (UTC): $(date -u '+%Y-%m-%dT%H:%M:%SZ')"
log "Host: $(uname -srm)"
log "Artifacts: $ARTIFACTS/"

# ---------------------------------------------------------------------------
log ""
log "=== Gate G: baseline suite (acceptance.sh + interface check) ==="
run_recorded gate_g_baseline "full baseline acceptance (build, workspace tests, C++ CTest, scenarios)" \
    ./scripts/acceptance.sh
if tools/check_interfaces.sh > "$ARTIFACTS/gate_g_interfaces.log" 2>&1; then
    log "RESULT gate_g_interfaces: PASS (frozen hashes + subsystem + unsafe policy)"
else
    log "RESULT gate_g_interfaces: FAIL (see gate_g_interfaces.log)"
    GATE_FAILURES=$((GATE_FAILURES + 1))
fi

# ---------------------------------------------------------------------------
run_recorded gate_a "real user inputs change state through FBW" \
    cargo test -p a320-sim --test gates_a_fbw -- --nocapture
run_recorded gate_b "manual taxi/takeoff/climb/turn/descent, no scripted flight-control intervention" \
    cargo test -p a320-sim --test gates_b_manual_flight -- --nocapture
run_recorded gate_c "approach / flare / touchdown / rollout" \
    cargo test -p a320-sim --test gates_c_landing -- --nocapture
run_recorded gate_d_software "renderer produces a state-derived scene (software backend; NOT a window)" \
    cargo test -p a320-sim --test gates_d_renderer -- --nocapture

# Gate D window: never claimed as a pass unless actually executed and passed.
log ""
log "=== Gate D: GPU window decision ==="
WINDOW_DECISION="IGNORED"
REASON=""
if ! display_available; then
    REASON="no interactive display reachable by the test process"
elif ! gpu_backend_real; then
    REASON="no real wgpu/winit window backend integrated (stub/NotImplemented renderers are not a pass)"
elif ! gpu_feature_wired; then
    REASON="the a320-sim 'gpu' feature does not forward rendering/gpu; the bounded test cannot be compiled"
elif ! window_test_source_exists; then
    REASON="no bounded window self-test entry point + Gate D test found (stub or unbounded GUI loop is not proof)"
fi

if [[ -z "$REASON" ]]; then
    log "Display, real backend, gpu feature and bounded self-test all present: executing the bounded window test."
    run_recorded gate_d_window "bounded GPU window proof (N=3, 320x240, --features gpu; real wgpu frames)" \
        cargo test -p a320-sim --features gpu --test gates_d_renderer \
        gate_d_gpu_bounded_window_presents_frames -- --exact --nocapture
    # Only a genuinely executed, passing window test may change this label.
    if grep -q '^RESULT gate_d_window: PASS' "$SUMMARY"; then
        WINDOW_DECISION="PASSED"
    else
        WINDOW_DECISION="FAILED"
    fi
else
    log "RESULT gate_d_window: IGNORED -- reason: $REASON"
    log "  No pass is claimed without running the bounded GPU window self-test."
fi

run_recorded gate_e "cockpit / systems / renderer agree on shared state" \
    cargo test -p a320-sim --test gates_e_state_agreement -- --nocapture

# Gate H (new wave): the Rust test binary always runs; its telemetry artifacts
# decide which areas are real passes and which have not landed yet. An IGNORED
# area is never reported as a pass.
run_recorded gate_h_tests "Gate H new-wave tests (audio events, UI flow, cockpit raster probe, second airport)" \
    cargo test -p a320-sim --test gates_h_new_wave -- --nocapture

log ""
log "=== Gate H: new-wave decision (artifact-based) ==="
H_DECISION="IGNORED"
H_REASONS=""
if grep -q '^RESULT gate_h_tests: FAIL' "$SUMMARY"; then
    H_DECISION="FAILED"
else
    for area in audio_events ui_flow cockpit_raster second_airport; do
        artifact="$ARTIFACTS/gate_h_$area.txt"
        if [[ ! -f "$artifact" ]]; then
            H_REASONS="$H_REASONS $area:no-artifact"
        elif grep -q '^STATUS: IGNORED' "$artifact"; then
            reason=$(grep '^REASON:' "$artifact" | head -1 | sed 's/^REASON: //')
            H_REASONS="$H_REASONS $area:$reason"
        elif ! grep -q '^STATUS: PASS' "$artifact"; then
            H_REASONS="$H_REASONS $area:unrecognised-status"
        fi
    done
    if [[ -n "$H_REASONS" ]]; then
        H_DECISION="IGNORED"
        log "RESULT gate_h: IGNORED -- reasons:$H_REASONS"
    else
        H_DECISION="PASSED"
        log "RESULT gate_h: PASSED (audio events, UI flow, cockpit raster, second airport all verified)"
    fi
fi
log "Gate H: $H_DECISION"

# ---------------------------------------------------------------------------
# Gate I (wave 2): GPU cockpit raster upload, APPR mode capture, audio-state
# update. The default-feature run covers the CPU upload contract, the FCU latch
# capture path and the state->audio event pipeline. The GPU half uses only pure
# helpers (no device, no window) so it is safe on headless CI; like Gate D's
# window, it is only recorded when a real wgpu backend and feature wiring exist.
run_recorded gate_i "Gate I wave-2 capabilities (raster upload contract, APPR capture, audio state update)" \
    cargo test -p a320-sim --test gates_i_wave2 -- --nocapture

log ""
log "=== Gate I: GPU cockpit raster upload (pure helper, --features gpu) ==="
GPU_UPLOAD_DECISION="IGNORED"
if ! gpu_backend_real || ! gpu_feature_wired; then
    log "RESULT gate_i_gpu_upload: IGNORED -- reason: no real wgpu/winit backend or gpu feature wiring"
elif grep -q 'pub fn rasterize_screen_upload' rust/rendering/src/backend/cockpit_textures.rs \
     && grep -q 'fn gate_i_gpu_cockpit_textures_upload_pipeline_is_headless_verified' rust/app/tests/gates_i_wave2.rs; then
    run_recorded gate_i_gpu_upload "A1 cockpit screen upload helper (CPU path, --features gpu; no device)" \
        cargo test -p a320-sim --features gpu --test gates_i_wave2 -- --nocapture
    if grep -q '^RESULT gate_i_gpu_upload: PASS' "$SUMMARY"; then
        GPU_UPLOAD_DECISION="PASSED"
    else
        GPU_UPLOAD_DECISION="FAILED"
    fi
else
    log "RESULT gate_i_gpu_upload: IGNORED -- reason: no public raster->upload helper / Gate I GPU test found"
fi

log ""
log "=== Gate I: artifact-based decision (never a silent pass) ==="
I_DECISION="IGNORED"
I_REASONS=""
if grep -q '^RESULT gate_i: FAIL' "$SUMMARY"; then
    I_DECISION="FAILED"
else
    for area in raster_upload_contract appr_mode_capture audio_state_update; do
        artifact="$ARTIFACTS/gate_i_$area.txt"
        if [[ ! -f "$artifact" ]]; then
            I_REASONS="$I_REASONS $area:no-artifact"
        elif ! grep -q '^STATUS: PASS' "$artifact"; then
            I_REASONS="$I_REASONS $area:no-pass-status"
        fi
    done
    if [[ -n "$I_REASONS" ]]; then
        I_DECISION="IGNORED"
        log "RESULT gate_i: IGNORED -- reasons:$I_REASONS"
    else
        I_DECISION="PASSED"
        log "RESULT gate_i: PASSED (raster upload contract, APPR capture, audio state update)"
    fi
fi
log "Gate I: $I_DECISION; GPU upload helper: $GPU_UPLOAD_DECISION (pure CPU path; real Queue::write_texture needs a device and is not claimed here)"

# ---------------------------------------------------------------------------
# Gate J (wave 4): menu click-to-setup flow, APPR capture telemetry and the
# third-airport dataset. The third-airport area self-upgrades when a dataset
# lands; until then its artifact says IGNORED and the decision never says PASS.
run_recorded gate_j "Gate J wave-4 capabilities (menu click setup, APPR capture telemetry, third airport)" \
    cargo test -p a320-sim --test gates_j_wave4 -- --nocapture

log ""
log "=== Gate J: artifact-based decision (never a silent pass) ==="
J_DECISION="IGNORED"
J_REASONS=""
if grep -q '^RESULT gate_j: FAIL' "$SUMMARY"; then
    J_DECISION="FAILED"
else
    for pair in menu_click_setup:gate_j_menu_click_setup.txt \
                appr_capture_telemetry:gate_j_appr_capture_telemetry.csv \
                third_airport:gate_j_third_airport.txt; do
        area="${pair%%:*}"
        artifact="$ARTIFACTS/${pair#*:}"
        if [[ ! -f "$artifact" ]]; then
            J_REASONS="$J_REASONS $area:no-artifact"
        elif grep -q '^STATUS: IGNORED' "$artifact"; then
            reason=$(grep '^REASON:' "$artifact" | head -1 | sed 's/^REASON: //')
            J_REASONS="$J_REASONS $area:$reason"
        elif ! grep -q '^STATUS: PASS' "$artifact"; then
            J_REASONS="$J_REASONS $area:unrecognised-status"
        fi
    done
    if [[ -n "$J_REASONS" ]]; then
        J_DECISION="IGNORED"
        log "RESULT gate_j: IGNORED -- reasons:$J_REASONS"
    else
        J_DECISION="PASSED"
        log "RESULT gate_j: PASSED (menu click setup, APPR capture telemetry, third airport dataset)"
    fi
fi
log "Gate J: $J_DECISION"

# ---------------------------------------------------------------------------
# Gate K (wave 5): real GUI menu click-through, production land CLI and the
# fourth-airport dataset. The window half is honest like Gate D: it is only
# recorded when a display, a real backend and the bounded test exist; otherwise
# its artifact is absent and the decision says IGNORED, never a silent pass.
run_recorded gate_k "Gate K wave-5 capabilities (land CLI, fourth airport dataset)" \
    cargo test -p a320-sim --test gates_k_wave5 -- --nocapture

log ""
log "=== Gate K: GUI menu click-through window decision ==="
K_WINDOW_DECISION="IGNORED"
if ! display_available || ! gpu_backend_real || ! gpu_feature_wired; then
    log "RESULT gate_k_gui_window: IGNORED -- reason: no display / real wgpu backend / gpu feature wiring"
elif ! grep -q 'fn gate_k_gpu_menu_click_through_bounded_window' rust/app/tests/gates_k_wave5.rs; then
    log "RESULT gate_k_gui_window: IGNORED -- reason: no bounded menu-click window test found"
else
    run_recorded gate_k_gui_window "bounded winit/wgpu window with synthetic menu clicks (12 real frames)" \
        cargo test -p a320-sim --features gpu --test gates_k_wave5 \
        gate_k_gpu_menu_click_through_bounded_window -- --exact --nocapture
    if grep -q '^RESULT gate_k_gui_window: PASS' "$SUMMARY"; then
        K_WINDOW_DECISION="PASSED"
    else
        K_WINDOW_DECISION="FAILED"
    fi
fi

log ""
log "=== Gate K: artifact-based decision (never a silent pass) ==="
K_DECISION="IGNORED"
K_REASONS=""
if grep -q '^RESULT gate_k: FAIL' "$SUMMARY" || [[ $K_WINDOW_DECISION == "FAILED" ]]; then
    K_DECISION="FAILED"
else
    for pair in gui_menu_click_through:gate_k_gui_menu_click_through.txt \
                land_cli:gate_k_land_cli.txt \
                fourth_airport:gate_k_fourth_airport.txt; do
        area="${pair%%:*}"
        artifact="$ARTIFACTS/${pair#*:}"
        if [[ ! -f "$artifact" ]]; then
            reason="no-artifact (window run requires a display)"
            [[ "$area" == "land_cli" || "$area" == "fourth_airport" ]] && reason="no-artifact"
            K_REASONS="$K_REASONS $area:$reason"
        elif grep -q '^STATUS: IGNORED' "$artifact"; then
            reason=$(grep '^REASON:' "$artifact" | head -1 | sed 's/^REASON: //')
            K_REASONS="$K_REASONS $area:$reason"
        elif ! grep -q '^STATUS: PASS' "$artifact"; then
            K_REASONS="$K_REASONS $area:unrecognised-status"
        fi
    done
    if [[ -n "$K_REASONS" ]]; then
        K_DECISION="IGNORED"
        log "RESULT gate_k: IGNORED -- reasons:$K_REASONS"
    else
        K_DECISION="PASSED"
        log "RESULT gate_k: PASSED (GUI menu click-through, land CLI, fourth airport dataset)"
    fi
fi
log "Gate K: $K_DECISION; GUI click-through window: $K_WINDOW_DECISION"

# ---------------------------------------------------------------------------
# Gate L (GUI path): a bounded winit/wgpu window driven by synthetic winit
# CursorMoved + MouseInput events through the WindowEventSink trait. The test
# self-records IGNORED on a headless host, so it is safe in the unattended CI
# workspace run; only a display host can produce a PASS artifact.
log ""
log "=== Gate L: bounded winit sink menu click-through ==="
L_DECISION="IGNORED"
if ! display_available || ! gpu_backend_real || ! gpu_feature_wired; then
    log "RESULT gate_l: IGNORED -- reason: no display / real wgpu backend / gpu feature wiring"
elif ! grep -q 'fn gate_l_gpu_window_winit_sink_menu_click_through' rust/app/tests/gates_l_gui_sink.rs; then
    log "RESULT gate_l: IGNORED -- reason: no bounded winit-sink menu test found"
else
    run_recorded gate_l "bounded wgpu window; synthetic winit CursorMoved/MouseInput through WindowEventSink" \
        cargo test -p a320-sim --features gpu --test gates_l_gui_sink -- --nocapture
    artifact="$ARTIFACTS/gate_l_gui_sink.txt"
    if grep -q '^RESULT gate_l: FAIL' "$SUMMARY"; then
        L_DECISION="FAILED"
        log "RESULT gate_l: FAILED (test command failed)"
    elif [[ ! -f "$artifact" ]]; then
        log "RESULT gate_l: IGNORED -- reason: no gate artifact was written"
    elif grep -q '^STATUS: IGNORED' "$artifact"; then
        reason=$(grep '^REASON:' "$artifact" | head -1 | sed 's/^REASON: //')
        log "RESULT gate_l: IGNORED -- reason: $reason"
    elif grep -q '^STATUS: PASS' "$artifact"; then
        L_DECISION="PASSED"
        log "RESULT gate_l: PASSED (synthetic winit events through WindowEventSink reached Simulation)"
    else
        log "RESULT gate_l: IGNORED -- reason: unrecognised artifact status"
    fi
fi
log "Gate L: $L_DECISION"

# ---------------------------------------------------------------------------
# Gate M (wave 8): hardware-free proof that OS-shaped winit/gilrs input
# identities reach `CockpitAction` through the real `InputHub`, and that the
# approach controller can be built from shipped airport/runway datasets. Both
# are deterministic and need no window, device or display, so they run on every
# host; the winit key-event limitation is documented in the test module.
log ""
log "=== Gate M: winit/gilrs input identities -> cockpit actions ==="
run_recorded gate_m_input "winit/gilrs identities -> InputHub -> CockpitAction (no window/device)" \
    cargo test -p input-audio --test winit_to_cockpit_actions -- --nocapture
run_recorded gate_m_approach "airport/runway-parametric approach controller (shipped datasets)" \
    cargo test -p a320-sim --bin a320-sim approach::tests -- --nocapture

M_DECISION="PASSED"
if grep -q '^RESULT gate_m_input: FAIL' "$SUMMARY" \
   || grep -q '^RESULT gate_m_approach: FAIL' "$SUMMARY"; then
    M_DECISION="FAILED"
fi
log "Gate M: $M_DECISION (input identities and airport-parametric approach controller)"

# ---------------------------------------------------------------------------
# Gate N (wave 9): full approach/landing evidence at multiple shipped airports,
# and (only when the host can provide it) real GPU render-pass timestamps.
# The multi-airport test is deterministic and needs no display. The GPU half is
# honestly IGNORED when the feature is not wired, no display exists, or the
# adapter cannot return completed timestamp readbacks.
log ""
log "=== Gate N: multi-airport landings ==="
run_recorded gate_n_multi_airport "production approach/landing at shipped airports" \
    cargo test -p a320-sim --bin a320-sim cli_scenario_tests -- --nocapture

log ""
log "=== Gate N: optional GPU timestamp capability ==="
N_GPU_DECISION="IGNORED"
if ! display_available || ! gpu_backend_real || ! gpu_feature_wired; then
    log "RESULT gate_n_gpu_time: IGNORED -- reason: no display / real wgpu backend / gpu feature wiring"
elif ! grep -Eq '^gpu-timer-query[[:space:]]*=' rust/rendering/Cargo.toml; then
    log "RESULT gate_n_gpu_time: IGNORED -- reason: rendering crate has no gpu-timer-query feature"
else
    run_recorded gate_n_gpu_time "real GPU scene profile with render-pass timestamp queries" \
        cargo test --release --features "gpu,rendering/gpu-timer-query" -p a320-sim --test performance \
        integrated_gpu_simulation_full_profile -- --exact --nocapture --test-threads=1
    artifact="$ARTIFACTS/gate_n_gpu_time.log"
    if grep -q '^RESULT gate_n_gpu_time: FAIL' "$SUMMARY"; then
        N_GPU_DECISION="FAILED"
    elif [[ -f "$artifact" ]] \
         && grep -q 'gpu.timer_available *= *true' "$artifact" \
         && grep -q 'gpu.time.status *= *available' "$artifact"; then
        N_GPU_DECISION="MEASURED"
        log "GPU timestamps: measured on this adapter (see gate_n_gpu_time.log)"
    else
        N_GPU_DECISION="UNAVAILABLE"
        log "GPU timestamps: UNAVAILABLE on this adapter/device (test passed; no figure claimed)"
    fi
fi

N_DECISION="PASSED"
if grep -q '^RESULT gate_n_multi_airport: FAIL' "$SUMMARY" || [[ "$N_GPU_DECISION" == "FAILED" ]]; then
    N_DECISION="FAILED"
fi
log "Gate N: $N_DECISION (multi-airport landings; GPU timestamps: $N_GPU_DECISION)"

# ---------------------------------------------------------------------------
log ""
log "=== Ignored tests (with reasons from source) ==="
grep -h -A1 '#\[ignore' rust/app/tests/gates_*.rs 2>/dev/null | tee -a "$SUMMARY" || true

log ""
log "=== Totals ==="
log "Rust/CTest test outcomes counted across all recorded runs: $PASS_TOTAL passed / $FAIL_TOTAL failed / $IGNORED_TOTAL ignored (ignored counted here only where a harness reported them)."
log "Gate command failures: $GATE_FAILURES"
log "Gate D window: $WINDOW_DECISION"
log "Gate H new wave: $H_DECISION"
log "Gate I wave 2: $I_DECISION"
log "Gate I GPU upload helper: $GPU_UPLOAD_DECISION"
log "Gate J wave 4: $J_DECISION"
log "Gate K wave 5: $K_DECISION"
log "Gate K GUI click-through window: $K_WINDOW_DECISION"
log "Gate L GUI winit sink: $L_DECISION"
log "Gate M wave 8: $M_DECISION"
log "Gate N wave 9: $N_DECISION (GPU timestamps: $N_GPU_DECISION)"
if [[ $GATE_FAILURES -eq 0 && $FAIL_TOTAL -eq 0 ]]; then
    log "PHASE 4 ACCEPTANCE: PASS"
else
    log "PHASE 4 ACCEPTANCE: FAIL"
fi
log "Finished (UTC): $(date -u '+%Y-%m-%dT%H:%M:%SZ')"

cat "$SUMMARY"
if [[ $GATE_FAILURES -ne 0 || $FAIL_TOTAL -ne 0 ]]; then
    exit 1
fi
exit 0
