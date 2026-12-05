//! Performance and resource-usage profiling for the A320 simulator.
//!
//! Three levels are measured, all runnable through Cargo. The first two are
//! the **Phase 4 headless** measurements and are kept unchanged/labelled as
//! such; the third is the **wave-7 GPU scene** measurement:
//!
//! 1. `average_step_time_is_under_50_microseconds` — the physics-only C ABI
//!    step cost (the original guard rail; unchanged). Phase 4, headless.
//! 2. `integrated_simulation_full_profile` — the COMPLETE integrated loop as
//!    shipped by `a320-sim fly --scenario flight`: cockpit command forwarding,
//!    every subsystem in the mandated order, the C++ 6-DOF step, instruments,
//!    audio and one software-HUD render. It reports average frame time, 1% low
//!    frame time / FPS, physics update time, integrated simulation update time,
//!    CPU usage, GPU usage (unavailable) and memory consumption, together with
//!    host details. Phase 4, headless: every `[perf]` line is a CPU-iteration
//!    figure, NOT a displayed frame rate.
//! 3. `integrated_gpu_simulation_full_profile` — **wave 7**, compiled only
//!    with `--features gpu`. It drives the real `Simulator` as the
//!    `FrameSource` of a real, bounded wgpu/winit window and installs the
//!    **real A2 `SceneParts`**: procedural texture atlas, night aerodrome
//!    emissive lights and the sun shadow hook. The frame source forces the
//!    *owned snapshot's* clock to solar midnight for the first half of the
//!    run (lights on, sun below horizon → shadow pass correctly skipped) and
//!    to 19:30 local solar time for the second half (lights still lit and sun
//!    above horizon → shadow pass submitted). It reports `[gpu-perf]` lines
//!    (displayed frame time, sim work, CPU, memory) and `[wave7-perf]` lines
//!    for scene evidence, shadow-pass counts and GPU time. Per-frame GPU time
//!    is recorded **only** when the optional `rendering/gpu-timer-query`
//!    feature is compiled in and the adapter/device actually expose
//!    `TIMESTAMP_QUERY`; otherwise GPU time and utilization are reported as
//!    unavailable, never invented. The timestamp covers the main colour pass
//!    only — the separate shadow depth pass is not timed by the backend.
//!
//! Run (from the repository root):
//!   cargo test -p a320-sim --test performance -- --nocapture --test-threads=1
//!   cargo test --release -p a320-sim --test performance -- --nocapture --test-threads=1
//!   cargo test --features gpu -p a320-sim --test performance -- --nocapture --test-threads=1
//!   cargo test --release --features gpu,rendering/gpu-timer-query -p a320-sim --test performance -- --nocapture --test-threads=1
//!
//! The C++ library is always built in Release mode by rust/ffi/build.rs; the
//! Rust orchestration follows the Cargo profile. `cfg!(debug_assertions)` is
//! printed so every reported number is tied to its profile.
//!
//! NOTE ON SCOPE (tests 1 and 2): those harnesses are headless. There is no
//! display, no vsync and no GPU backend (SoftwareRenderer is an ASCII HUD;
//! GpuRenderer is a stub). A "frame" there means one CPU loop iteration =
//! demonstrator controller + one 1/120 s fixed-step integrated update + one
//! ASCII HUD render. The resulting "FPS" is a CPU throughput figure, NOT
//! displayed frame rate. See docs/development/PERFORMANCE_PHASE4.md.
//!
//! Test 3 is different: a real window and real GPU submission are required;
//! if no display/adapter is reachable it fails loudly instead of pretending a
//! headless CPU iteration was a displayed frame. See
//! docs/development/PERFORMANCE_PHASE5.md (wave 6 baseline; this file now
//! measures the wave-7 scene path on top of it).

// The included orchestrator exposes methods this benchmark does not call.
#![allow(dead_code)]

mod common;

// The binary target has no [lib], so integration tests cannot import the
// orchestrator through `a320_sim`. Including the source as a module keeps this
// benchmark inside its owned path (this file) without touching frozen files.
#[path = "../src/simulation.rs"]
mod simulation;

use std::time::Instant;

use cockpit::CockpitAction;
use ui::{FlightSetup, StartMode};

/// Fixed physics step used by the application and all integration tests.
const DT: f64 = 1.0 / 120.0;

fn us(start: Instant, end: Instant) -> f64 {
    end.duration_since(start).as_secs_f64() * 1_000_000.0
}

/// Nearest-rank percentile of an already sorted slice (p in [0,1]).
fn percentile(sorted: &[f64], p: f64) -> f64 {
    assert!(!sorted.is_empty(), "percentile of empty sample");
    let idx = ((sorted.len() - 1) as f64 * p).round() as usize;
    sorted[idx]
}

fn mean(samples: &[f64]) -> f64 {
    samples.iter().sum::<f64>() / samples.len() as f64
}

// ---- Host / OS instrumentation (Linux /proc; unavailable elsewhere) --------

/// Process CPU time (utime + stime) in clock ticks, from /proc/self/stat.
fn process_cpu_ticks() -> Option<u64> {
    let text = std::fs::read_to_string("/proc/self/stat").ok()?;
    // Field 2 (comm) is parenthesised and may contain spaces; skip past the
    // final ')'. Remaining fields start at field 3 (state).
    let rest = text.rsplit_once(')')?.1;
    let f: Vec<&str> = rest.split_whitespace().collect();
    // field 14 = utime -> index 11; field 15 = stime -> index 12.
    let utime: u64 = f.get(11)?.parse().ok()?;
    let stime: u64 = f.get(12)?.parse().ok()?;
    Some(utime + stime)
}

fn clock_ticks_per_second() -> u64 {
    std::process::Command::new("getconf")
        .arg("CLK_TCK")
        .output()
        .ok()
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .and_then(|s| s.trim().parse().ok())
        .unwrap_or(100) // standard Linux USER_HZ on x86_64
}

fn proc_status_kib(key: &str) -> Option<u64> {
    let text = std::fs::read_to_string("/proc/self/status").ok()?;
    for line in text.lines() {
        if let Some(rest) = line.strip_prefix(key) {
            return rest.split_whitespace().next()?.parse().ok();
        }
    }
    None
}

/// (current RSS, peak RSS) in MiB from /proc/self/status.
fn memory_mib() -> (f64, f64) {
    let rss = proc_status_kib("VmRSS:").unwrap_or(0) as f64 / 1024.0;
    let peak = proc_status_kib("VmHWM:").unwrap_or(0) as f64 / 1024.0;
    (rss, peak)
}

fn host_details() -> (String, f64, usize, String) {
    let cpu = std::fs::read_to_string("/proc/cpuinfo")
        .ok()
        .and_then(|s| {
            s.lines()
                .find(|l| l.starts_with("model name"))
                .and_then(|l| l.split_once(':'))
                .map(|(_, v)| v.trim().to_string())
        })
        .unwrap_or_else(|| "unavailable".to_string());
    let mem_gib = std::fs::read_to_string("/proc/meminfo")
        .ok()
        .and_then(|s| {
            s.lines()
                .find(|l| l.starts_with("MemTotal:"))
                .and_then(|l| l.split_whitespace().nth(1))
                .and_then(|v| v.parse::<f64>().ok())
        })
        .map(|kib| kib / 1024.0 / 1024.0)
        .unwrap_or(f64::NAN);
    let cores = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1);
    let kernel = std::fs::read_to_string("/proc/version")
        .ok()
        .map(|s| s.split_whitespace().take(3).collect::<Vec<_>>().join(" "))
        .unwrap_or_else(|| "unavailable".to_string());
    (cpu, mem_gib, cores, kernel)
}

// ---- The shipped in-flight loop -------------------------------------------

/// Local copy of the quaternion->Euler helper used by the orchestrator.
fn quat_to_euler(q: &[f64; 4]) -> (f64, f64, f64) {
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    let r11 = 1.0 - 2.0 * (y * y + z * z);
    let r21 = 2.0 * (x * y + w * z);
    let r31 = 2.0 * (x * z - w * y);
    let r32 = 2.0 * (y * z + w * x);
    let r33 = 1.0 - 2.0 * (x * x + y * y);
    (
        r32.atan2(r33),
        (-r31).clamp(-1.0, 1.0).asin(),
        r21.atan2(r11),
    )
}

/// Exactly the per-step work of `Simulator::run_cruise_demo` (the default
/// controller for `fly --scenario flight`): an app-level damped pitch hold
/// applied through the documented cockpit-control channel. This controller is
/// a DEMONSTRATOR, not a simulated aircraft system or autopilot.
fn controller_step(sim: &mut simulation::Simulator) {
    let alt = sim.state.physics.altitude_m();
    let (_, theta, _) = quat_to_euler(&sim.state.physics.quat);
    let target_pitch = ((3000.0 - alt) / 400.0).clamp(-0.25, 0.25);
    let stick = ((target_pitch - theta) * 2.0 - sim.state.physics.pqr[1] * 0.6).clamp(-1.0, 1.0);
    sim.apply_action(CockpitAction::Sidestick {
        roll: 0.0,
        pitch: stick,
    })
    .expect("sidestick");
    sim.fbw.set_pitch_trim(0.0);
}

/// Physics-only cost: one raw a320_step (C++ 6-DOF core) with both engines up.
fn physics_update_us() -> f64 {
    let mut model = common::new_model();
    let mut state = common::parked();
    model.reset(&state).expect("reset");
    common::start_engines(&mut model);
    state.throttle = [1.0, 1.0];
    for _ in 0..1_000 {
        model.step(&mut state, DT).expect("physics warmup");
    }
    const STEPS: usize = 10_000;
    let start = Instant::now();
    for _ in 0..STEPS {
        model.step(&mut state, DT).expect("physics bench step");
    }
    start.elapsed().as_secs_f64() * 1_000_000.0 / STEPS as f64
}

#[test]
fn average_step_time_is_under_50_microseconds() {
    let mut model = common::new_model();
    let mut state = common::parked();
    model.reset(&state).expect("reset");
    common::start_engines(&mut model);
    state.throttle = [1.0, 1.0];

    // Warm up caches / lazy initialisation; not included in the measurement.
    for _ in 0..1_000 {
        model.step(&mut state, common::DT).expect("warmup step");
    }

    const STEPS: usize = 10_000;
    let start = Instant::now();
    for _ in 0..STEPS {
        model.step(&mut state, common::DT).expect("bench step");
    }
    let elapsed = start.elapsed();

    let average_us = elapsed.as_secs_f64() * 1_000_000.0 / STEPS as f64;
    eprintln!(
        "[bench] a320_step: {average_us:.3} us/step over {STEPS} steps \
         ({:.3} ms total)",
        elapsed.as_secs_f64() * 1_000.0
    );

    // Generous bound: catches accidental O(n^2) work or a debug C++ build while
    // tolerating slow CI runners. The 6-DOF step at 120 Hz needs < 8333 us.
    assert!(
        average_us < 50.0,
        "a320_step too slow: {average_us:.3} us/step (limit 50 us)"
    );
    common::assert_finite(&state, "after benchmark");
}

/// Full integrated profiling. Every number printed here is measured in this
/// test; see docs/development/PERFORMANCE_PHASE4.md for the methodology and
/// the recorded results on the development host.
#[test]
fn integrated_simulation_full_profile() {
    let (cpu_model, mem_gib, cores, kernel) = host_details();
    let profile = if cfg!(debug_assertions) {
        "debug"
    } else {
        "release"
    };
    let ticks_per_sec = clock_ticks_per_second();

    // The exact default in-flight setup used by `a320-sim fly --scenario
    // flight`: KSFO, InFlight preset, zero wind for a deterministic profile.
    let mut sim = simulation::Simulator::new().expect("simulator init");
    let mut setup = FlightSetup::new();
    setup.set_airport_icao("KSFO").expect("airport");
    setup
        .set_start_mode(StartMode::InFlight)
        .expect("start mode");
    sim.configure(setup).expect("configure");
    sim.set_wind(270.0, 0.0);

    // Warm up for 5 simulated seconds (600 steps) using the same loop body.
    for _ in 0..600 {
        controller_step(&mut sim);
        sim.step().expect("warmup step");
        let _ = sim.hud();
    }

    const FRAMES: usize = 2_400; // 20 simulated seconds at 120 Hz
    let mut controller_us = Vec::with_capacity(FRAMES);
    let mut sim_update_us = Vec::with_capacity(FRAMES);
    let mut hud_us = Vec::with_capacity(FRAMES);
    let mut frame_us = Vec::with_capacity(FRAMES);

    let cpu_ticks_0 = process_cpu_ticks();
    let rss_0 = memory_mib();
    let wall_0 = Instant::now();
    for _ in 0..FRAMES {
        let t0 = Instant::now();
        controller_step(&mut sim);
        let t1 = Instant::now();
        sim.step().expect("integrated step");
        let t2 = Instant::now();
        let _ = sim.hud();
        let t3 = Instant::now();

        controller_us.push(us(t0, t1));
        sim_update_us.push(us(t1, t2));
        hud_us.push(us(t2, t3));
        frame_us.push(us(t0, t3));
    }
    let wall_elapsed = wall_0.elapsed();
    let cpu_ticks_1 = process_cpu_ticks();
    let rss_1 = memory_mib();

    // Derived metrics.
    let phys_us = physics_update_us();
    let mut frame_sorted = frame_us.clone();
    frame_sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let frame_mean = mean(&frame_us);
    let frame_p99 = percentile(&frame_sorted, 0.99); // 1% low frame TIME
    let fps_avg = 1_000_000.0 / frame_mean;
    let fps_1pct_low = 1_000_000.0 / frame_p99;
    let integrated_update_mean = mean(&controller_us) + mean(&sim_update_us);
    let sim_step_mean = mean(&sim_update_us);
    let hud_mean = mean(&hud_us);

    let cpu_percent_one_core = match (cpu_ticks_0, cpu_ticks_1) {
        (Some(a), Some(b)) if b >= a && wall_elapsed.as_secs_f64() > 0.0 => {
            let cpu_sec = (b - a) as f64 / ticks_per_sec as f64;
            cpu_sec / wall_elapsed.as_secs_f64() * 100.0
        }
        _ => f64::NAN,
    };
    // one-core value is already a percentage; share it across logical cores.
    let cpu_percent_machine = cpu_percent_one_core / cores as f64;
    let gpu_status = if std::path::Path::new("/dev/dri").exists() {
        "unavailable: host exposes /dev/dri, but this simulator links no GPU backend (SoftwareRenderer is ASCII; GpuRenderer is a NotImplemented stub); no GPU work or GPU timer queries are submitted"
    } else {
        "unavailable: no /dev/dri and no GPU backend in this simulator"
    };

    println!("[perf] === A320 COMPLETE INTEGRATED SIMULATION PROFILE ===");
    println!("[perf] host.cpu            = {cpu_model}");
    println!("[perf] host.logical_cores  = {cores}");
    println!("[perf] host.ram_gib        = {mem_gib:.2}");
    println!("[perf] host.kernel         = {kernel}");
    println!("[perf] build.rust_profile  = {profile} (C++ physics always Release)");
    println!("[perf] method.frames       = {FRAMES} (+600 warmup), dt={DT:.6}s");
    println!("[perf] method.frame        = controller + integrated step + ASCII HUD render (headless; no display/vsync)");
    println!("[perf] frame.avg_us        = {frame_mean:.3}");
    println!("[perf] frame.p99_us        = {frame_p99:.3}  (1% low frame time)");
    println!("[perf] fps.avg             = {fps_avg:.1}");
    println!("[perf] fps.1pct_low        = {fps_1pct_low:.1}  (= 1 / p99 frame time)");
    println!("[perf] physics.avg_us      = {phys_us:.3}  (raw a320_step, 10000 steps)");
    println!("[perf] sim_step.avg_us     = {sim_step_mean:.3}  (all subsystems + physics)");
    println!(
        "[perf] controller.avg_us   = {:.3}  (scripted demonstrator, app-level)",
        mean(&controller_us)
    );
    println!("[perf] integrated.avg_us   = {integrated_update_mean:.3}  (controller + sim step)");
    println!("[perf] hud.avg_us          = {hud_mean:.3}  (software ASCII render)");
    println!("[perf] cpu.pct_one_core    = {cpu_percent_one_core:.1}%  ({cpu_ticks_0:?}->{cpu_ticks_1:?} ticks @ {ticks_per_sec}Hz / {:.3}s wall)", wall_elapsed.as_secs_f64());
    println!("[perf] cpu.pct_machine     = {cpu_percent_machine:.1}%");
    println!(
        "[perf] mem.rss_mib         = {:.1} -> {:.1}",
        rss_0.0, rss_1.0
    );
    println!("[perf] mem.peak_rss_mib    = {:.1}  (VmHWM)", rss_1.1);
    println!("[perf] gpu.usage           = {gpu_status}");
    println!("[perf] steps_executed      = {}", sim.step_count());
    println!("[perf] =======================================================");

    // Sanity assertions: the profiling test must genuinely run and produce
    // finite, physically plausible measurements (never silently "pass").
    assert!(frame_mean.is_finite() && frame_mean > 0.0);
    assert!(frame_p99.is_finite() && frame_p99 > 0.0);
    assert!(phys_us.is_finite() && phys_us > 0.0 && phys_us < 50.0);
    assert!(
        fps_1pct_low <= fps_avg * 1.05,
        "1% low FPS must not exceed mean FPS"
    );
    assert!(integrated_update_mean.is_finite() && integrated_update_mean > 0.0);
    assert!(
        cpu_percent_one_core.is_nan()
            || (cpu_percent_one_core > 0.0 && cpu_percent_one_core <= 100.0 * cores as f64)
    );
    assert!(rss_1.1 > 0.0, "peak RSS must be readable on Linux");
    assert_eq!(sim.step_count(), 600 + FRAMES as u64);
    common::assert_finite(&sim.state.physics, "after integrated profile");
}

// ---- Wave 7: COMPLETE integrated simulator WITH the real GPU scene path ----

/// Honest GPU-utilization status. No number is fabricated: a utilization
/// percentage is only reported if a real counter is readable. `intel_gpu_top`
/// needs CAP_PERFMON on Linux and typically fails as an unprivileged user; that
/// failure is recorded verbatim rather than converted into a guessed value.
#[cfg(feature = "gpu")]
fn gpu_utilization_status(frames_presented: u64) -> String {
    let mut sysfs_busy = "not exposed".to_string();
    if let Ok(entries) = std::fs::read_dir("/sys/class/drm") {
        for entry in entries.flatten() {
            let path = entry.path().join("device/gpu_busy_percent");
            if let Ok(text) = std::fs::read_to_string(&path) {
                sysfs_busy = text.trim().to_string();
                break;
            }
        }
    }
    let paranoid = std::fs::read_to_string("/proc/sys/kernel/perf_event_paranoid")
        .map(|s| s.trim().to_string())
        .unwrap_or_else(|_| "unavailable".to_string());
    let probe = match std::process::Command::new("intel_gpu_top")
        .args(["-J", "-n", "1", "-s", "100"])
        .output()
    {
        Ok(output) => {
            let bytes = if output.status.success() {
                &output.stdout
            } else {
                &output.stderr
            };
            let text = String::from_utf8_lossy(bytes);
            let line = text
                .lines()
                .find(|l| !l.trim().is_empty())
                .unwrap_or("(no output)");
            format!("intel_gpu_top -J -n 1 -s 100 -> {}", line.trim())
        }
        Err(e) => format!("intel_gpu_top could not be run: {e}"),
    };
    format!(
        "unavailable as a percentage: {probe}; perf_event_paranoid={paranoid}; \
         sysfs gpu_busy_percent={sysfs_busy}. {frames_presented} real frames were \
         submitted/presented by the wgpu backend; optional GPU timestamps (if \
         enabled) measure pass duration, not utilization. No utilization figure \
         is invented"
    )
}

/// The wave-7 bounded-window harness. It is intentionally local to this test
/// file: the frozen `rust/app/src/*` files and the rendering crate are not
/// modified. winit 0.30 permits one event loop per process, so this harness
/// *is* the sole window of `integrated_gpu_simulation_full_profile` (the
/// historical `run_window_test_with_source` call was replaced, not duplicated).
#[cfg(feature = "gpu")]
mod wave7_gpu {
    use std::cell::RefCell;
    use std::future::Future;
    use std::rc::Rc;
    use std::sync::{Arc, Mutex};
    use std::task::{Context, Poll, Wake, Waker};
    use std::time::{Duration, Instant};

    use rendering::scene::{
        aerodrome_light_intensity, lighting_from_state, DrawLayer, Scene, SceneBuilder, SceneStats,
        MAT_ADDITIVE,
    };
    use rendering::{
        CameraMode, CameraRig, FrameSource, GpuContext, OwnedFrame, Renderer, SceneParts,
        WgpuRenderer,
    };
    use sim_types::state::AircraftState;
    use winit::application::ApplicationHandler;
    use winit::dpi::PhysicalSize;
    use winit::event::{ElementState, KeyEvent, StartCause, WindowEvent};
    use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoop};
    use winit::keyboard::{Key, NamedKey};
    use winit::platform::x11::EventLoopBuilderExtX11;
    use winit::window::{Window, WindowAttributes};

    use super::{controller_step, simulation, us, CockpitAction, DT};

    /// Solar midnight: emissive lights at full gain, sun below horizon, so the
    /// backend correctly skips the shadow depth pass (wave-7 README).
    pub(super) const NIGHT_TOD_S: f64 = 0.0;
    /// 19:30 local solar time: lights still lit (gain ~0.888) and the sun just
    /// above the horizon, so *both* the emissive and shadow paths are submitted.
    pub(super) const DUSK_TOD_S: f64 = 70_200.0;
    /// Hard cap from `rendering::app::MAX_WINDOW_TEST_FRAMES`.
    pub(super) const FRAMES: u32 = 120;
    /// Whole-run deadline, including window/device setup.
    const TIMEOUT: Duration = Duration::from_secs(45);

    /// CPU-side description of the installed wave-7 scene, checked before any
    /// window is opened so the benchmark cannot silently measure an empty scene.
    #[derive(Clone, Debug)]
    pub(super) struct SceneEvidence {
        pub exterior: SceneStats,
        pub cockpit_draw_calls: usize,
        pub emissive_draw_calls: usize,
        pub textured_draw_calls: usize,
        pub shadow_casters: usize,
        pub night_daylight: f32,
        pub night_sun_intensity: f32,
        pub night_light_gain: f32,
        pub dusk_daylight: f32,
        pub dusk_sun_intensity: f32,
        pub dusk_light_gain: f32,
        pub shadow_enabled: bool,
    }

    /// Build the *real* A2 scene parts: embedded KSFO + its visual dataset
    /// (runway/taxiway lights), baked at dusk, plus the procedural cockpit
    /// interior. Textures and emissive classification come from the same
    /// materials the shipped GUI uses; no stand-in geometry is substituted.
    pub(super) fn build_parts(state: &AircraftState) -> (SceneParts, SceneEvidence) {
        let mut night = *state;
        night.t = NIGHT_TOD_S;
        if night.nav.latitude_deg.abs() < 1e-9 {
            night.nav.latitude_deg = 37.619806; // KSFO reference latitude
        }
        let mut dusk = night;
        dusk.t = DUSK_TOD_S;

        let mut builder = SceneBuilder::new();
        builder.with_embedded_ksfo().expect("embedded KSFO dataset");
        builder.with_visual_dataset("KSFO");
        builder.with_time_of_day_s(DUSK_TOD_S);
        builder.with_latitude_deg(37.619806);
        builder.with_day_of_year(172);
        let exterior = builder.build(&dusk).expect("wave-7 exterior scene");
        let cockpit = Scene::from_cockpit(&night);

        let commands = exterior.draw_commands();
        let evidence = SceneEvidence {
            exterior: *exterior.stats(),
            cockpit_draw_calls: cockpit.draw_commands().len(),
            emissive_draw_calls: commands
                .iter()
                .filter(|c| {
                    c.material.layer == DrawLayer::Emissive || c.material.flags & MAT_ADDITIVE != 0
                })
                .count(),
            textured_draw_calls: commands
                .iter()
                .filter(|c| c.material.texture.is_some())
                .count(),
            shadow_casters: commands.iter().filter(|c| c.casts_shadow).count(),
            night_daylight: lighting_from_state(&night, None, None, 172).daylight,
            night_sun_intensity: lighting_from_state(&night, None, None, 172).sun.intensity,
            night_light_gain: aerodrome_light_intensity(&lighting_from_state(
                &night, None, None, 172,
            )),
            dusk_daylight: lighting_from_state(&dusk, None, None, 172).daylight,
            dusk_sun_intensity: lighting_from_state(&dusk, None, None, 172).sun.intensity,
            dusk_light_gain: aerodrome_light_intensity(&lighting_from_state(
                &dusk, None, None, 172,
            )),
            shadow_enabled: exterior.lighting().shadow.enabled,
        };
        let parts = SceneParts::new()
            .with_cockpit(cockpit)
            .with_exterior(exterior);
        (parts, evidence)
    }

    /// Measurements shared between the winit handler and the test body.
    #[derive(Default)]
    pub(super) struct Shared {
        pub frame_interval_us: Vec<f64>,
        pub work_us: Vec<f64>,
        pub input_us: Vec<f64>,
        pub sim_update_us: Vec<f64>,
        pub hud_us: Vec<f64>,
        /// `None` means the timestamp for that submitted frame never completed
        /// a readback; sample indices are used to split night/dusk phases.
        pub gpu_ns: Vec<Option<u64>>,
        /// Depth-only shadow passes submitted in that displayed frame.
        pub shadow_delta: Vec<u64>,
        pub steps: u64,
        pub frames: u64,
        pub night_frames: u64,
        pub dusk_frames: u64,
        pub final_step_count: u64,
        pub final_state: Option<AircraftState>,
        pub errors: Vec<String>,
        pub timer_available: bool,
        pub backend: String,
        pub adapter: String,
        pub width: u32,
        pub height: u32,
    }

    /// Real-simulator frame source; identical stepping policy to `gui.rs`.
    /// The night/dusk clock is written ONLY to the owned snapshot handed to
    /// the read-only renderer; `Simulator`'s state is never mutated by it.
    pub(super) struct BenchFrameSource {
        sim: simulation::Simulator,
        hub: Rc<RefCell<input_audio::InputHub>>,
        last_elapsed: f64,
        stats: Arc<Mutex<Shared>>,
    }

    impl BenchFrameSource {
        pub(super) fn new(
            sim: simulation::Simulator,
            hub: Rc<RefCell<input_audio::InputHub>>,
            stats: Arc<Mutex<Shared>>,
        ) -> Self {
            Self {
                sim,
                hub,
                last_elapsed: 0.0,
                stats,
            }
        }
    }

    impl FrameSource for BenchFrameSource {
        fn next_frame(&mut self, elapsed_seconds: f64) -> OwnedFrame {
            let real_dt = (elapsed_seconds - self.last_elapsed).clamp(0.0, 0.25);
            self.last_elapsed = elapsed_seconds;

            // Real input channel -> cockpit actions -> FBW/systems.
            let t0 = Instant::now();
            let actions: Vec<CockpitAction> = self.hub.borrow_mut().poll_with_dt(real_dt);
            for action in actions {
                if let Err(e) = self.sim.apply_action(action) {
                    self.stats
                        .lock()
                        .expect("stats mutex")
                        .errors
                        .push(format!("action: {e}"));
                }
            }
            match self.hub.borrow().camera_id() {
                cockpit::CameraId::Exterior => self.sim.camera.set_mode(CameraMode::External),
                _ => self.sim.camera.set_mode(CameraMode::Cockpit),
            }
            let t1 = Instant::now();

            // Fixed-step physics, decoupled from display rate (exactly gui.rs).
            let steps = ((real_dt / self.sim.env.dt).round() as u64).min(240);
            for _ in 0..steps {
                if let Err(e) = self.sim.step() {
                    self.stats
                        .lock()
                        .expect("stats mutex")
                        .errors
                        .push(format!("step: {e}"));
                    break;
                }
            }
            let t2 = Instant::now();

            let data = instruments::compute_instruments(&self.sim.state);
            let hud = instruments::render_pfd_ascii(&data);
            let t3 = Instant::now();

            // Force the scene clock in the OWNED snapshot only (INTERFACES §6:
            // rendering is read-only with respect to AircraftState).
            let mut snapshot = self.sim.state;
            let mut s = self.stats.lock().expect("stats mutex");
            let night = s.frames < (FRAMES / 2) as u64;
            snapshot.t = if night { NIGHT_TOD_S } else { DUSK_TOD_S };
            if night {
                s.night_frames += 1;
            } else {
                s.dusk_frames += 1;
            }
            s.input_us.push(us(t0, t1));
            s.sim_update_us.push(us(t1, t2));
            s.hud_us.push(us(t2, t3));
            s.steps += steps;
            s.frames += 1;
            s.final_step_count = self.sim.step_count();
            s.final_state = Some(self.sim.state);
            drop(s);

            OwnedFrame {
                camera_mode: self.sim.camera.mode(),
                state: snapshot,
                hud,
                debug_overlay: false,
            }
        }
    }

    /// Native wgpu futures are immediately resolvable without a reactor; this
    /// tiny noop-waker executor keeps the test free of a new direct dependency
    /// (the rendering crate owns `pollster` and does not re-export it).
    fn block_on<F: Future>(future: F) -> F::Output {
        struct NoopWake;
        impl Wake for NoopWake {
            fn wake(self: Arc<Self>) {}
        }
        let waker = Waker::from(Arc::new(NoopWake));
        let mut cx = Context::from_waker(&waker);
        let mut future = Box::pin(future);
        loop {
            match future.as_mut().poll(&mut cx) {
                Poll::Ready(value) => return value,
                Poll::Pending => std::thread::yield_now(),
            }
        }
    }

    struct Live {
        window: Arc<Window>,
        renderer: WgpuRenderer,
    }

    struct BenchApp {
        source: BenchFrameSource,
        shared: Arc<Mutex<Shared>>,
        parts: SceneParts,
        live: Option<Live>,
        rig: CameraRig,
        frame_limit: u32,
        deadline: Instant,
        entry: Option<Instant>,
        last_draw: Instant,
        elapsed: f64,
        last_shadow_passes: u64,
        error: Option<String>,
    }

    impl BenchApp {
        fn create_gpu(&mut self, event_loop: &ActiveEventLoop) {
            let attrs = WindowAttributes::default()
                .with_title("A320 wave-7 night scene benchmark")
                .with_inner_size(PhysicalSize::new(320, 240))
                .with_resizable(true);
            let window = match event_loop.create_window(attrs) {
                Ok(window) => Arc::new(window),
                Err(e) => {
                    self.error = Some(format!("window creation failed: {e}"));
                    event_loop.exit();
                    return;
                }
            };
            let gpu = match block_on(GpuContext::new()) {
                Ok(gpu) => gpu,
                Err(e) => {
                    self.error = Some(format!("GPU init failed: {e}"));
                    event_loop.exit();
                    return;
                }
            };
            let adapter = gpu.adapter_summary();
            let surface = match gpu.instance.create_surface(Arc::clone(&window)) {
                Ok(surface) => surface,
                Err(e) => {
                    self.error = Some(format!("surface creation failed: {e}"));
                    event_loop.exit();
                    return;
                }
            };
            let size = window.inner_size();
            let sample_count =
                rendering::backend::RendererSetup::new(size.width, size.height).sample_count;
            let mut renderer = match WgpuRenderer::new(
                gpu.device,
                gpu.queue,
                &gpu.adapter,
                surface,
                size.width,
                size.height,
                sample_count,
            ) {
                Ok(renderer) => renderer,
                Err(e) => {
                    self.error = Some(format!("renderer init failed: {e}"));
                    event_loop.exit();
                    return;
                }
            };
            // Install the real A2 mode-aware hook using the renderer's own GPU
            // layouts: texture atlas, shadow map and material pipelines.
            let hook = self
                .parts
                .build_hook(
                    renderer.device(),
                    renderer.camera_bind_group_layout(),
                    renderer.shadow(),
                    renderer.scene_textures().layout(),
                    renderer.surface_format(),
                    renderer.sample_count(),
                )
                .expect("real SceneParts must build a GPU scene hook");
            renderer.set_scene_hook(Some(Arc::new(hook)));

            let mut s = self.shared.lock().expect("stats mutex");
            s.backend = renderer.backend_name().to_string();
            s.adapter = adapter;
            s.width = size.width.max(1);
            s.height = size.height.max(1);
            s.timer_available = renderer.gpu_timer_available();
            drop(s);

            self.live = Some(Live { window, renderer });
            self.live.as_ref().unwrap().window.request_redraw();
        }

        fn draw(&mut self, event_loop: &ActiveEventLoop) {
            let Some(live) = self.live.as_mut() else {
                return;
            };
            let now = Instant::now();
            let dt = self.last_draw.elapsed().as_secs_f64().clamp(0.0, 0.25);
            self.last_draw = now;
            self.elapsed += dt;

            let t0 = Instant::now();
            let mut owned = self.source.next_frame(self.elapsed);
            owned.camera_mode = self.rig.mode();
            let camera = self.rig.tick(&owned.state);
            live.renderer.camera(camera);
            live.renderer.set_simulation_time(self.elapsed);
            let frame = owned.as_frame_data();
            if let Err(e) = Renderer::present(&mut live.renderer, &frame) {
                self.error = Some(format!("frame presentation failed: {e}"));
                event_loop.exit();
                return;
            }
            let t1 = Instant::now();

            // Optional GPU timestamp: may be None when the feature is absent,
            // the adapter lacks TIMESTAMP_QUERY, or a readback is still in
            // flight. Record the truth for every frame, never a guess.
            let gpu_ns = live.renderer.last_gpu_frame_ns();
            let shadows = live.renderer.shadow_passes();
            let shadow_delta = shadows.saturating_sub(self.last_shadow_passes);
            self.last_shadow_passes = shadows;
            let drawn = live.renderer.frames_drawn();

            let mut s = self.shared.lock().expect("stats mutex");
            if let Some(previous) = self.entry.replace(now) {
                s.frame_interval_us.push(us(previous, now));
            }
            s.work_us.push(us(t0, t1)); // input+steps+HUD (in next_frame) + submission
            s.gpu_ns.push(gpu_ns);
            s.shadow_delta.push(shadow_delta);
            drop(s);

            if drawn >= self.frame_limit as u64 {
                event_loop.exit();
            }
        }

        fn maybe_timeout(&mut self, event_loop: &ActiveEventLoop) {
            if self.error.is_none() && Instant::now() >= self.deadline {
                let drawn = self
                    .live
                    .as_ref()
                    .map(|l| l.renderer.frames_drawn())
                    .unwrap_or(0);
                self.error = Some(format!(
                    "bounded GPU scene benchmark deadline reached: {drawn}/{} frames drawn; \
                     an interactive display and usable GPU adapter are required",
                    self.frame_limit
                ));
                event_loop.exit();
            }
        }
    }

    impl ApplicationHandler for BenchApp {
        fn resumed(&mut self, event_loop: &ActiveEventLoop) {
            if self.live.is_none() && self.error.is_none() {
                self.create_gpu(event_loop);
            }
        }

        fn new_events(&mut self, _event_loop: &ActiveEventLoop, cause: StartCause) {
            if matches!(cause, StartCause::ResumeTimeReached { .. }) {
                if let Some(live) = &self.live {
                    live.window.request_redraw();
                }
            }
        }

        fn window_event(
            &mut self,
            event_loop: &ActiveEventLoop,
            window_id: winit::window::WindowId,
            event: WindowEvent,
        ) {
            if self.live.as_ref().map(|l| l.window.id()) != Some(window_id) {
                return;
            }
            match event {
                WindowEvent::Resized(size) => {
                    if let Some(live) = self.live.as_mut() {
                        live.renderer
                            .resize_targets(size.width.max(1), size.height.max(1));
                        live.window.request_redraw();
                    }
                }
                WindowEvent::CloseRequested => event_loop.exit(),
                WindowEvent::KeyboardInput {
                    event:
                        KeyEvent {
                            state: ElementState::Pressed,
                            logical_key,
                            ..
                        },
                    ..
                } => {
                    if matches!(logical_key, Key::Named(NamedKey::Escape)) {
                        event_loop.exit();
                    }
                }
                WindowEvent::RedrawRequested => self.draw(event_loop),
                _ => {}
            }
        }

        fn about_to_wait(&mut self, event_loop: &ActiveEventLoop) {
            if self.error.is_some() || event_loop.exiting() {
                return;
            }
            self.maybe_timeout(event_loop);
            if event_loop.exiting() {
                return;
            }
            // Present continuously until the bounded frame limit is reached.
            // Without this the loop stops after the two redraws requested by
            // window creation/resize and the benchmark dies on its deadline.
            if let Some(live) = &self.live {
                live.window.request_redraw();
            }
            event_loop.set_control_flow(ControlFlow::Wait);
        }
    }

    /// Open exactly one bounded window, present `FRAMES` real frames and exit.
    pub(super) fn run(source: BenchFrameSource, parts: SceneParts, stats: Arc<Mutex<Shared>>) {
        let mut builder = EventLoop::builder();
        #[cfg(target_os = "linux")]
        {
            if std::env::var("DISPLAY")
                .map(|d| !d.trim().is_empty())
                .unwrap_or(false)
            {
                EventLoopBuilderExtX11::with_x11(&mut builder);
            }
            EventLoopBuilderExtX11::with_any_thread(&mut builder, true);
        }
        let event_loop =
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(move || builder.build()))
                .map_err(|_| {
                    "winit event loop panicked: no interactive display is reachable".to_string()
                })
                .and_then(|r| r.map_err(|e| format!("winit event loop: {e}")))
                .unwrap_or_else(|e| {
                    panic!("integrated GPU scene benchmark FAILED (not a pass): {e}")
                });

        let mut app = BenchApp {
            source,
            shared: stats,
            parts,
            live: None,
            rig: CameraRig::new(),
            frame_limit: FRAMES,
            deadline: Instant::now() + TIMEOUT,
            entry: None,
            last_draw: Instant::now(),
            elapsed: 0.0,
            last_shadow_passes: 0,
            error: None,
        };
        app.rig.set_mode(CameraMode::External);
        event_loop
            .run_app(&mut app)
            .unwrap_or_else(|e| panic!("winit run failed (not a pass): {e}"));
        if let Some(e) = app.error {
            panic!("integrated GPU scene benchmark FAILED (not a pass): {e}");
        }
    }
}

/// Wave-7 headline: the complete integrated simulator with the real A2
/// night-lighting/shadow scene installed in a real wgpu/winit window.
///
/// The `BenchFrameSource` mirrors `rust/app/src/gui.rs::LiveFrameSource`: real
/// `InputHub` polling -> cockpit actions -> fixed-step `Simulator::step()`
/// decoupled from display rate -> `compute_instruments` + ASCII PFD -> an owned
/// `OwnedFrame`. Its clock override is applied to the owned snapshot only, so
/// rendering never mutates `AircraftState` (INTERFACES.md §6).
///
/// A "frame" here is a REAL presented window frame. A missing display/GPU
/// fails the test loudly; there is no fallback to the ASCII HUD or to the
/// `NotImplemented` GpuRenderer stub.
#[cfg(feature = "gpu")]
#[test]
fn integrated_gpu_simulation_full_profile() {
    use std::cell::RefCell;
    use std::rc::Rc;
    use std::sync::{Arc, Mutex};
    use std::time::Duration;

    use cockpit::CameraId;
    use rendering::gui_available;

    let (cpu_model, mem_gib, cores, kernel) = host_details();
    let profile = if cfg!(debug_assertions) {
        "debug"
    } else {
        "release"
    };
    let ticks_per_sec = clock_ticks_per_second();
    assert!(gui_available(), "gpu feature must be enabled");

    // KSFO / InFlight / zero wind, warmed exactly like the headless profile.
    let mut sim = simulation::Simulator::new().expect("simulator init");
    let mut setup = FlightSetup::new();
    setup.set_airport_icao("KSFO").expect("airport");
    setup
        .set_start_mode(StartMode::InFlight)
        .expect("start mode");
    sim.configure(setup).expect("configure");
    sim.set_wind(270.0, 0.0);
    for _ in 0..600 {
        controller_step(&mut sim);
        sim.step().expect("warmup step");
        let _ = sim.hud();
    }
    let warm_steps = sim.step_count();

    // Real A2 scene parts, verified CPU-side before a window is opened.
    let (parts, evidence) = wave7_gpu::build_parts(&sim.state);
    assert!(evidence.exterior.draw_calls > 0 && evidence.cockpit_draw_calls > 0);
    assert!(
        evidence.textured_draw_calls > 0,
        "no atlas-textured draw calls in the installed scene"
    );
    assert!(
        evidence.emissive_draw_calls > 0,
        "no emissive aerodrome lights in the installed scene"
    );
    assert!(
        evidence.shadow_casters > 0,
        "no shadow casters in the installed scene"
    );
    assert!(
        evidence.exterior.light_count > 0,
        "no light entries in the installed scene"
    );
    assert!(
        evidence.shadow_enabled,
        "shadow descriptor disabled in the installed scene"
    );
    assert_eq!(
        evidence.night_sun_intensity, 0.0,
        "midnight must have no sun"
    );
    assert!(evidence.night_light_gain > evidence.dusk_light_gain);
    assert!(
        evidence.dusk_sun_intensity > 0.0,
        "dusk must have sun for the shadow pass"
    );

    let stats = Arc::new(Mutex::new(wave7_gpu::Shared::default()));
    let hub = Rc::new(RefCell::new(input_audio::InputHub::new()));
    let source = wave7_gpu::BenchFrameSource::new(sim, hub, Arc::clone(&stats));

    let cpu_ticks_0 = process_cpu_ticks();
    let rss_0 = memory_mib();
    let wall_0 = Instant::now();
    wave7_gpu::run(source, parts, Arc::clone(&stats));
    let wall_elapsed = wall_0.elapsed();
    let cpu_ticks_1 = process_cpu_ticks();
    let rss_1 = memory_mib();

    let s = stats.lock().expect("stats mutex");
    assert!(
        s.errors.is_empty(),
        "integrated errors during GPU scene profile: {:?}",
        s.errors
    );
    let expected_frames = wave7_gpu::FRAMES as u64;
    assert_eq!(
        s.frames, expected_frames,
        "not all requested frames were produced"
    );
    assert_eq!(s.night_frames + s.dusk_frames, expected_frames);
    assert_eq!(s.final_step_count, warm_steps + s.steps);
    let final_state = s.final_state.expect("final state");

    let mut sorted_intervals = s.frame_interval_us.clone();
    sorted_intervals.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let mut sorted_work = s.work_us.clone();
    sorted_work.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let frame_avg_us = mean(&s.frame_interval_us);
    let frame_p99_us = percentile(&sorted_intervals, 0.99); // 1% low frame time
    let work_avg_us = mean(&s.work_us);
    let work_p99_us = percentile(&sorted_work, 0.99);
    let input_mean = mean(&s.input_us);
    let sim_update_mean = mean(&s.sim_update_us);
    let hud_mean = mean(&s.hud_us);
    let steps_per_frame = s.steps as f64 / s.frames as f64;
    let integrated_update_us = input_mean + sim_update_mean;
    let per_step_us = sim_update_mean / steps_per_frame.max(1.0);
    let phys_us = physics_update_us();
    let fps_avg = 1_000_000.0 / frame_avg_us;
    let fps_1pct_low = 1_000_000.0 / frame_p99_us;
    let present_fps_wall = expected_frames as f64 / wall_elapsed.as_secs_f64();

    let cpu_percent_one_core = match (cpu_ticks_0, cpu_ticks_1) {
        (Some(a), Some(b)) if b >= a && wall_elapsed.as_secs_f64() > 0.0 => {
            let cpu_sec = (b - a) as f64 / ticks_per_sec as f64;
            cpu_sec / wall_elapsed.as_secs_f64() * 100.0
        }
        _ => f64::NAN,
    };
    let cpu_percent_machine = cpu_percent_one_core / cores as f64;
    let gpu_status = gpu_utilization_status(expected_frames);

    // Shadow-pass evidence: midnight has no shadow by design; dusk submits
    // one depth-only pass per drawn frame. This is a real path check, not a
    // visual-inspection claim.
    let night_shadows: u64 = s.shadow_delta[..s.night_frames as usize].iter().sum();
    let dusk_shadows: u64 = s.shadow_delta[s.night_frames as usize..].iter().sum();

    // GPU time: recorded only from real timestamp readbacks. An empty set is
    // reported as unavailable; no wall-clock value is ever substituted.
    let gpu_samples: Vec<u64> = s.gpu_ns.iter().flatten().copied().collect();
    let night_gpu: Vec<u64> = s.gpu_ns[..s.night_frames as usize]
        .iter()
        .flatten()
        .copied()
        .collect();
    let dusk_gpu: Vec<u64> = s.gpu_ns[s.night_frames as usize..]
        .iter()
        .flatten()
        .copied()
        .collect();
    let gpu_time_status = if !s.timer_available {
        format!(
            "unavailable: gpu-timer-query feature was not compiled into this build \
             (or the adapter/device do not expose TIMESTAMP_QUERY); {} frames were \
             presented but no per-frame GPU duration was measured",
            s.frames
        )
    } else if gpu_samples.is_empty() {
        format!(
            "unavailable: timestamp queries are active, but no readback completed \
             within {} presented frames; no duration is invented",
            s.frames
        )
    } else {
        format!(
            "available: {} / {} frames had a completed render-pass timestamp \
             (night {}, dusk {}); values are the main COLOUR pass only, the \
             shadow depth pass is not timed",
            gpu_samples.len(),
            s.frames,
            night_gpu.len(),
            dusk_gpu.len()
        )
    };

    println!("[wave7-perf] === A320 WAVE-7 NIGHT-LIGHTING / SHADOW SCENE (MEASURED) ===");
    println!(
        "[wave7-perf] scene.exterior.draw_calls = {}",
        evidence.exterior.draw_calls
    );
    println!(
        "[wave7-perf] scene.exterior.triangles   = {}",
        evidence.exterior.triangles
    );
    println!(
        "[wave7-perf] scene.exterior.lights      = {}",
        evidence.exterior.light_count
    );
    println!(
        "[wave7-perf] scene.textured_draw_calls  = {}",
        evidence.textured_draw_calls
    );
    println!(
        "[wave7-perf] scene.emissive_draw_calls  = {}",
        evidence.emissive_draw_calls
    );
    println!(
        "[wave7-perf] scene.shadow_casters       = {}",
        evidence.shadow_casters
    );
    println!(
        "[wave7-perf] scene.cockpit_draw_calls   = {}",
        evidence.cockpit_draw_calls
    );
    println!(
        "[wave7-perf] scene.baked_tod_s          = {:.1} (KSFO, day 172)",
        wave7_gpu::DUSK_TOD_S
    );
    println!("[wave7-perf] scene.night_tod_s          = {:.1} (daylight {:.3}, sun {:.3}, light gain {:.3})", wave7_gpu::NIGHT_TOD_S, evidence.night_daylight, evidence.night_sun_intensity, evidence.night_light_gain);
    println!("[wave7-perf] scene.dusk_tod_s           = {:.1} (daylight {:.3}, sun {:.3}, light gain {:.3})", wave7_gpu::DUSK_TOD_S, evidence.dusk_daylight, evidence.dusk_sun_intensity, evidence.dusk_light_gain);
    println!(
        "[wave7-perf] shadow.night_passes        = {night_shadows} (expected 0: sun below horizon)"
    );
    println!(
        "[wave7-perf] shadow.dusk_passes         = {dusk_shadows} (expected {}: sun above horizon)",
        s.dusk_frames
    );
    println!(
        "[wave7-perf] gpu.timer_available        = {}",
        s.timer_available
    );
    println!("[wave7-perf] gpu.time.status            = {gpu_time_status}");
    if !gpu_samples.is_empty() {
        let mut sorted = gpu_samples.clone();
        sorted.sort_by(|a, b| a.cmp(b));
        let avg = gpu_samples.iter().sum::<u64>() as f64 / gpu_samples.len() as f64 / 1000.0;
        let p99 = percentile(
            &sorted
                .iter()
                .map(|v| *v as f64 / 1000.0)
                .collect::<Vec<_>>(),
            0.99,
        );
        println!("[wave7-perf] gpu.time.avg_us            = {avg:.3}  (render-pass timestamp, main colour pass only)");
        println!(
            "[wave7-perf] gpu.time.p99_us            = {p99:.3}  (n={}, nearest rank)",
            gpu_samples.len()
        );
        if !night_gpu.is_empty() {
            println!(
                "[wave7-perf] gpu.time.night.avg_us       = {:.3}  (n={})",
                night_gpu.iter().sum::<u64>() as f64 / night_gpu.len() as f64 / 1000.0,
                night_gpu.len()
            );
        }
        if !dusk_gpu.is_empty() {
            println!(
                "[wave7-perf] gpu.time.dusk.avg_us        = {:.3}  (n={})",
                dusk_gpu.iter().sum::<u64>() as f64 / dusk_gpu.len() as f64 / 1000.0,
                dusk_gpu.len()
            );
        }
    } else {
        println!("[wave7-perf] gpu.time.avg_us            = unavailable");
        println!("[wave7-perf] gpu.time.p99_us            = unavailable");
    }
    println!("[wave7-perf] gpu.usage                   = {gpu_status}");
    println!("[wave7-perf] caveat                      = timestamp readback is asynchronous and may lag 1-4 frames; no per-frame GPU counter other than the main pass is available");
    println!("[wave7-perf] =======================================================");

    println!("[gpu-perf] === A320 COMPLETE INTEGRATED SIMULATION + GPU SCENE (WAVE 7) ===");
    println!("[gpu-perf] host.cpu            = {cpu_model}");
    println!("[gpu-perf] host.logical_cores  = {cores}");
    println!("[gpu-perf] host.ram_gib        = {mem_gib:.2}");
    println!("[gpu-perf] host.kernel         = {kernel}");
    println!("[gpu-perf] build.rust_profile  = {profile} (C++ physics always Release)");
    println!(
        "[gpu-perf] method.frames       = {} presented / {} requested (+600 warmup steps)",
        s.frames,
        wave7_gpu::FRAMES
    );
    println!("[gpu-perf] method.frame        = real wgpu/winit window; real A2 SceneParts (KSFO night lights + shadow); InputHub + fixed-step Simulator::step() + PFD + present");
    println!("[gpu-perf] method.display      = {}x{} window; clock forced to night for first {} frames, dusk for last {} frames (owned snapshot only)", s.width, s.height, s.night_frames, s.dusk_frames);
    println!("[gpu-perf] frame.avg_us        = {frame_avg_us:.3}  (displayed frame interval)");
    println!("[gpu-perf] frame.p99_us        = {frame_p99_us:.3}  (1% low frame time, n={}, p99 = 2nd slowest)", s.frame_interval_us.len());
    println!("[gpu-perf] fps.avg             = {fps_avg:.1}");
    println!("[gpu-perf] fps.1pct_low        = {fps_1pct_low:.1}  (= 1 / p99 frame time)");
    println!("[gpu-perf] work.avg_us         = {work_avg_us:.3}  (CPU per displayed frame: input+steps+PFD+submit)");
    println!("[gpu-perf] work.p99_us         = {work_p99_us:.3}");
    println!("[gpu-perf] physics.avg_us      = {phys_us:.3}  (raw a320_step, 10000 steps)");
    println!(
        "[gpu-perf] sim_step.avg_us     = {sim_update_mean:.3}  (all steps in one displayed frame)"
    );
    println!("[gpu-perf] sim_step.per_step_us= {per_step_us:.3}  (mean {steps_per_frame:.2} steps/frame)");
    println!("[gpu-perf] input.avg_us        = {input_mean:.3}");
    println!("[gpu-perf] integrated.avg_us   = {integrated_update_us:.3}  (input + all sim steps, per displayed frame)");
    println!("[gpu-perf] hud.avg_us          = {hud_mean:.3}  (ASCII PFD text)");
    println!("[gpu-perf] cpu.pct_one_core    = {cpu_percent_one_core:.1}%  ({cpu_ticks_0:?}->{cpu_ticks_1:?} ticks @ {ticks_per_sec}Hz / {:.3}s wall)", wall_elapsed.as_secs_f64());
    println!("[gpu-perf] cpu.pct_machine     = {cpu_percent_machine:.1}%");
    println!(
        "[gpu-perf] mem.rss_mib         = {:.1} -> {:.1}",
        rss_0.0, rss_1.0
    );
    println!("[gpu-perf] mem.peak_rss_mib    = {:.1}  (VmHWM)", rss_1.1);
    println!("[gpu-perf] gpu.backend         = {}", s.backend);
    println!("[gpu-perf] gpu.adapter         = {}", s.adapter);
    println!("[gpu-perf] gpu.frames_presented= {}", s.frames);
    println!("[gpu-perf] gpu.present_fps_wall= {present_fps_wall:.1}  (presented frames / wall incl. window setup)");
    println!("[gpu-perf] gpu.time            = {gpu_time_status}");
    println!("[gpu-perf] gpu.usage           = {gpu_status}");
    println!(
        "[gpu-perf] steps.executed      = {} (600 warmup per window)",
        s.steps
    );
    println!("[gpu-perf] =======================================================");

    // Sanity assertions: real GPU frames, finite and plausible measurements.
    assert_eq!(s.frames, expected_frames);
    assert!(!s.backend.contains("stub") && !s.backend.contains("NotImplemented"));
    assert!(frame_avg_us.is_finite() && frame_avg_us > 0.0);
    assert!(frame_p99_us.is_finite() && frame_p99_us > 0.0);
    assert!(work_avg_us.is_finite() && work_avg_us > 0.0);
    assert!(phys_us.is_finite() && phys_us > 0.0 && phys_us < 50.0);
    assert!(
        fps_1pct_low <= fps_avg * 1.05,
        "1% low FPS must not exceed mean FPS"
    );
    assert!(integrated_update_us.is_finite() && integrated_update_us > 0.0);
    assert!(s.steps > 0 && s.frames == expected_frames);
    assert!(
        cpu_percent_one_core.is_nan()
            || (cpu_percent_one_core > 0.0 && cpu_percent_one_core <= 100.0 * cores as f64)
    );
    assert!(rss_1.1 > 0.0, "peak RSS must be readable on Linux");
    assert_eq!(
        night_shadows, 0,
        "midnight scene must not submit a sun shadow pass"
    );
    assert_eq!(
        dusk_shadows, s.dusk_frames,
        "dusk scene must submit one shadow pass per frame"
    );
    assert!(
        gpu_samples.iter().all(|v| *v < 1_000_000_000),
        "implausible GPU timestamp"
    );
    common::assert_finite(&final_state.physics, "after integrated GPU scene profile");
}

#[cfg(not(feature = "gpu"))]
#[test]
fn integrated_gpu_profile_requires_gpu_feature() {
    // Loud, honest capability statement: the wave-7 GPU scene profile never
    // pretends a headless CPU iteration was a displayed GPU frame.
    assert!(!rendering::gui_available());
    eprintln!(
        "[gpu-perf] skipped: run with --features gpu for the real integrated GPU scene profile"
    );
}
