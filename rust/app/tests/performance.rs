//! Performance and resource-usage profiling for the A320 simulator.
//!
//! Three levels are measured, all runnable through Cargo. The first two are
//! the **Phase 4 headless** measurements and are kept unchanged/labelled as
//! such; the third is the new **Phase 5 GPU-feature** measurement:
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
//! 3. `integrated_gpu_simulation_full_profile` — **Phase 5**, compiled only
//!    with `--features gpu`. It drives the real `Simulator` as the
//!    `FrameSource` of a real, bounded wgpu/winit window (the same integration
//!    as `a320-sim --gui`), presents real frames on the real adapter and
//!    reports `[gpu-perf]` lines: displayed frame time (average and 1% low),
//!    physics step time, integrated update time, CPU usage, memory and an
//!    **honest** GPU-usage statement (real adapter/frames presented; utilization
//!    percent only if a counter is actually readable, never invented).
//!
//! Run (from the repository root):
//!   cargo test -p a320-sim --test performance -- --nocapture --test-threads=1
//!   cargo test --release -p a320-sim --test performance -- --nocapture --test-threads=1
//!   cargo test --features gpu -p a320-sim --test performance -- --nocapture --test-threads=1
//!   cargo test --release --features gpu -p a320-sim --test performance -- --nocapture --test-threads=1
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
//! docs/development/PERFORMANCE_PHASE5.md.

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
    (r32.atan2(r33), (-r31).clamp(-1.0, 1.0).asin(), r21.atan2(r11))
}

/// Exactly the per-step work of `Simulator::run_cruise_demo` (the default
/// controller for `fly --scenario flight`): an app-level damped pitch hold
/// applied through the documented cockpit-control channel. This controller is
/// a DEMONSTRATOR, not a simulated aircraft system or autopilot.
fn controller_step(sim: &mut simulation::Simulator) {
    let alt = sim.state.physics.altitude_m();
    let (_, theta, _) = quat_to_euler(&sim.state.physics.quat);
    let target_pitch = ((3000.0 - alt) / 400.0).clamp(-0.25, 0.25);
    let stick = ((target_pitch - theta) * 2.0
        - sim.state.physics.pqr[1] * 0.6).clamp(-1.0, 1.0);
    sim.apply_action(CockpitAction::Sidestick { roll: 0.0, pitch: stick })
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
    let profile = if cfg!(debug_assertions) { "debug" } else { "release" };
    let ticks_per_sec = clock_ticks_per_second();

    // The exact default in-flight setup used by `a320-sim fly --scenario
    // flight`: KSFO, InFlight preset, zero wind for a deterministic profile.
    let mut sim = simulation::Simulator::new().expect("simulator init");
    let mut setup = FlightSetup::new();
    setup.set_airport_icao("KSFO").expect("airport");
    setup.set_start_mode(StartMode::InFlight).expect("start mode");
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
    println!("[perf] controller.avg_us   = {:.3}  (scripted demonstrator, app-level)", mean(&controller_us));
    println!("[perf] integrated.avg_us   = {integrated_update_mean:.3}  (controller + sim step)");
    println!("[perf] hud.avg_us          = {hud_mean:.3}  (software ASCII render)");
    println!("[perf] cpu.pct_one_core    = {cpu_percent_one_core:.1}%  ({cpu_ticks_0:?}->{cpu_ticks_1:?} ticks @ {ticks_per_sec}Hz / {:.3}s wall)", wall_elapsed.as_secs_f64());
    println!("[perf] cpu.pct_machine     = {cpu_percent_machine:.1}%");
    println!("[perf] mem.rss_mib         = {:.1} -> {:.1}", rss_0.0, rss_1.0);
    println!("[perf] mem.peak_rss_mib    = {:.1}  (VmHWM)", rss_1.1);
    println!("[perf] gpu.usage           = {gpu_status}");
    println!("[perf] steps_executed      = {}", sim.step_count());
    println!("[perf] =======================================================");

    // Sanity assertions: the profiling test must genuinely run and produce
    // finite, physically plausible measurements (never silently "pass").
    assert!(frame_mean.is_finite() && frame_mean > 0.0);
    assert!(frame_p99.is_finite() && frame_p99 > 0.0);
    assert!(phys_us.is_finite() && phys_us > 0.0 && phys_us < 50.0);
    assert!(fps_1pct_low <= fps_avg * 1.05, "1% low FPS must not exceed mean FPS");
    assert!(integrated_update_mean.is_finite() && integrated_update_mean > 0.0);
    assert!(cpu_percent_one_core.is_nan() || (cpu_percent_one_core > 0.0 && cpu_percent_one_core <= 100.0 * cores as f64));
    assert!(rss_1.1 > 0.0, "peak RSS must be readable on Linux");
    assert_eq!(sim.step_count(), 600 + FRAMES as u64);
    common::assert_finite(&sim.state.physics, "after integrated profile");
}

// ---- Phase 5: COMPLETE integrated simulator WITH the real GPU backend -----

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
            let bytes = if output.status.success() { &output.stdout } else { &output.stderr };
            let text = String::from_utf8_lossy(bytes);
            let line = text.lines().find(|l| !l.trim().is_empty()).unwrap_or("(no output)");
            format!("intel_gpu_top -J -n 1 -s 100 -> {}", line.trim())
        }
        Err(e) => format!("intel_gpu_top could not be run: {e}"),
    };
    format!(
        "unavailable as a percentage: {probe}; perf_event_paranoid={paranoid}; \
         sysfs gpu_busy_percent={sysfs_busy}; this harness has no GPU timer-query \
         instrumentation. {frames_presented} real frames were submitted/presented \
         by the wgpu backend (see gpu.frames_presented / gpu.present_fps_wall); \
         no utilization figure is invented"
    )
}

/// Phase 5 headline: the complete integrated simulator as shipped by
/// `a320-sim --gui`, running with the real wgpu/winit backend.
///
/// `BenchFrameSource` mirrors `rust/app/src/gui.rs::LiveFrameSource`: real
/// `InputHub` polling -> cockpit actions -> fixed-step `Simulator::step()`
/// decoupled from display rate -> `compute_instruments` + ASCII PFD string ->
/// an owned `OwnedFrame` for the renderer. The renderer only borrows that
/// snapshot and never mutates simulation state (INTERFACES.md §6).
///
/// Unlike the Phase 4 headless tests, a "frame" here is a REAL presented
/// window frame. A missing display/GPU fails the test loudly; there is no
/// fallback to the ASCII HUD or to the `NotImplemented` GpuRenderer stub.
#[cfg(feature = "gpu")]
#[test]
fn integrated_gpu_simulation_full_profile() {
    use std::cell::RefCell;
    use std::rc::Rc;
    use std::sync::{Arc, Mutex};
    use std::time::Duration;

    use rendering::app::{run_window_test_with_source, WindowTestConfig};
    use rendering::{CameraMode, FrameSource, OwnedFrame};
    use sim_types::state::AircraftState;

    #[derive(Default)]
    struct Stats {
        /// Wall interval between successive next_frame() calls = displayed
        /// frame time (includes GPU presentation and pacing, not just CPU work).
        frame_interval_us: Vec<f64>,
        /// CPU work inside next_frame(): input poll + all sim steps + HUD text.
        work_us: Vec<f64>,
        input_us: Vec<f64>,
        sim_update_us: Vec<f64>,
        hud_us: Vec<f64>,
        steps: u64,
        frames: u64,
        final_step_count: u64,
        last_entry: Option<Instant>,
        final_state: AircraftState,
        errors: Vec<String>,
    }

    /// Real-simulator frame source; identical stepping policy to `gui.rs`.
    struct BenchFrameSource {
        sim: simulation::Simulator,
        hub: Rc<RefCell<input_audio::InputHub>>,
        last_elapsed: f64,
        stats: Arc<Mutex<Stats>>,
    }

    impl FrameSource for BenchFrameSource {
        fn next_frame(&mut self, elapsed_seconds: f64) -> OwnedFrame {
            let entry = Instant::now();
            let real_dt = (elapsed_seconds - self.last_elapsed).clamp(0.0, 0.25);
            self.last_elapsed = elapsed_seconds;

            // Real input channel -> cockpit actions -> FBW/systems.
            let t0 = Instant::now();
            let actions: Vec<CockpitAction> = self.hub.borrow_mut().poll_with_dt(real_dt);
            for action in actions {
                if let Err(e) = self.sim.apply_action(action) {
                    self.stats.lock().expect("stats mutex").errors.push(format!("action: {e}"));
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
                    self.stats.lock().expect("stats mutex").errors.push(format!("step: {e}"));
                    break;
                }
            }
            let t2 = Instant::now();

            let data = instruments::compute_instruments(&self.sim.state);
            let hud = instruments::render_pfd_ascii(&data);
            let t3 = Instant::now();

            let mut s = self.stats.lock().expect("stats mutex");
            if let Some(previous) = s.last_entry.replace(entry) {
                s.frame_interval_us.push(us(previous, entry));
            }
            s.input_us.push(us(t0, t1));
            s.sim_update_us.push(us(t1, t2));
            s.hud_us.push(us(t2, t3));
            s.work_us.push(us(t0, t3));
            s.steps += steps;
            s.frames += 1;
            s.final_step_count = self.sim.step_count();
            s.final_state = self.sim.state;
            drop(s);

            OwnedFrame {
                camera_mode: self.sim.camera.mode(),
                state: self.sim.state,
                hud,
                debug_overlay: false,
            }
        }
    }

    let (cpu_model, mem_gib, cores, kernel) = host_details();
    let profile = if cfg!(debug_assertions) { "debug" } else { "release" };
    let ticks_per_sec = clock_ticks_per_second();
    assert!(rendering::gui_available(), "gpu feature must be enabled");

    // winit 0.30 allows only one event loop per process and the bounded window
    // API clamps frames to MAX_WINDOW_TEST_FRAMES (120): one window, 120 real
    // presented frames at 60 Hz. The 1% low of 120 samples is the 2nd-slowest
    // frame — a real but noisy percentile, labelled as such in the report.
    const REQUESTED_FRAMES: u32 = 120;
    let stats = Arc::new(Mutex::new(Stats::default()));

    // Same in-flight preset as the Phase 4 profile, warmed up the same way so
    // both profiles describe the same point in the flight.
    let mut sim = simulation::Simulator::new().expect("simulator init");
    let mut setup = FlightSetup::new();
    setup.set_airport_icao("KSFO").expect("airport");
    setup.set_start_mode(StartMode::InFlight).expect("start mode");
    sim.configure(setup).expect("configure");
    sim.set_wind(270.0, 0.0);
    for _ in 0..600 {
        controller_step(&mut sim);
        sim.step().expect("warmup step");
        let _ = sim.hud();
    }
    let warm_steps = sim.step_count();

    let hub = Rc::new(RefCell::new(input_audio::InputHub::new()));
    let source = BenchFrameSource {
        sim,
        hub,
        last_elapsed: 0.0,
        stats: Arc::clone(&stats),
    };
    let config = WindowTestConfig::default()
        .with_frames(REQUESTED_FRAMES)
        .with_size(320, 240)
        .with_target_fps(60.0)
        .with_timeout(Duration::from_secs(45));

    let cpu_ticks_0 = process_cpu_ticks();
    let rss_0 = memory_mib();
    let wall_0 = Instant::now();
    let report = run_window_test_with_source(config, Box::new(source))
        .unwrap_or_else(|e| panic!("integrated GPU profile FAILED (not a pass): {e:?}"));
    let wall_elapsed = wall_0.elapsed();
    let cpu_ticks_1 = process_cpu_ticks();
    let rss_1 = memory_mib();

    assert!(report.satisfied(), "window report not satisfied: {report:?}");
    let total_presented = report.frames_presented;
    let requested_frames = report.frames_requested;
    let backend = report.backend;
    let adapter = report.adapter;
    let width = report.width;
    let height = report.height;
    let expected_frames = requested_frames as u64;
    assert_eq!(total_presented, expected_frames, "fewer real frames than requested");

    let s = stats.lock().expect("stats mutex");
    assert!(s.errors.is_empty(), "integrated errors during GPU profile: {:?}", s.errors);
    assert!(s.frames >= expected_frames, "fewer frame sources called than frames presented");
    assert_eq!(s.final_step_count, warm_steps + s.steps);

    let mut sorted_intervals = s.frame_interval_us.clone();
    sorted_intervals.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let mut sorted_work = s.work_us.clone();
    sorted_work.sort_by(|a, b| a.partial_cmp(b).unwrap());

    let frame_avg_us = mean(&s.frame_interval_us);
    let frame_p99_us = percentile(&sorted_intervals, 0.99); // 1% low frame time
    let work_avg_us = mean(&s.work_us);
    let work_p99_us = percentile(&sorted_work, 0.99);
    let input_mean = mean(&s.input_us);
    let sim_update_mean = mean(&s.sim_update_us); // all steps in one displayed frame
    let hud_mean = mean(&s.hud_us);
    let steps_per_frame = s.steps as f64 / s.frames as f64;
    let integrated_update_us = input_mean + sim_update_mean;
    let per_step_us = sim_update_mean / steps_per_frame.max(1.0);
    let phys_us = physics_update_us(); // raw a320_step, same method as Phase 4
    let fps_avg = 1_000_000.0 / frame_avg_us;
    let fps_1pct_low = 1_000_000.0 / frame_p99_us;
    // Includes bounded-window/GPU setup in the denominator: a deliberately
    // conservative, fully measured wall-clock throughput (not a GPU duty %).
    let present_fps_wall = total_presented as f64 / wall_elapsed.as_secs_f64();

    let cpu_percent_one_core = match (cpu_ticks_0, cpu_ticks_1) {
        (Some(a), Some(b)) if b >= a && wall_elapsed.as_secs_f64() > 0.0 => {
            let cpu_sec = (b - a) as f64 / ticks_per_sec as f64;
            cpu_sec / wall_elapsed.as_secs_f64() * 100.0
        }
        _ => f64::NAN,
    };
    let cpu_percent_machine = cpu_percent_one_core / cores as f64;
    let gpu_status = gpu_utilization_status(total_presented);

    println!("[gpu-perf] === A320 COMPLETE INTEGRATED SIMULATION + GPU (PHASE 5) ===");
    println!("[gpu-perf] host.cpu            = {cpu_model}");
    println!("[gpu-perf] host.logical_cores  = {cores}");
    println!("[gpu-perf] host.ram_gib        = {mem_gib:.2}");
    println!("[gpu-perf] host.kernel         = {kernel}");
    println!("[gpu-perf] build.rust_profile  = {profile} (C++ physics always Release)");
    println!("[gpu-perf] method.frames       = {} presented / {} requested (one bounded window; +600 warmup steps)", total_presented, requested_frames);
    println!("[gpu-perf] method.frame        = real wgpu/winit window; InputHub + fixed-step Simulator::step() + PFD + present");
    println!("[gpu-perf] method.display      = {}x{} target 60 fps (displayed frames, not CPU iterations)", width, height);
    println!("[gpu-perf] frame.avg_us        = {frame_avg_us:.3}  (displayed frame interval)");
    println!("[gpu-perf] frame.p99_us        = {frame_p99_us:.3}  (1% low frame time, n={} samples, p99 = 2nd slowest)", s.frame_interval_us.len());
    println!("[gpu-perf] fps.avg             = {fps_avg:.1}");
    println!("[gpu-perf] fps.1pct_low        = {fps_1pct_low:.1}  (= 1 / p99 frame time)");
    println!("[gpu-perf] work.avg_us         = {work_avg_us:.3}  (CPU per displayed frame: input+steps+PFD)");
    println!("[gpu-perf] work.p99_us         = {work_p99_us:.3}");
    println!("[gpu-perf] physics.avg_us      = {phys_us:.3}  (raw a320_step, 10000 steps)");
    println!("[gpu-perf] sim_step.avg_us     = {sim_update_mean:.3}  (all steps in one displayed frame)");
    println!("[gpu-perf] sim_step.per_step_us= {per_step_us:.3}  (mean {steps_per_frame:.2} steps/frame)");
    println!("[gpu-perf] input.avg_us        = {input_mean:.3}");
    println!("[gpu-perf] integrated.avg_us   = {integrated_update_us:.3}  (input + all sim steps, per displayed frame)");
    println!("[gpu-perf] hud.avg_us          = {hud_mean:.3}  (ASCII PFD text)");
    println!("[gpu-perf] cpu.pct_one_core    = {cpu_percent_one_core:.1}%  ({cpu_ticks_0:?}->{cpu_ticks_1:?} ticks @ {ticks_per_sec}Hz / {:.3}s wall)", wall_elapsed.as_secs_f64());
    println!("[gpu-perf] cpu.pct_machine     = {cpu_percent_machine:.1}%");
    println!("[gpu-perf] mem.rss_mib         = {:.1} -> {:.1}", rss_0.0, rss_1.0);
    println!("[gpu-perf] mem.peak_rss_mib    = {:.1}  (VmHWM)", rss_1.1);
    println!("[gpu-perf] gpu.backend         = {backend}");
    println!("[gpu-perf] gpu.adapter         = {adapter}");
    println!("[gpu-perf] gpu.frames_presented= {total_presented}");
    println!("[gpu-perf] gpu.present_fps_wall= {present_fps_wall:.1}  (presented frames / wall incl. window setup)");
    println!("[gpu-perf] gpu.usage           = {gpu_status}");
    println!("[gpu-perf] steps.executed      = {} (600 warmup per window)", s.steps);
    println!("[gpu-perf] =======================================================");

    // Sanity assertions: real GPU frames, finite and plausible measurements.
    assert_eq!(total_presented, expected_frames, "not all requested real frames were presented");
    assert!(!backend.contains("stub") && !backend.contains("NotImplemented"));
    assert!(frame_avg_us.is_finite() && frame_avg_us > 0.0);
    assert!(frame_p99_us.is_finite() && frame_p99_us > 0.0);
    assert!(work_avg_us.is_finite() && work_avg_us > 0.0);
    assert!(phys_us.is_finite() && phys_us > 0.0 && phys_us < 50.0);
    assert!(fps_1pct_low <= fps_avg * 1.05, "1% low FPS must not exceed mean FPS");
    assert!(integrated_update_us.is_finite() && integrated_update_us > 0.0);
    assert!(s.steps > 0 && s.frames >= expected_frames);
    assert!(cpu_percent_one_core.is_nan() || (cpu_percent_one_core > 0.0 && cpu_percent_one_core <= 100.0 * cores as f64));
    assert!(rss_1.1 > 0.0, "peak RSS must be readable on Linux");
    common::assert_finite(&s.final_state.physics, "after integrated GPU profile");
}

#[cfg(not(feature = "gpu"))]
#[test]
fn integrated_gpu_profile_requires_gpu_feature() {
    // Loud, honest capability statement: the Phase 5 profile never pretends a
    // headless CPU iteration was a displayed GPU frame.
    assert!(!rendering::gui_available());
    eprintln!("[gpu-perf] skipped: run with --features gpu for the real integrated GPU profile");
}
