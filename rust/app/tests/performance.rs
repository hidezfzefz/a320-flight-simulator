//! Performance and resource-usage profiling for the A320 simulator.
//!
//! Two levels are measured, both runnable through Cargo:
//!
//! 1. `average_step_time_is_under_50_microseconds` — the physics-only C ABI
//!    step cost (the original guard rail; unchanged).
//! 2. `integrated_simulation_full_profile` — the COMPLETE integrated loop as
//!    shipped by `a320-sim fly --scenario flight`: cockpit command forwarding,
//!    every subsystem in the mandated order, the C++ 6-DOF step, instruments,
//!    audio and one software-HUD render. It reports average frame time, 1% low
//!    frame time / FPS, physics update time, integrated simulation update time,
//!    CPU usage, GPU usage (unavailable) and memory consumption, together with
//!    host details.
//!
//! Run (from the repository root):
//!   cargo test -p a320-sim --test performance -- --nocapture
//!   cargo test --release -p a320-sim --test performance -- --nocapture
//!
//! The C++ library is always built in Release mode by rust/ffi/build.rs; the
//! Rust orchestration follows the Cargo profile. `cfg!(debug_assertions)` is
//! printed so every reported number is tied to its profile.
//!
//! NOTE ON SCOPE: this harness is headless. There is no display, no vsync and
//! no GPU backend (SoftwareRenderer is an ASCII HUD; GpuRenderer is a stub).
//! A "frame" here means one CPU loop iteration = demonstrator controller +
//! one 1/120 s fixed-step integrated update + one ASCII HUD render. The
//! resulting "FPS" is a CPU throughput figure, NOT displayed frame rate.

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
