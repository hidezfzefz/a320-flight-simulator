//! Gate H — new-wave behaviour (E1 QA).
//!
//! Covers the capabilities landing in the second wave with the same honesty
//! rule as the other gates: every assertion here runs against real public
//! APIs, and a capability that has not landed yet is reported as IGNORED in a
//! telemetry artifact (never as a pass). The Phase 4 acceptance script reads
//! those artifacts and refuses to call Gate H PASS while any area is IGNORED.
//!
//! Areas:
//!   1. audio events   — real state/input edges -> queue -> mixer (this file)
//!   2. UI flow        — `ui::AppFlow` validated setup -> real Simulator
//!   3. cockpit raster — capability probe; pixel rasterisation is not landed yet
//!   4. second airport — dynamically discovered dataset + visual + UI catalogue
//!
//! This file deliberately adds no `#[ignore]`: Gate G pins the ignore budget.

mod gates_common;

use std::cell::RefCell;
use std::path::{Path, PathBuf};
use std::rc::Rc;

use gates_common::{assert_state_healthy, step_n, write_artifact};
use input_audio::{AudioEventQueue, AudioMixer, AudioSystem, ControlState, SoundEvent};
use sim_types::Environment;
use ui::{AppFlow, FlightSetup, Screen, StartMode, TimeOfDay, WeatherPreset};
use world::visual::AirportVisual;
use world::World;

/// Mixer that records into shared cells so the test can inspect what the
/// object-safe `AudioMixer` trait received without any audio device or asset.
#[derive(Clone, Default)]
struct RecordingMixer {
    played: Rc<RefCell<Vec<SoundEvent>>>,
    stopped: Rc<RefCell<Vec<SoundEvent>>>,
}

impl AudioMixer for RecordingMixer {
    fn play(&mut self, event: SoundEvent) {
        self.played.borrow_mut().push(event);
    }
    fn stop(&mut self, event: SoundEvent) {
        self.stopped.borrow_mut().push(event);
    }
}

fn env() -> Environment {
    Environment {
        dt: 1.0 / 120.0,
        time_of_day_s: 43_200.0,
        sea_level_pressure_pa: 101_325.0,
        sea_level_temperature_k: 288.15,
    }
}

/// Run a fixed input/state sequence and return everything the mixer saw.
fn audio_sequence() -> (Vec<SoundEvent>, Vec<SoundEvent>) {
    let mut sim = gates_common::new_sim(StartMode::InFlight);
    sim.set_ap(false);
    step_n(&mut sim, 60, true);
    let baseline = sim.state;

    let played = Rc::new(RefCell::new(Vec::new()));
    let stopped = Rc::new(RefCell::new(Vec::new()));
    let mixer = RecordingMixer { played: Rc::clone(&played), stopped: Rc::clone(&stopped) };
    let mut audio = AudioSystem::new(Box::new(mixer));

    // One-shot input edges are queued, then drained by `update`.
    let before = ControlState::default();
    let mut after = before;
    after.gear_down = true;
    after.flaps_down = true;
    after.engine_start = true;
    audio.notify_control_changes(&before, &after);
    assert_eq!(audio.queue().len(), 4, "gear+click, flap click, engine start");

    // State-derived edges: a stall and a fresh warning are one-shot cues.
    let mut snapshot = baseline;
    snapshot.physics.alpha_rad = 0.4;
    snapshot.physics.eas_m_s = 120.0;
    snapshot.warnings = 1;
    let expected_snapshot = snapshot;
    audio.update(&mut snapshot, &env()).expect("audio update");
    assert_eq!(snapshot, expected_snapshot, "audio must not write AircraftState");
    audio.update(&mut snapshot, &env()).expect("audio update again");
    assert_eq!(snapshot, expected_snapshot, "second update also read-only");

    let trace = (played.borrow().clone(), stopped.borrow().clone());
    trace
}

#[test]
fn gate_h_audio_events_drive_the_mixer_without_writing_state() {
    let (events, _stopped) = audio_sequence();
    for expected in [
        SoundEvent::Gear,
        SoundEvent::Click,
        SoundEvent::EngineStart,
        SoundEvent::Stall,
        SoundEvent::Warning,
    ] {
        assert!(events.contains(&expected), "missing {expected:?} in {events:?}");
    }

    // Determinism: identical sequences produce identical event traces.
    let (again, _) = audio_sequence();
    assert_eq!(events, again, "audio event trace must be deterministic");

    // Queue preserves FIFO order and drains exactly once.
    let mut queue = AudioEventQueue::new();
    queue.push(SoundEvent::Click);
    queue.push(SoundEvent::Gear);
    let mut recorder = RecordingMixer::default();
    assert_eq!(queue.drain_into(&mut recorder), 2);
    assert_eq!(*recorder.played.borrow(), vec![SoundEvent::Click, SoundEvent::Gear]);
    assert!(queue.is_empty());
    assert_eq!(queue.drain_into(&mut recorder), 0);

    write_artifact("gate_h_audio_events.txt", &format!(
        "# Gate H: real input/state -> audio-event pipeline (recording mixer, no audio device)\n\
         STATUS: PASS\n\
         events={events:?}\n\
         read_only_state=true\n\
         deterministic={}\n",
        events == again,
    ));
}

#[test]
fn gate_h_ui_flow_produces_a_validated_setup_for_the_real_simulator() {
    let mut flow = AppFlow::new();
    assert_eq!(flow.screen(), Screen::MainMenu);
    assert!(flow.validated_setup().is_err(), "empty setup must be rejected");

    flow.navigate(Screen::AircraftSelection).expect("navigate");
    flow.select_a320().expect("select A320");
    flow.navigate(Screen::FlightSetup).expect("navigate");
    assert!(flow.select_airport("ZZZZ").is_err(), "unknown airport must be rejected");
    flow.select_airport("KSFO").expect("KSFO");
    assert!(flow.select_runway("08L").is_err(), "runway from another airport must be rejected");
    flow.select_runway("28R").expect("28R");
    flow.configure_weather(WeatherPreset::Rain).expect("weather");
    flow.configure_time(TimeOfDay::Night).expect("time");
    flow.configure_start_mode(StartMode::InFlight).expect("start mode");
    flow.configure_speed(1.5).expect("speed");

    let setup: FlightSetup = flow.validated_setup().expect("validated setup");
    assert_eq!(setup.airport_icao, "KSFO");
    assert_eq!(setup.runway_id, "28R");

    // The flow result must be directly usable by the real simulator.
    let mut sim = gates_common::simulation::Simulator::new().expect("Simulator::new");
    sim.configure(setup.clone()).expect("configure from AppFlow output");
    step_n(&mut sim, 30, true);
    assert_state_healthy(&sim.state, "after AppFlow-configured flight");

    flow.enter_cockpit().expect("enter cockpit");
    assert!(flow.is_launched());
    flow.pause().expect("pause");
    assert_eq!(flow.screen(), Screen::PauseMenu);
    flow.resume().expect("resume");
    flow.debrief().expect("debrief");
    flow.restart_flight().expect("restart");
    assert_eq!(flow.screen(), Screen::Simulation, "restart reuses validated setup");

    write_artifact("gate_h_ui_flow.txt", &format!(
        "# Gate H: AppFlow validated launch -> real simulator (no silent autopilot)\n\
         STATUS: PASS\n\
         airport=KSFO\nrunway=28R\nstart_mode={}\nweather={}\ntime={}\n\
         simulator_steps={}\nscreen_after_restart={:?}\n",
        setup.start_mode.as_str(), setup.weather.as_str(), setup.time_of_day.as_str(),
        sim.step_count(), flow.screen(),
    ));
}

/// Dynamically discover every shipped airport beyond KSFO. When another
/// dataset lands, this test upgrades itself without a source change: it loads
/// the dataset, checks the UI catalogue and parses the optional visual data.
#[test]
fn gate_h_second_airport_dataset_and_visual_are_loadable() {
    let dir = gates_common::repo_root().join("data/airports");
    let mut icaos = Vec::new();
    for entry in std::fs::read_dir(&dir).expect("data/airports") {
        let path = entry.expect("dir entry").path();
        let name = path.file_name().and_then(|n| n.to_str()).unwrap_or("").to_string();
        if !name.ends_with(".json") || name.contains("_visual") || name.eq_ignore_ascii_case("ksfo.json") {
            continue;
        }
        let icao = name.trim_end_matches(".json").to_ascii_uppercase();
        if icao.len() == 4 && icao.chars().all(|c| c.is_ascii_alphanumeric()) {
            icaos.push(icao);
        }
    }
    icaos.sort();
    if icaos.is_empty() {
        write_artifact("gate_h_second_airport.txt",
            "# Gate H: second airport\nSTATUS: IGNORED\nREASON: no non-KSFO dataset in data/airports; catalogue entries alone are placeholders\n");
        return;
    }

    let mut detail = String::new();
    for icao in &icaos {
        let airport = World::load_airport(icao)
            .unwrap_or_else(|e| panic!("second airport {icao} failed to load: {e:?}"));
        assert_eq!(airport.icao, *icao, "dataset ICAO mismatch");
        assert!(!airport.runways.is_empty(), "{icao} has no runways");
        assert!(airport.runways.iter().all(|r| r.length_m > 0.0 && r.width_m > 0.0));
        assert!(airport.elevation_m.is_finite());

        // Datasets name a physical runway ("09L/27R"); the UI catalogue and
        // FlightSetup form use single threshold ids ("09L"), so use an end id.
        let runway_pair = &airport.runways[0].id;
        let end_id = airport.runways[0].end_a.id.as_str();
        let info = ui::airport_by_icao(icao)
            .unwrap_or_else(|| panic!("catalogue is missing landed airport {icao}"));
        assert_eq!(info.icao, *icao);
        assert!(ui::is_known_runway(icao, end_id), "{icao}/{end_id} missing from UI catalogue");

        let mut setup = FlightSetup::new();
        setup.set_airport_icao(icao).expect("setup airport");
        setup.set_runway_id(end_id).expect("setup runway end");
        setup.validate().expect("validated second-airport setup");

        let mut world = World::new();
        world.set_airport(icao).expect("world airport");
        world.select_runway(runway_pair).expect("world runway pair");
        assert_eq!(world.airport().icao, *icao);
        assert!(world.runway_alignment().is_some());

        let visual_path = dir.join(format!("{}_visual.json", icao.to_ascii_lowercase()));
        if visual_path.exists() {
            let text = std::fs::read_to_string(&visual_path).expect("read visual dataset");
            let visual = AirportVisual::from_json(&text)
                .unwrap_or_else(|e| panic!("{icao} visual dataset invalid: {e}"));
            assert!(!visual.runway_patches().is_empty(), "{icao} visual has no runways");
            assert!(!visual.building_patches().is_empty(), "{icao} visual has no buildings");
            let again = AirportVisual::from_json(&text).expect("parse again");
            assert_eq!(visual.canonical_fingerprint(), again.canonical_fingerprint());
            detail.push_str(&format!("visual_{icao}={}runways/{}buildings\n",
                visual.runway_patches().len(), visual.building_patches().len()));
        } else {
            detail.push_str(&format!("visual_{icao}=absent (optional in v1)\n"));
        }
        detail.push_str(&format!("airport_{icao}={}runways/{:.1}m_elev\n",
            airport.runways.len(), airport.elevation_m));
    }

    write_artifact("gate_h_second_airport.txt", &format!(
        "# Gate H: shipped second airport dataset(s) parsed, catalogued and visual-checked\n\
         STATUS: PASS\n\
         airports={:?}\n{detail}",
        icaos,
    ));
}

/// Honest capability probe for cockpit raster output. Buffer/font primitives
/// and a backend-neutral `DisplayList` are not a raster renderer: this gate
/// reports IGNORED until a public DisplayList-to-pixel API is wired into the
/// cockpit crate and covered by owning-crate tests.
#[test]
fn gate_h_cockpit_raster_output_capability() {
    let root = gates_common::repo_root().join("rust/cockpit/src");
    let lib = std::fs::read_to_string(root.join("lib.rs")).expect("cockpit lib.rs");
    let module_wired = lib.lines().any(|line| {
        let t = line.trim();
        t.starts_with("pub mod raster") || t.starts_with("mod raster")
            || t.starts_with("pub use raster")
    });
    let mut renderers = Vec::new();
    let mut tests = Vec::new();
    collect_raster_markers(&root, &mut renderers, &mut tests);

    if !module_wired || renderers.is_empty() || tests.len() < 4 {
        let reason = if !module_wired || renderers.is_empty() {
            "no public DisplayList-to-pixel raster renderer wired into rust/cockpit/src (only backend-neutral DisplayList, ASCII fallback and pixel/font primitives)"
        } else {
            "cockpit raster renderer exists but fewer than four owning-crate raster tests were found"
        };
        write_artifact("gate_h_cockpit_raster.txt", &format!(
            "# Gate H: cockpit raster output\nSTATUS: IGNORED\nREASON: {reason}\nmodule_wired={module_wired}\nrenderers={renderers:?}\ntests={tests:?}\n"
        ));
        return;
    }

    // Owning-crate tests exist and are executed by `cargo test --workspace`;
    // Gate H verifies they are present and keeps their markers in the artifact.
    write_artifact("gate_h_cockpit_raster.txt", &format!(
        "# Gate H: cockpit raster output (owning-crate tests execute in cargo test --workspace)\n\
         STATUS: PASS\nmodule_wired={module_wired}\nrenderers={renderers:?}\ntests={tests:?}\n"
    ));
}

fn collect_raster_markers(dir: &Path, renderers: &mut Vec<String>, tests: &mut Vec<String>) {
    let Ok(entries) = std::fs::read_dir(dir) else { return; };
    for entry in entries.flatten() {
        let path: PathBuf = entry.path();
        if path.is_dir() {
            collect_raster_markers(&path, renderers, tests);
            continue;
        }
        if path.extension().and_then(|e| e.to_str()) != Some("rs") {
            continue;
        }
        let raster_file = path.to_string_lossy().contains("/raster/");
        let Ok(src) = std::fs::read_to_string(&path) else { continue; };
        for line in src.lines() {
            let t = line.trim();
            let lower = t.to_ascii_lowercase();
            // Owning-crate raster unit tests (executed by cargo test --workspace).
            if raster_file && t.starts_with("#[test]") {
                tests.push(format!("{}: raster unit test", path.display()));
            }
            let raster_word = ["raster", "pixel", "rgba", "bitmap", "framebuffer"]
                .iter().any(|k| lower.contains(k));
            if !raster_word {
                continue;
            }
            // A renderer, not just a pixel buffer / glyph primitive.
            if t.starts_with("pub fn render") {
                renderers.push(format!("{}: {t}", path.display()));
            }
        }
    }
}
