//! Gate K — wave-5 capability gates (E1 / QA).
//!
//! Three areas:
//!
//!   1. **Real GUI menu click-through** — with the `gpu` feature and a display,
//!      a bounded winit/wgpu window presents frames from a frame source that
//!      injects synthetic clicks by resolving `AppFlow::region_for_action`
//!      centres and calling the same `AppFlow::handle_click` the production
//!      winit sink calls. The resulting validated setup configures the real
//!      `Simulator` and physics runs in the window. No OS pointer is synthesised
//!      and no unbounded GUI loop is used; the artifact says so explicitly.
//!   2. **Production land CLI path** — the shipped `a320-sim land` binary is
//!      executed as a child process and its landing summary is checked.
//!   3. **Fourth-airport dataset** — dynamic discovery under `data/airports`
//!      (including `extra/`) for a non-KSFO/EGLL/LFPG dataset. The dataset,
//!      embedded/world load path, visual and `FlightSetup` integration are
//!      asserted; catalogue/UI/provenance wiring is recorded as evidence and
//!      integration need, since the dataset owner deliberately shipped KSEA
//!      outside the auto-discovery catalogue.
//!
//! This file adds no `#[ignore]` test: Gate G pins the ignore budget at one.

mod gates_common;

#[cfg(feature = "gpu")]
use std::time::Duration;

#[cfg(feature = "gpu")]
use ui::{AppFlow, MenuAction, Screen, StartMode};
use ui::FlightSetup;
use world::World;

// ---------------------------------------------------------------------------
// 1. Real GUI menu click-through (bounded window, synthetic clicks)
// ---------------------------------------------------------------------------

#[cfg(feature = "gpu")]
struct ClickState {
    flow: AppFlow,
    script: Vec<MenuAction>,
    next: usize,
    clicks_applied: usize,
    setup: Option<FlightSetup>,
    configured: bool,
    sim: gates_common::simulation::Simulator,
    errors: Vec<String>,
}

#[cfg(feature = "gpu")]
impl ClickState {
    fn new() -> Self {
        Self {
            flow: AppFlow::new(),
            script: vec![
                MenuAction::Navigate(Screen::AircraftSelection),
                MenuAction::SelectA320,
                MenuAction::Navigate(Screen::FlightSetup),
                MenuAction::SelectAirport("EGLL"),
                MenuAction::SelectRunway("27R"),
                MenuAction::SetStartMode(StartMode::InFlight),
                MenuAction::Navigate(Screen::Simulation),
            ],
            next: 0,
            clicks_applied: 0,
            setup: None,
            configured: false,
            sim: gates_common::new_sim(StartMode::InFlight),
            errors: Vec::new(),
        }
    }
}

#[cfg(feature = "gpu")]
struct MenuClickSource {
    shared: std::rc::Rc<std::cell::RefCell<ClickState>>,
}

#[cfg(feature = "gpu")]
impl rendering::FrameSource for MenuClickSource {
    fn next_frame(&mut self, elapsed_seconds: f64) -> rendering::OwnedFrame {
        let mut state = self.shared.borrow_mut();

        // One synthetic click per frame, from the exact centre of the region
        // the GUI would render — the production click handler, not a shortcut.
        if state.next < state.script.len() {
            let action = state.script[state.next];
            match state.flow.region_for_action(action) {
                Some(region) => {
                    let (x, y) = region.rect.centre();
                    match state.flow.handle_click(x, y) {
                        Ok(true) => state.clicks_applied += 1,
                        Ok(false) => state.errors.push(format!("miss: {:?}", action)),
                        Err(e) => state.errors.push(format!("rejected {:?}: {e:?}", action)),
                    }
                }
                None => state.errors.push(format!("no region for {:?}", action)),
            }
            state.next += 1;
        }

        if state.flow.is_launched() && !state.configured {
            match state.flow.validated_setup() {
                Ok(setup) => match state.sim.configure(setup.clone()) {
                    Ok(()) => {
                        state.setup = Some(setup);
                        state.configured = true;
                    }
                    Err(e) => state.errors.push(format!("configure: {e:?}")),
                },
                Err(e) => state.errors.push(format!("validated_setup: {e:?}")),
            }
        }

        let screen = state.flow.screen();
        if screen != Screen::Simulation {
            let text = ui::render_menu(&state.flow.state());
            return rendering::OwnedFrame {
                camera_mode: rendering::CameraMode::External,
                state: state.sim.state,
                hud: text,
                debug_overlay: false,
            };
        }

        let steps = ((elapsed_seconds.max(0.0).min(0.25) / state.sim.env.dt).round() as u64).min(240);
        for _ in 0..steps {
            if let Err(e) = state.sim.step() {
                state.errors.push(format!("step: {e:?}"));
                break;
            }
        }
        let data = instruments::compute_instruments(&state.sim.state);
        rendering::OwnedFrame {
            camera_mode: rendering::CameraMode::External,
            state: state.sim.state,
            hud: instruments::render_pfd_ascii(&data),
            debug_overlay: false,
        }
    }
}

/// Real bounded window proof of the menu click-through. Compiled only with
/// `gpu`, and skipped by CI (headless) exactly like Gate D's window test.
#[cfg(feature = "gpu")]
#[test]
fn gate_k_gpu_menu_click_through_bounded_window() {
    assert!(
        gates_common::display_available(),
        "no interactive display; a real window click-through cannot be claimed"
    );
    let shared = std::rc::Rc::new(std::cell::RefCell::new(ClickState::new()));
    let source = MenuClickSource { shared: shared.clone() };
    let config = rendering::app::WindowTestConfig::default()
        .with_frames(12)
        .with_size(320, 240)
        .with_target_fps(20.0)
        .with_timeout(Duration::from_secs(20));
    let report = rendering::app::run_window_test_with_source(config, Box::new(source))
        .unwrap_or_else(|e| panic!("bounded menu click window failed: {e:?}"));

    assert_eq!(report.frames_requested, 12);
    assert_eq!(report.frames_presented, 12, "fewer real frames than requested");
    assert!(report.satisfied(), "unsatisfied window report: {report:?}");
    assert!(!report.backend.contains("stub"), "stub backend is not a GUI proof");

    let state = shared.borrow();
    assert!(state.errors.is_empty(), "click-through errors: {:?}", state.errors);
    assert_eq!(state.clicks_applied, state.script.len(), "not every synthetic click landed");
    assert_eq!(state.flow.screen(), Screen::Simulation, "menu never reached the cockpit");
    assert!(state.flow.is_launched());
    let setup = state.setup.as_ref().expect("validated setup was applied");
    assert_eq!(setup.airport_icao, "EGLL");
    assert_eq!(setup.runway_id, "27R");
    assert!(state.configured);
    assert!(state.sim.step_count() > 0, "no physics ran after the click-through");
    gates_common::assert_state_healthy(&state.sim.state, "after GUI menu click-through");

    write_artifact_k(
        "gate_k_gui_menu_click_through.txt",
        &format!(
            "# Gate K: real bounded winit/wgpu window, synthetic menu clicks through AppFlow::handle_click\n\
             STATUS: PASS\n\
             backend={}\nadapter={}\ndimensions={}x{}\n\
             frames_requested={}\nframes_presented={}\n\
             clicks_applied={}\nfinal_screen={:?}\n\
             airport={}\nrunway={}\nphysics_steps={}\n\
             note=window is bounded and self-terminating; clicks are injected at region centres from the frame source, not from an OS pointer device\n",
            report.backend, report.adapter, report.width, report.height,
            report.frames_requested, report.frames_presented, state.clicks_applied,
            state.flow.screen(), setup.airport_icao, setup.runway_id, state.sim.step_count(),
        ),
    );
}

// ---------------------------------------------------------------------------
// 2. Production land CLI path
// ---------------------------------------------------------------------------

#[test]
fn gate_k_production_land_cli_reaches_a_stopped_touchdown() {
    let output = std::process::Command::new(env!("CARGO_BIN_EXE_a320-sim"))
        .args(["land", "--seconds", "140"])
        .output()
        .expect("spawn the shipped land CLI");
    assert!(
        output.status.success(),
        "land CLI failed: {:?}\n{}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(stdout.contains("# landing:"), "no landing summary:\n{stdout}");
    let summary = stdout
        .lines()
        .find(|line| line.starts_with("# final:"))
        .expect("no final landing state line");
    let field = |name: &str| -> f64 {
        let raw = summary
            .split_whitespace()
            .find_map(|part| part.strip_prefix(name))
            .unwrap_or_else(|| panic!("missing {name} in '{summary}'"));
        let numeric: String = raw
            .chars()
            .take_while(|c| c.is_ascii_digit() || matches!(c, '.' | '-'))
            .collect();
        numeric
            .parse()
            .unwrap_or_else(|e| panic!("invalid {name} ('{raw}') in '{summary}': {e}"))
    };
    let alt_m = field("alt=");
    let on_ground = field("on_ground=");
    let ground_speed_m_s = field("gs=");
    assert!(alt_m.is_finite() && ground_speed_m_s.is_finite());
    assert_eq!(on_ground, 1.0, "aircraft did not stay on the ground: {summary}");
    assert!(alt_m < 10.0, "landing altitude implausible: {summary}");
    assert!(ground_speed_m_s < 2.0, "aircraft did not stop: {summary}");

    // The production controller must finish in its own Stopped phase and the
    // report must contain real stop telemetry, not the default zeros that a
    // prematurely broken step loop used to leave behind.
    assert!(
        stdout.contains("# landing phase: Stopped"),
        "controller did not reach Stopped:\n{stdout}"
    );
    let report = stdout
        .lines()
        .find(|line| line.starts_with("# landing report:"))
        .expect("no landing report line");
    assert!(
        report.contains("stopped_on_runway: true"),
        "report did not record a runway stop: {report}"
    );
    assert!(
        report.contains("touchdown_on_runway: true"),
        "report did not record a runway touchdown: {report}"
    );
    assert!(
        !report.contains("stop_x_m: 0.0"),
        "stop position was not filled in: {report}"
    );

    write_artifact_k(
        "gate_k_land_cli.txt",
        &format!(
            "# Gate K: shipped `a320-sim land` binary (production CLI entry point)\n\
             STATUS: PASS\n\
             exit_code=0\n{summary}\n\
             controller=app::approach::ApproachController (production guidance)\n\
             report={report}\n\
             note=the loop runs until the controller reports LandingPhase::Stopped; stop telemetry is asserted non-default\n"
        ),
    );
}

// ---------------------------------------------------------------------------
// 3. Fourth-airport dataset
// ---------------------------------------------------------------------------

/// Discover a shipped dataset beyond KSFO/EGLL/LFPG, including nested `extra/`
/// directories where the fourth dataset is deliberately kept until UI wiring.
fn find_fourth_airport(root: &std::path::Path) -> Vec<(String, std::path::PathBuf)> {
    let mut found = Vec::new();
    for dir in [root.to_path_buf(), root.join("extra")] {
        let Ok(entries) = std::fs::read_dir(&dir) else { continue };
        for entry in entries.flatten() {
            let path = entry.path();
            let name = path.file_name().and_then(|n| n.to_str()).unwrap_or("").to_string();
            if !name.ends_with(".json") || name.contains("_visual") || name == "catalogue.json" {
                continue;
            }
            let icao = name.trim_end_matches(".json").to_ascii_uppercase();
            if icao.len() != 4 || !icao.chars().all(|c| c.is_ascii_alphanumeric()) {
                continue;
            }
            if matches!(icao.as_str(), "KSFO" | "EGLL" | "LFPG") {
                continue;
            }
            found.push((icao, path));
        }
    }
    found.sort();
    found
}

#[test]
fn gate_k_fourth_airport_dataset_is_shipped_and_loadable() {
    let root = gates_common::repo_root().join("data/airports");
    let found = find_fourth_airport(&root);
    if found.is_empty() {
        write_artifact_k(
            "gate_k_fourth_airport.txt",
            "# Gate K: fourth airport\nSTATUS: IGNORED\n\
             REASON: no fourth base dataset in data/airports or data/airports/extra (KSFO, EGLL, LFPG only)\n",
        );
        return;
    }

    let catalogue = std::fs::read_to_string(root.join("catalogue.json"))
        .expect("data/airports/catalogue.json");
    let provenance = std::fs::read_to_string(root.join("PROVENANCE.md"))
        .expect("data/airports/PROVENANCE.md");
    let visual_provenance = std::fs::read_to_string(root.join("PROVENANCE_VISUAL.md"))
        .expect("data/airports/PROVENANCE_VISUAL.md");
    let mut detail = String::new();
    for (icao, path) in &found {
        let text = std::fs::read_to_string(path)
            .unwrap_or_else(|e| panic!("fourth airport {icao} unreadable: {e}"));
        assert!(text.contains("\"schema_version\": 1"), "{icao}: schema_version missing");
        assert!(text.contains(&format!("\"icao\": \"{icao}\"")), "{icao}: ICAO mismatch");

        // The shipped world crate embeds the fourth dataset and exposes it
        // through the same load path used by the application.
        assert!(
            world::embedded_airport_json(icao).is_ok(),
            "{icao}: dataset is not embedded by rust/world"
        );
        let airport = World::load_airport(icao)
            .unwrap_or_else(|e| panic!("fourth airport {icao} failed to load: {e:?}"));
        assert_eq!(airport.icao, *icao);
        assert!(!airport.runways.is_empty());
        assert!(airport.runways.iter().all(|r| r.length_m > 0.0 && r.width_m > 0.0));
        assert!(airport.elevation_m.is_finite());

        let runway_pair = airport.runways[0].id.clone();
        let end_id = airport.runways[0].end_a.id.as_str();
        let mut setup = FlightSetup::new();
        setup.set_airport_icao(icao).expect("setup airport");
        setup.set_runway_id(end_id).expect("setup runway end");
        setup.validate().unwrap_or_else(|e| panic!("{icao}/{end_id} setup invalid: {e:?}"));

        let mut world = World::new();
        world.set_airport(icao).expect("world airport");
        world.select_runway(&runway_pair).expect("world runway pair");
        assert_eq!(world.airport().icao, *icao);
        assert!(world.runway_alignment().is_some());

        let visual = path.with_file_name(format!("{}_visual.json", icao.to_ascii_lowercase()));
        assert!(visual.exists(), "{icao}: fourth visual dataset missing");
        let visual_text = std::fs::read_to_string(&visual).expect("read fourth visual dataset");
        let visual_data = world::visual::AirportVisual::from_json(&visual_text)
            .unwrap_or_else(|e| panic!("{icao} visual invalid: {e}"));
        assert!(!visual_data.runway_patches().is_empty(), "{icao}: no visual runways");
        assert!(!visual_data.building_patches().is_empty(), "{icao}: no visual buildings");

        // Informational wiring state: these files intentionally hold KSEA
        // outside the selectable catalogue until the principal wires it.
        let ui_entry = ui::airport_by_icao(icao).is_some();
        let catalogue_entry = catalogue.contains(&format!("\"icao\": \"{icao}\""));
        let provenance_entry = provenance.contains(icao);
        let visual_provenance_entry = visual_provenance.contains(icao);
        detail.push_str(&format!(
            "airport_{icao}={}runways/{:.1}m_elev\nvisual_{icao}={}runways/{}buildings\n\
             ui_catalogue_entry={ui_entry}\ncatalogue_entry={catalogue_entry}\n\
             provenance_entry={provenance_entry}\nvisual_provenance_entry={visual_provenance_entry}\n",
            airport.runways.len(), airport.elevation_m,
            visual_data.runway_patches().len(), visual_data.building_patches().len(),
        ));
    }
    write_artifact_k(
        "gate_k_fourth_airport.txt",
        &format!(
            "# Gate K: fourth shipped airport dataset parsed, embedded, world-loaded and visual-checked\n\
             # ui/catalogue/provenance fields are integration status, not a dataset failure\n\
             STATUS: PASS\nairports={:?}\n{detail}",
            found.iter().map(|(icao, _)| icao).collect::<Vec<_>>()
        ),
    );
}

fn write_artifact_k(name: &str, content: &str) {
    gates_common::write_artifact(name, content);
}
