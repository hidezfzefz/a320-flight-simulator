//! Integrated fixed-step simulation orchestrator.
//!
//! Owns every subsystem instance and executes the mandatory update order
//! defined in `docs/architecture/INTERFACES.md` §6. Frame-rate consumers
//! (renderer, UI, audio) only read the resulting state.

use autoflight::Autoflight;
use cockpit::{Cockpit, CockpitAction, CockpitControls};
use electrical::Electrical;
use fuel_env::FuelEnv;
use hydraulics::Hydraulics;
use instruments::{compute_instruments, InstrumentData};
use navigation::Navigation;
use rendering::{CameraMode, CameraRig, FrameData, Renderer, SoftwareRenderer};
use sim_core::PhysicsDriver;
use sim_types::state::{AircraftState, Environment};
use sim_types::units::{kt_to_m_s, rad_to_deg};
use sim_types::{SimError, Subsystem};
use ui::{FlightSetup, StartMode, UiState};
use weather::Weather;
use world::World;

/// Complete integrated simulator. Not `Sync`: the C++ model is single-threaded.
pub struct Simulator {
    pub state: AircraftState,
    pub env: Environment,
    pub setup: FlightSetup,
    pub ui: UiState,
    pub controls: CockpitControls,

    pub physics: PhysicsDriver,
    pub weather: Weather,
    pub world: World,
    pub electrical: Electrical,
    pub fuel: FuelEnv,
    pub hydraulics: Hydraulics,
    pub fbw: fbw::FlyByWire,
    pub autoflight: Autoflight,
    pub navigation: Navigation,
    pub instruments: instruments::Instruments,
    pub cockpit: Cockpit,
    pub audio: input_audio::AudioSystem,
    pub camera: CameraRig,
    pub renderer: SoftwareRenderer,

    step_count: u64,
    engine_start_seconds: f64,
    engine_fuel_on: [bool; 2],
    demo_trim: f64,
    // FCU mode buttons are edges. Re-applying them every step would override
    // an armed/captured LOC or G/S mode, so remember the previous latch state.
    prev_fcu_heading_mode: bool,
    prev_fcu_alt_hold: bool,
    prev_fcu_nav_mode: bool,
    prev_fcu_approach_armed: bool,
}

impl Simulator {
    /// Construct with the default KSFO airport and a cold-and-dark aircraft.
    pub fn new() -> Result<Self, SimError> {
        let mut setup = FlightSetup::new();
        setup.set_airport_icao("KSFO")?;
        setup.validate()?;

        let state = AircraftState {
            physics: sim_types::state::A320PhysicsState::parked(),
            ..Default::default()
        };
        let env = Environment {
            dt: 1.0 / 120.0,
            time_of_day_s: 12.0 * 3600.0,
            sea_level_pressure_pa: sim_types::units::P0_PA,
            sea_level_temperature_k: sim_types::units::T0_K,
        };

        let physics = PhysicsDriver::new()?;
        let mut world = World::new();
        world.set_airport("KSFO")?;
        let alignment = world.runway_alignment();
        let navigation = match alignment {
            Some(a) => Navigation::with_origin(
                a.origin_lat_deg, a.origin_lon_deg, a.origin_elevation_m)?,
            None => Navigation::new(),
        };

        // Default stays headless/deterministic. The `audio` feature enables
        // the real cpal backend when a device exists, with a NullAudio
        // fallback so tests and CI never require hardware.
        #[cfg(feature = "audio")]
        let mut audio = match input_audio::cpal_audio::CpalMixer::new() {
            Ok(mixer) => input_audio::AudioSystem::new(Box::new(mixer)),
            Err(_) => input_audio::AudioSystem::new(Box::new(input_audio::NullAudio::new())),
        };
        #[cfg(not(feature = "audio"))]
        let mut audio = input_audio::AudioSystem::new(Box::new(input_audio::NullAudio::new()));

        // Required cross-subsystem wiring (see STATE_OWNERSHIP.md).
        physics_init(&mut audio);

        Ok(Self {
            state,
            env,
            setup,
            ui: UiState::new(),
            controls: CockpitControls::default(),
            physics,
            weather: Weather::new_with_seed(0xA320),
            world,
            electrical: Electrical::new(),
            fuel: FuelEnv::new(),
            hydraulics: Hydraulics::new(),
            fbw: fbw::FlyByWire::new(),
            autoflight: Autoflight::new(),
            navigation,
            instruments: instruments::Instruments::new(),
            cockpit: Cockpit::new(),
            audio,
            camera: CameraRig::new(),
            renderer: SoftwareRenderer::new(),
            step_count: 0,
            engine_start_seconds: 0.0,
            engine_fuel_on: [false; 2],
            demo_trim: 1.2,
            prev_fcu_heading_mode: false,
            prev_fcu_alt_hold: false,
            prev_fcu_nav_mode: false,
            prev_fcu_approach_armed: false,
        })
    }

    /// Configure airport, runway, weather and starting condition.
    pub fn configure(&mut self, setup: FlightSetup) -> Result<(), SimError> {
        let mut setup = setup;
        setup.validate()?;
        self.world.set_airport(&setup.airport_icao)?;
        // A flight-setup preset may name a runway from another airport; use
        // the first runway of the selected airport when there is no match.
        if self.world.airport().runway(&setup.runway_id).is_none() {
            if let Some(first) = self.world.airport().runways.first() {
                setup.runway_id = first.id.clone();
            }
        }
        if !setup.runway_id.is_empty() {
            self.world.select_runway(&setup.runway_id)?;
        }
        self.setup = setup.clone();
        if let Some(a) = self.world.runway_alignment() {
            self.navigation = Navigation::with_origin(
                a.origin_lat_deg, a.origin_lon_deg, a.origin_elevation_m)?;
            // Align the aircraft with the runway heading. A yaw quaternion
            // uses HALF angles: (cos(psi/2), 0, 0, sin(psi/2)).
            let psi = a.heading_true_deg.to_radians() * 0.5;
            self.state.physics.quat = [psi.cos(), 0.0, 0.0, psi.sin()];
        }

        match setup.weather {
            ui::WeatherPreset::Clear => {
                self.weather.set_wind(270.0, 8.0);
                self.weather.set_turbulence(0.02);
                self.weather.set_visibility(20_000.0);
            }
            ui::WeatherPreset::Rain => {
                self.weather.set_wind(240.0, 18.0);
                self.weather.set_turbulence(0.25);
                self.weather.set_precipitation(8.0);
                self.weather.set_visibility(4_000.0);
            }
            ui::WeatherPreset::Thunderstorm | ui::WeatherPreset::Fog => {
                self.weather.set_wind(210.0, 30.0);
                self.weather.set_turbulence(0.55);
                self.weather.set_precipitation(20.0);
                self.weather.set_visibility(1_500.0);
            }
            ui::WeatherPreset::Overcast => {
                self.weather.set_wind(240.0, 14.0);
                self.weather.set_turbulence(0.12);
                self.weather.set_visibility(8_000.0);
            }
        }

        self.apply_start_mode(setup.start_mode)?;
        Ok(())
    }

    fn apply_start_mode(&mut self, mode: StartMode) -> Result<(), SimError> {
        match mode {
            StartMode::ColdAndDark => {
                self.controls.switches.external_power = false;
                self.controls.switches.apu_master = false;
                self.controls.switches.apu_start = false;
                self.engine_fuel_on = [false; 2];
                for e in 0..2 { self.physics.set_engine_control(e, false, false, false)?; }
            }
            StartMode::Powered => {
                self.controls.switches.external_power = true;
                self.engine_fuel_on = [false; 2];
                for e in 0..2 { self.physics.set_engine_control(e, false, false, false)?; }
            }
            StartMode::ReadyForTakeoff => {
                self.controls.switches.external_power = true;
                self.controls.gear_lever = cockpit::GearLeverPosition::Down;
                self.controls.flap_handle = cockpit::FlapDetent::D2;
                self.controls.throttle_levers = [1.0, 1.0];
                self.fuel.set_pumps(true);
                self.engine_fuel_on = [true; 2];
                // Count UP from ~0 to 14 s; initialising at 14 would release
                // the starter on the very first step.
                self.engine_start_seconds = 1e-9;
                for e in 0..2 { self.physics.set_engine_control(e, true, true, true)?; }
            }
            StartMode::InFlight => {
                self.state.physics.position_ned[2] = -3000.0;
                // Velocity must point along the runway heading, otherwise
                // the aircraft starts with a 180-degree sideslip and tumbles.
                let (_, _, psi) = quat_to_euler(&self.state.physics.quat);
                // 280 kt EAS is a defensible clean level-flight speed for a
                // 64 t A320 in this model; 220 kt cannot sustain level flight
                // with the documented CL estimates.
                let speed = kt_to_m_s(280.0);
                self.state.physics.velocity_ned[0] = speed * psi.cos();
                self.state.physics.velocity_ned[1] = speed * psi.sin();
                self.state.physics.on_ground = 0;
                self.controls.gear_lever = cockpit::GearLeverPosition::Up;
                self.controls.throttle_levers = [0.85, 0.85];
                // Engage the autopilot for the in-flight preset: selected
                // altitude and heading drive guidance through FBW.
                self.controls.fcu.selected_altitude_ft = 10_000.0;
                // Hold the runway/initial heading, not an arbitrary 0 deg.
                self.controls.fcu.selected_heading_deg =
                    rad_to_deg(psi).rem_euclid(360.0);
                self.controls.fcu.selected_speed_kt = 280.0;
                self.controls.fcu.ap1_engaged = true;
                self.controls.fcu.flight_director_on = true;
                self.controls.fcu.altitude_hold = true;
                self.controls.fcu.heading_mode = true;
                self.controls.fcu.auto_thrust_armed = true;
                self.fuel.set_pumps(true);
                self.controls.switches.external_power = true;
                self.engine_fuel_on = [true; 2];
                // Count UP from ~0 to 14 s; initialising at 14 would release
                // the starter on the very first step.
                self.engine_start_seconds = 1e-9;
                for e in 0..2 { self.physics.set_engine_control(e, true, true, true)?; }
            }
        }
        self.physics.reset(&self.state)?;
        Ok(())
    }

    /// Apply a cockpit interaction; the action changes `CockpitControls`, which
    /// is forwarded to owning subsystems at the start of the next step.
    pub fn apply_action(&mut self, action: CockpitAction) -> Result<(), SimError> {
        self.cockpit.apply_action(action, &mut self.state, &mut self.controls)
    }

    /// Forward every cockpit control intent to the owning subsystem.
    /// This is the only path by which user interaction changes simulated state.
    fn forward_controls(&mut self) -> Result<(), SimError> {
        let c = self.controls.clone();
        let sw = c.switches;

        // Electrical & APU.
        self.electrical.set_external_power(sw.external_power);
        self.electrical.set_apu_master(sw.apu_master);
        self.electrical.set_apu_start(sw.apu_start);

        // Engine start selectors: Off / Crank / Start / Ignition.
        use cockpit::EngineStartMode as Mode;
        for engine in cockpit::EngineId::ALL {
            let idx = engine.index();
            let mode = sw.engine_start_mode(engine);
            let starting = self.engine_start_seconds > 0.0;
            let fuel = starting || self.engine_fuel_on[idx]
                || matches!(mode, Mode::Start | Mode::Ignition);
            let starter = starting || matches!(mode, Mode::Crank | Mode::Start | Mode::Ignition);
            self.physics.set_engine_control(idx, fuel, starter, starter)?;
        }

        // Fuel pumps and bleed air.
        let pumps = sw.fuel_pump(cockpit::FuelPump::MainLeft)
            || sw.fuel_pump(cockpit::FuelPump::MainRight);
        self.fuel.set_pumps(pumps);
        self.fuel.set_bleed(0, sw.air_conditioning(cockpit::AirConditioning::Bleed1));
        self.fuel.set_bleed(1, sw.air_conditioning(cockpit::AirConditioning::Bleed2));
        self.fuel.set_apu_bleed(self.electrical.apu_bleed_available());
        self.fuel.set_pack(if sw.air_conditioning(cockpit::AirConditioning::Pack1) { 1.0 } else { 0.0 });

        // Hydraulics / landing gear / brakes.
        self.hydraulics.set_gear_lever(c.gear_lever == cockpit::GearLeverPosition::Down);
        self.hydraulics.set_brake(c.brake_pedal_left.max(c.brake_pedal_right));
        self.hydraulics.set_parking_brake(c.parking_brake_set);

        // Sidestick, rudder and throttles.
        self.fbw.set_sidestick(c.sidestick_pitch, c.sidestick_roll);
        self.fbw.set_rudder(c.rudder_pedal);
        self.fbw.set_pitch_trim(c.pitch_trim);
        self.state.physics.throttle = c.throttle_levers;
        self.state.physics.spoiler = c.speedbrake_extension;
        // Flap/slat handle detents -> effective deflection (engineering
        // estimates; no Airbus aerodynamic data is available).
        let flap_deg = match c.flap_handle {
            cockpit::FlapDetent::D0 => 0.0,
            cockpit::FlapDetent::D1 => 10.0,
            cockpit::FlapDetent::D2 => 15.0,
            cockpit::FlapDetent::D3 => 20.0,
            cockpit::FlapDetent::Full => 35.0,
        };
        self.state.physics.flap_rad = flap_deg * sim_types::units::DEG_TO_RAD;
        self.state.physics.slat_rad = if flap_deg > 0.0 {
            0.7 * self.state.physics.flap_rad
        } else { 0.0 };

        // FCU / autoflight.
        self.autoflight.request_ap(c.fcu.ap1_engaged || c.fcu.ap2_engaged);
        self.autoflight.request_fd(c.fcu.flight_director_on);
        self.autoflight.set_auto_thrust(c.fcu.auto_thrust_armed);
        let _ = self.autoflight.set_selected_heading_deg(c.fcu.selected_heading_deg);
        let _ = self.autoflight.set_selected_altitude_ft(c.fcu.selected_altitude_ft);
        let _ = self.autoflight.set_selected_speed_kt(c.fcu.selected_speed_kt);
        // FCU mode buttons are edges in the real aircraft; these selectors
        // are idempotent in the autoflight model and safe to call each step.
        if c.fcu.heading_mode && !self.prev_fcu_heading_mode {
            self.autoflight.select_heading();
        }
        if c.fcu.altitude_hold && !self.prev_fcu_alt_hold {
            self.autoflight.select_alt_hold();
        }
        if c.fcu.nav_mode && !self.prev_fcu_nav_mode {
            self.autoflight.select_nav();
        }
        if c.fcu.approach_armed && !self.prev_fcu_approach_armed {
            self.autoflight.select_approach();
        }
        self.prev_fcu_heading_mode = c.fcu.heading_mode;
        self.prev_fcu_alt_hold = c.fcu.altitude_hold;
        self.prev_fcu_nav_mode = c.fcu.nav_mode;
        self.prev_fcu_approach_armed = c.fcu.approach_armed;

        // Camera: cockpit panel positions map to the four rig modes.
        let mode = match c.active_camera {
            cockpit::CameraId::Exterior => CameraMode::External,
            cockpit::CameraId::Wide | cockpit::CameraId::Captain
            | cockpit::CameraId::FirstOfficer | cockpit::CameraId::Overhead
            | cockpit::CameraId::Pedestal | cockpit::CameraId::Pfd
            | cockpit::CameraId::Nd | cockpit::CameraId::Ecam => CameraMode::Cockpit,
        };
        self.camera.set_mode(mode);

        // MCDU entries are a UI buffer until a full ARINC-424 FMS is available.
        Ok(())
    }

    /// One fixed simulation step, in the mandated subsystem order.
    pub fn step(&mut self) -> Result<(), SimError> {
        let dt = self.env.dt;
        self.env.time_of_day_s += dt;
        self.state.t += dt;

        self.forward_controls()?;

        // 1. Weather -> environment inputs.
        self.weather.update(&mut self.state, &self.env)?;
        // 2. World -> terrain elevation.
        self.world.update(&mut self.state, &self.env)?;
        // 3. Electrical.
        self.electrical.update(&mut self.state, &self.env)?;
        // 4. Fuel / pneumatic / environmental.
        self.fuel.update(&mut self.state, &self.env)?;
        let mc = self.fuel.mass_cg_recommendation();
        if mc.mass_kg.is_finite() && mc.mass_kg > 0.0 {
            self.state.physics.mass_kg = mc.mass_kg;
            self.state.physics.cg_offset = mc.cg_offset;
        }
        // 5. Hydraulics -> gear / brakes / steering.
        self.hydraulics.update(&mut self.state, &self.env)?;
        // 6. Fly-by-wire -> control surface deflections.
        self.fbw.update(&mut self.state, &self.env)?;
        // 7. Autoflight -> modes and optional guidance override.
        self.autoflight.update(&mut self.state, &self.env)?;
        if self.state.autoflight.engaged {
            // Autoflight guidance returns TARGET ATTITUDES (rad); FBW normal
            // law expects stick inputs that demand a roll/pitch RATE. Convert
            // with a damped proportional loop instead of feeding angles in
            // directly (the two quantities are not interchangeable).
            let (target_roll, target_pitch, throttle) =
                self.autoflight.guidance(&self.state);
            let (phi, theta, _) = quat_to_euler(&self.state.physics.quat);
            // Conservative gains: FBW rate demand is ~15 deg/s per unit of
            // stick, so an attitude error of 10 deg needs only ~0.25 stick.
            let pitch_stick = ((target_pitch - theta).clamp(-0.2, 0.2) * 1.2
                - self.state.physics.pqr[1] * 0.9).clamp(-0.7, 0.7);
            let roll_stick = ((target_roll - phi).clamp(-0.3, 0.3) * 1.0
                - self.state.physics.pqr[0] * 0.9).clamp(-0.7, 0.7);
            self.fbw.set_sidestick(pitch_stick, roll_stick);
            self.fbw.update(&mut self.state, &self.env)?;
            if self.state.autoflight.auto_thrust {
                self.state.physics.throttle = [throttle, throttle];
            }
        }
        // 8. Navigation.
        self.navigation.update(&mut self.state, &self.env)?;
        // 9. C++ physics.
        self.physics.step(&mut self.state, dt)?;
        // 10. Instruments (read-only cache).
        self.instruments.update(&mut self.state, &self.env)?;
        // Audio events from state (frame-rate safe).
        self.audio.update(&mut self.state, &self.env)?;

        // Engine start sequence: release starter/igniter after 14 s.
        if self.engine_start_seconds > 0.0 {
            self.engine_start_seconds += dt;
            if self.engine_start_seconds > 14.0 {
                for e in 0..2 {
                    let fuel = self.physics.controls()[e].fuel_on;
                    self.physics.set_engine_control(e, fuel, false, false)?;
                }
                self.engine_start_seconds = 0.0;
            }
        }

        self.step_count += 1;
        Ok(())
    }

    /// Run `seconds` of simulated time and return the final instrument snapshot.
    pub fn run(&mut self, seconds: f64, verbose: bool) -> Result<InstrumentData, SimError> {
        let steps = (seconds / self.env.dt).round().max(0.0) as u64;
        let report_every = (5.0 / self.env.dt).round().max(1.0) as u64;
        for i in 0..steps {
            self.step()?;
            if verbose && i % report_every == 0 {
                println!("{}", self.hud());
            }
        }
        Ok(compute_instruments(&self.state))
    }

    /// Scripted takeoff demonstration: cockpit sidestick inputs are applied
    /// through the documented control channel once rotation speed is reached.
    pub fn run_takeoff_demo(&mut self, seconds: f64, verbose: bool)
        -> Result<InstrumentData, SimError>
    {
        let steps = (seconds / self.env.dt).round().max(0.0) as u64;
        let report_every = (5.0 / self.env.dt).round().max(1.0) as u64;
        for i in 0..steps {
            let ias_kt = self.state.physics.eas_m_s * sim_types::units::M_S_TO_KT;
            let (_, pitch_rad, _) = quat_to_euler(&self.state.physics.quat);
            let pitch_deg = rad_to_deg(pitch_rad);
            // FBW normal law maps stick deflection to a pitch RATE demand
            // (~15 deg/s at full stick). Use a damped attitude-hold loop so
            // the demonstrator does not loop the aircraft.
            let target_pitch_deg = if ias_kt > 125.0 { 13.0 } else { 0.0 };
            let rate_demand = ((target_pitch_deg - pitch_deg) * 0.05
                - self.state.physics.pqr[1] * 0.30).clamp(-1.0, 1.0);
            self.apply_action(CockpitAction::Sidestick { roll: 0.0, pitch: rate_demand })?;
            // Flaps create a nose-down pitching moment that a pure rate
            // controller cannot trim out; the demonstrator supplies the
            // missing feed-forward through the FBW pitch-trim channel.
            self.fbw.set_pitch_trim(if ias_kt > 125.0 { self.demo_trim * 2.0 } else { self.demo_trim });
            self.step()?;
            if verbose && i % report_every == 0 {
                println!("{}", self.hud());
            }
        }
        Ok(compute_instruments(&self.state))
    }

    /// Level-flight demonstrator: a damped pitch-attitude hold implemented in
    /// the app, not a certified autopilot. Used for the in-flight preset
    /// because the integrated AP attitude loop is still being tuned.
    pub fn run_cruise_demo(&mut self, seconds: f64, verbose: bool)
        -> Result<InstrumentData, SimError>
    {
        let steps = (seconds / self.env.dt).round().max(0.0) as u64;
        let report_every = (5.0 / self.env.dt).round().max(1.0) as u64;
        let target_alt = 3000.0;
        for i in 0..steps {
            let alt = self.state.physics.altitude_m();
            let (_, theta, _) = quat_to_euler(&self.state.physics.quat);
            let target_pitch = ((target_alt - alt) / 400.0).clamp(-0.25, 0.25);
            let stick = ((target_pitch - theta) * 2.0
                - self.state.physics.pqr[1] * 0.6).clamp(-1.0, 1.0);
            self.apply_action(CockpitAction::Sidestick { roll: 0.0, pitch: stick })?;
            self.fbw.set_pitch_trim(0.0);
            self.step()?;
            if verbose && i % report_every == 0 {
                println!("{}", self.hud());
            }
        }
        Ok(compute_instruments(&self.state))
    }

    /// Render one developer/CLI HUD frame (no GPU required).
    pub fn hud(&mut self) -> String {
        let text = instruments::render_pfd_ascii(&compute_instruments(&self.state));
        let frame = FrameData {
            camera_mode: CameraMode::Cockpit,
            state: self.state,
            hud: &text,
            debug_overlay: true,
        };
        let _ = self.renderer.present(&frame);
        self.renderer.buffer().to_string()
    }

    /// Text main-menu view from the UI state model.
    pub fn menu(&self) -> String { ui::render_menu(&self.ui) }

    /// Override wind after the flight setup preset (developer/diagnostic use).
    pub fn set_wind(&mut self, direction_deg: f64, speed_kt: f64) {
        self.weather.set_wind(direction_deg, speed_kt);
    }

    /// Override the demonstrator's pitch-trim feed-forward (diagnostic use).
    pub fn set_demo_trim(&mut self, trim: f64) { self.demo_trim = trim; }

    /// Force autopilot off after flight setup (diagnostic use).
    pub fn set_ap(&mut self, on: bool) {
        self.controls.fcu.ap1_engaged = on;
        self.controls.fcu.ap2_engaged = false;
    }

    pub fn step_count(&self) -> u64 { self.step_count }
    pub fn last_guidance(&self) -> (f64, f64, f64) { self.autoflight.last_guidance() }
    /// `nav.heading_true_deg` is already in degrees (double-conversion fix).
    pub fn heading_deg(&self) -> f64 { self.state.nav.heading_true_deg }
}

fn quat_to_euler(q: &[f64; 4]) -> (f64, f64, f64) {
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    let r11 = 1.0 - 2.0 * (y * y + z * z);
    let r21 = 2.0 * (x * y + w * z);
    let r31 = 2.0 * (x * z - w * y);
    let r32 = 2.0 * (y * z + w * x);
    let r33 = 1.0 - 2.0 * (x * x + y * y);
    (r32.atan2(r33), (-r31).clamp(-1.0, 1.0).asin(), r21.atan2(r11))
}

fn physics_init(_audio: &mut input_audio::AudioSystem) {
    // Hook reserved for future audio initialization. Kept as a function so
    // the dependency is explicit rather than silently unused.
}
