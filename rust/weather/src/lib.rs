//! # weather
//!
//! Weather and atmosphere subsystem for the A320 simulator (AGENT 17).
//!
//! This crate owns `state.weather` and the *authorized* environment inputs in
//! `state.physics`: `rho_kg_m3`, `temperature_k`, `pressure_pa`,
//! `speed_of_sound`, `wind_ned` and `turbulence_ned`
//! (docs/architecture/INTERFACES.md §4–5). The application copies those
//! physics fields into the C++ flight model before each step.
//!
//! Design properties:
//! - **Deterministic**: all randomness comes from an internal, seeded LCG.
//!   No wall-clock reads and no unseeded RNGs occur in `update`.
//! - **ISA atmosphere**: the same layered ISA model as the C++ `atmosphere`
//!   module (troposphere, isothermal lower stratosphere, and two upper
//!   layers), parameterised by QNH and sea-level temperature.
//! - **std-only**, `#![forbid(unsafe_code)]`, no global mutable state.
//!
//! All internal numeric values are finite-guarded. Every approximation is
//! documented in `README.md`.

#![forbid(unsafe_code)]

pub mod visual;

pub use visual::{daylight_from_elevation, solar_position, RenderWeatherState, SunState};

use sim_types::units::{
    deg_to_rad, kt_to_m_s, DEG_TO_RAD, G0, LAPSE_K_PER_M, P0_PA, R_AIR, T0_K,
};
use sim_types::{AircraftState, Environment, SimError, Subsystem, WeatherState};

/// Stable crate name used by the orchestrator and telemetry.
pub fn module_name() -> &'static str { "weather" }

/// Ratio of specific heats for dry air (constant, ISA).
const GAMMA_AIR: f64 = 1.4;
/// Fixed geopotential layer boundaries (m). Matches the C++ implementation.
const LAYER_BOUNDARIES_M: [f64; 5] = [0.0, 11_000.0, 20_000.0, 32_000.0, 47_000.0];
/// Temperature lapse rate dT/dh inside each ISA layer (K/m).
const LAYER_LAPSE_K_PER_M: [f64; 5] = [-LAPSE_K_PER_M, 0.0, 0.001, 0.0028, 0.0];

/// Per-axis turbulence velocity cap at intensity 1.0 (m/s). Approximation:
/// a synthetic bound chosen to keep the model well-behaved, not an A320 limit.
pub const MAX_TURBULENCE_M_S: f64 = 15.0;
const GUST_FRACTION_BASE: f64 = 0.05;
const GUST_FRACTION_TURB: f64 = 0.25;
const DEFAULT_SEED: u64 = 0x1234_5678_9ABC_DEF0;
const SECONDS_PER_DAY: f64 = 86_400.0;
/// Default solar location: equator at the spring equinox. Keeps the documented
/// sunrise/noon/sunset sanity points; call `set_sun_location` for a real site.
const DEFAULT_SUN_LATITUDE_DEG: f64 = 0.0;
const DEFAULT_SUN_DAY_OF_YEAR: f64 = 81.0;

/// ISA atmosphere sample used by the weather subsystem.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct AtmosphereSample {
    pub density_kg_m3: f64,
    pub temperature_k: f64,
    pub pressure_pa: f64,
    pub speed_of_sound_m_s: f64,
}

/// A single heuristic cloud layer (coverage 0 = clear sky, 1 = overcast).
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct CloudLayer {
    pub base_m: f64,
    pub top_m: f64,
    pub coverage: f64,
}

/// Pressure in an ISA layer with constant lapse rate, integrated from its base.
/// For zero lapse this reduces to the isothermal barometric formula.
fn layer_pressure(p_base: f64, t_base: f64, lapse: f64, dh: f64) -> f64 {
    if lapse.abs() < 1e-12 {
        return p_base * (-G0 * dh / (R_AIR * t_base)).exp();
    }
    let t_top = t_base + lapse * dh;
    if t_top <= 0.0 || t_base <= 0.0 {
        // Defensive fallback: isothermal extrapolation. Inputs are normally
        // clamped before this function is reached.
        return p_base * (-G0 * dh / (R_AIR * t_base.max(1.0))).exp();
    }
    p_base * (t_top / t_base).powf(-G0 / (R_AIR * lapse))
}

/// Layered ISA atmosphere. Mirrors `a320::isa_atmosphere` in
/// `cpp/atmosphere/src/atmosphere.cpp` exactly (same constants and layering),
/// so Rust physics inputs and C++ diagnostics agree.
///
/// `altitude_m` is height above the sea-level datum; `sea_level_pressure_pa`
/// is QNH; `sea_level_temperature_k` is the ISA sea-level temperature (or an
/// ISA-deviation value). Inputs are clamped to finite, physically useful
/// ranges to guarantee a finite result.
pub fn isa_atmosphere(
    altitude_m: f64,
    sea_level_pressure_pa: f64,
    sea_level_temperature_k: f64,
) -> AtmosphereSample {
    let p0 = if sea_level_pressure_pa.is_finite() && sea_level_pressure_pa > 0.0 {
        sea_level_pressure_pa.clamp(100.0, 200_000.0)
    } else {
        P0_PA
    };
    let t0 = if sea_level_temperature_k.is_finite() && sea_level_temperature_k > 0.0 {
        sea_level_temperature_k.clamp(150.0, 400.0)
    } else {
        T0_K
    };
    let h = if altitude_m.is_finite() {
        altitude_m.clamp(-5_000.0, 100_000.0)
    } else {
        0.0
    };

    // Integrate layer base temperature and pressure up from sea level.
    let mut t_base = [0.0_f64; 5];
    let mut p_base = [0.0_f64; 5];
    t_base[0] = t0;
    p_base[0] = p0;
    for i in 1..5 {
        let dh = LAYER_BOUNDARIES_M[i] - LAYER_BOUNDARIES_M[i - 1];
        t_base[i] = t_base[i - 1] + LAYER_LAPSE_K_PER_M[i - 1] * dh;
        p_base[i] = layer_pressure(p_base[i - 1], t_base[i - 1], LAYER_LAPSE_K_PER_M[i - 1], dh);
    }

    let mut layer = 0usize;
    while layer < LAYER_BOUNDARIES_M.len() - 1 && h >= LAYER_BOUNDARIES_M[layer + 1] {
        layer += 1;
    }
    let dh = h - LAYER_BOUNDARIES_M[layer];
    let temperature = t_base[layer] + LAYER_LAPSE_K_PER_M[layer] * dh;
    let pressure = layer_pressure(p_base[layer], t_base[layer], LAYER_LAPSE_K_PER_M[layer], dh);

    // Final guards: the maths above is finite for clamped inputs, but keep the
    // contract unconditional for callers.
    let temperature = if temperature.is_finite() && temperature > 1.0 {
        temperature
    } else {
        1.0
    };
    let pressure = if pressure.is_finite() && pressure > 0.0 {
        pressure
    } else {
        p0
    };
    AtmosphereSample {
        density_kg_m3: pressure / (R_AIR * temperature),
        temperature_k: temperature,
        pressure_pa: pressure,
        speed_of_sound_m_s: (GAMMA_AIR * R_AIR * temperature).sqrt(),
    }
}

/// Inverse ISA pressure model, relative to standard sea level. Mirrors
/// `a320::pressure_altitude_m`. Returns 0 for non-positive/non-finite input.
pub fn pressure_altitude_m(static_pressure_pa: f64) -> f64 {
    if !static_pressure_pa.is_finite() || static_pressure_pa <= 0.0 {
        return 0.0;
    }
    let p = static_pressure_pa;
    let mut t_base = [0.0_f64; 5];
    let mut p_base = [0.0_f64; 5];
    t_base[0] = T0_K;
    p_base[0] = P0_PA;
    for i in 1..5 {
        let dh = LAYER_BOUNDARIES_M[i] - LAYER_BOUNDARIES_M[i - 1];
        t_base[i] = t_base[i - 1] + LAYER_LAPSE_K_PER_M[i - 1] * dh;
        p_base[i] = layer_pressure(p_base[i - 1], t_base[i - 1], LAYER_LAPSE_K_PER_M[i - 1], dh);
    }

    // Locate the layer containing p (pressure decreases with altitude).
    let mut layer = 0usize;
    while layer < 4 && p < p_base[layer + 1] {
        layer += 1;
    }
    let lapse = LAYER_LAPSE_K_PER_M[layer];
    let tb = t_base[layer];
    let pb = p_base[layer];
    let h_base = LAYER_BOUNDARIES_M[layer];
    let ratio = p / pb;
    let altitude = if lapse.abs() < 1e-12 {
        h_base - (R_AIR * tb / G0) * ratio.ln()
    } else {
        // p/pb = (T/tb)^(-g/(R*lapse))  =>  T = tb*(p/pb)^(-R*lapse/g)
        let t = tb * ratio.powf(-R_AIR * lapse / G0);
        h_base + (t - tb) / lapse
    };
    if altitude.is_finite() {
        altitude
    } else {
        0.0
    }
}

/// Dynamic pressure (Pa). Finite-guarded mirror of `a320::dynamic_pressure`.
pub fn dynamic_pressure(rho: f64, speed: f64) -> f64 {
    if !rho.is_finite() || !speed.is_finite() {
        return 0.0;
    }
    (0.5 * rho * speed * speed).max(0.0)
}

/// Wind vector in NED axes from a meteorological direction (the direction the
/// wind comes *from*, degrees clockwise from true north) and a speed (m/s).
///
/// `dir = 0` (from north) blows toward south: `[north, east, down] = [-s, 0, 0]`.
/// `dir = 90` (from east) blows toward west: `[0, -s, 0]`.
/// Vertical wind is modelled as zero (the vertical gusts live in
/// `turbulence_ned`).
pub fn wind_components_ned(dir_deg: f64, speed_m_s: f64) -> [f64; 3] {
    let dir = if dir_deg.is_finite() {
        dir_deg.rem_euclid(360.0)
    } else {
        0.0
    };
    let s = if speed_m_s.is_finite() {
        speed_m_s.max(0.0)
    } else {
        0.0
    };
    let rad = deg_to_rad(dir);
    [-s * rad.cos(), -s * rad.sin(), 0.0]
}

/// One smoothed pseudo-random stream: a linear congruential generator whose
/// output is low-pass filtered (exponentially weighted) for smooth gusts and
/// turbulence. The filter time constant `tau_s` sets the correlation time.
#[derive(Clone, Debug)]
struct SmoothNoise {
    state: u64,
    value: f64,
    tau_s: f64,
}

impl SmoothNoise {
    fn new(seed: u64, tau_s: f64) -> Self {
        Self {
            state: seed,
            value: 0.0,
            tau_s,
        }
    }

    fn reset(&mut self, seed: u64) {
        self.state = seed;
        self.value = 0.0;
    }

    /// Advance one step, returning the smoothed value in `[-1, 1]`.
    fn next(&mut self, dt: f64) -> f64 {
        // A non-positive or non-finite dt does not advance the stream; the
        // caller keeps a frozen (deterministic) noise value in that case.
        if dt.is_finite() && dt > 0.0 {
            self.state = self
                .state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            // Top 53 bits -> uniform in [0, 1).
            let u = ((self.state >> 11) as f64) / 9_007_199_254_740_992.0;
            let target = 2.0 * u - 1.0;
            let alpha = if self.tau_s > 0.0 {
                (1.0 - (-dt / self.tau_s).exp()).clamp(0.0, 1.0)
            } else {
                1.0
            };
            self.value = (self.value + alpha * (target - self.value)).clamp(-1.0, 1.0);
        }
        self.value
    }
}

/// SplitMix64 finalizer: decorrelate one base seed into independent streams.
fn mix_seed(seed: u64, salt: u64) -> u64 {
    let mut z = seed.wrapping_add(salt.wrapping_mul(0x9E37_79B9_7F4A_7C15));
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// Weather subsystem. Holds the authoritative weather configuration and the
/// smoothed deterministic noise state; publishes a summary into
/// `AircraftState::weather` and the authorized physics inputs.
#[derive(Clone, Debug)]
pub struct Weather {
    seed: u64,
    qnh_pa: f64,
    /// Optional sea-level temperature override (K), set via the control.
    sea_level_temperature_override: Option<f64>,
    wind_direction_deg: f64,
    wind_speed_kt: f64,
    turbulence_intensity: f64,
    visibility_setting_m: f64,
    precipitation_mm_h: f64,
    time_of_day_s: f64,
    /// Solar observer inputs for the renderer-facing sun model.
    sun_latitude_deg: f64,
    sun_day_of_year: f64,

    // Derived / simulated values.
    cloud_base_m: f64,
    cloud_layers: [CloudLayer; 3],
    sun_elevation_rad: f64,
    sun_azimuth_rad: f64,
    /// Read-only snapshot for the renderer (frozen WeatherState is unchanged).
    render_state: RenderWeatherState,
    gust_m_s: f64,
    steady_wind_ned: [f64; 3],
    turbulence_ned: [f64; 3],
    atmosphere: AtmosphereSample,

    // Deterministic noise streams.
    gust_noise: SmoothNoise,
    turbulence_noise: [SmoothNoise; 3],
}

impl Default for Weather {
    fn default() -> Self {
        Self::new_with_seed(DEFAULT_SEED)
    }
}

impl Weather {
    /// Construct with the default deterministic seed.
    pub fn new() -> Self {
        Self::default()
    }

    /// Construct with an explicit RNG seed. Identical seeds and identical
    /// update sequences produce bit-identical outputs.
    pub fn new_with_seed(seed: u64) -> Self {
        let mut w = Self {
            seed,
            qnh_pa: P0_PA,
            sea_level_temperature_override: None,
            wind_direction_deg: 0.0,
            wind_speed_kt: 0.0,
            turbulence_intensity: 0.3,
            visibility_setting_m: 10_000.0,
            precipitation_mm_h: 0.0,
            time_of_day_s: 43_200.0, // noon
            sun_latitude_deg: DEFAULT_SUN_LATITUDE_DEG,
            sun_day_of_year: DEFAULT_SUN_DAY_OF_YEAR,
            cloud_base_m: 0.0,
            cloud_layers: [CloudLayer { base_m: 0.0, top_m: 0.0, coverage: 0.0 }; 3],
            sun_elevation_rad: 0.0,
            sun_azimuth_rad: 0.0,
            render_state: RenderWeatherState::default(),
            gust_m_s: 0.0,
            steady_wind_ned: [0.0; 3],
            turbulence_ned: [0.0; 3],
            atmosphere: isa_atmosphere(0.0, P0_PA, T0_K),
            gust_noise: SmoothNoise::new(mix_seed(seed, 1), 3.0),
            turbulence_noise: [
                SmoothNoise::new(mix_seed(seed, 2), 0.4),
                SmoothNoise::new(mix_seed(seed, 3), 1.3),
                SmoothNoise::new(mix_seed(seed, 4), 2.7),
            ],
        };
        w.recompute_derived();
        w
    }

    /// Set QNH (sea-level pressure, Pa). Used by the ISA calculation.
    pub fn set_qnh(&mut self, pa: f64) {
        if pa.is_finite() && pa > 0.0 {
            self.qnh_pa = pa.clamp(100.0, 200_000.0);
        }
    }

    /// Set steady surface wind: meteorological direction (degrees from which
    /// the wind blows) and speed (knots).
    pub fn set_wind(&mut self, dir_deg: f64, speed_kt: f64) {
        if dir_deg.is_finite() {
            self.wind_direction_deg = dir_deg.rem_euclid(360.0);
        }
        if speed_kt.is_finite() {
            self.wind_speed_kt = speed_kt.max(0.0);
        }
    }

    /// Set turbulence intensity in `[0, 1]`. Scales the synthetic gust and
    /// turbulence velocity amplitudes.
    pub fn set_turbulence(&mut self, intensity: f64) {
        if intensity.is_finite() {
            self.turbulence_intensity = intensity.clamp(0.0, 1.0);
            self.recompute_derived();
        }
    }

    /// Set the reported visibility (m). Also refreshes the renderer snapshot,
    /// whose `effective_visibility_m` depends on this value.
    pub fn set_visibility(&mut self, visibility_m: f64) {
        if visibility_m.is_finite() {
            self.visibility_setting_m = visibility_m.max(0.0);
            self.recompute_derived();
        }
    }

    /// Set the observer latitude (degrees) and day of year for the renderer's
    /// solar model. Defaults: equator, day 81 (spring equinox). Latitude is
    /// clamped to ±89° to keep the azimuth formula conditioned.
    pub fn set_sun_location(&mut self, latitude_deg: f64, day_of_year: f64) {
        if latitude_deg.is_finite() {
            self.sun_latitude_deg = latitude_deg.clamp(-89.0, 89.0);
        }
        if day_of_year.is_finite() {
            self.sun_day_of_year = day_of_year.rem_euclid(365.0);
        }
        self.recompute_derived();
    }

    /// Set precipitation rate (mm/h). Also drives the heuristic cloud layers.
    pub fn set_precipitation(&mut self, mm_h: f64) {
        if mm_h.is_finite() {
            self.precipitation_mm_h = mm_h.max(0.0);
            self.recompute_derived();
        }
    }

    /// Set the time of day (seconds since midnight) used for the sun angle.
    pub fn set_time_of_day(&mut self, seconds: f64) {
        if seconds.is_finite() {
            self.time_of_day_s = seconds.rem_euclid(SECONDS_PER_DAY);
            self.recompute_derived();
        }
    }

    /// Replace the RNG seed and restart all smoothed noise streams at zero.
    pub fn set_seed(&mut self, seed: u64) {
        self.seed = seed;
        self.gust_noise.reset(mix_seed(seed, 1));
        for (i, stream) in self.turbulence_noise.iter_mut().enumerate() {
            stream.reset(mix_seed(seed, 2 + i as u64));
        }
        self.gust_m_s = 0.0;
        self.turbulence_ned = [0.0; 3];
    }

    /// Optional: set the sea-level temperature used by ISA (K). The app can
    /// forward `Environment::sea_level_temperature_k` here if desired;
    /// `update` also reads it from the environment as a fallback.
    pub fn set_sea_level_temperature(&mut self, temperature_k: f64) {
        if temperature_k.is_finite() && temperature_k > 0.0 {
            // Stored in a dedicated slot via qnh-adjacent derived field.
            self.sea_level_temperature_override = Some(temperature_k.clamp(150.0, 400.0));
        }
    }

    /// Recompute quantities that only depend on configuration, not on time.
    fn recompute_derived(&mut self) {
        // Heuristic cloud model: heavier precipitation and stronger turbulence
        // lower the cloud base. Approximation, not a numerical weather model.
        let precip = (self.precipitation_mm_h / 25.0).clamp(0.0, 1.0);
        let turb = self.turbulence_intensity.clamp(0.0, 1.0);
        self.cloud_base_m = (1_800.0 - 1_300.0 * precip - 400.0 * turb).clamp(150.0, 6_000.0);
        self.cloud_layers = [
            CloudLayer {
                base_m: self.cloud_base_m,
                top_m: self.cloud_base_m + 600.0,
                coverage: (0.25 + 0.65 * precip).clamp(0.0, 1.0),
            },
            CloudLayer {
                base_m: (self.cloud_base_m + 2_200.0).max(3_000.0),
                top_m: (self.cloud_base_m + 2_200.0).max(3_000.0) + 900.0,
                coverage: (0.15 + 0.45 * precip).clamp(0.0, 1.0),
            },
            CloudLayer {
                base_m: 7_000.0,
                top_m: 8_200.0,
                coverage: 0.2 + 0.3 * precip,
            },
        ];

        // Simplified solar model with optional latitude/season inputs. The
        // equator/equinox default reproduces the documented sanity points;
        // see src/visual.rs for formulas and limitations.
        let sun = solar_position(self.time_of_day_s, self.sun_latitude_deg,
                                 self.sun_day_of_year);
        self.sun_elevation_rad = sun.elevation_rad;
        self.sun_azimuth_rad = sun.azimuth_rad;
        self.render_state = RenderWeatherState {
            sun,
            visibility_m: self.visibility_setting_m,
            effective_visibility_m: self.effective_visibility_m(),
            cloud_base_m: self.cloud_base_m,
            cloud_layers: self.cloud_layers,
            sky_ambient_factor: sun.daylight_factor,
            precipitation_mm_h: self.precipitation_mm_h,
        };
    }

    // ---- Read-only accessors (for instruments / telemetry) ----------------

    pub fn qnh_pa(&self) -> f64 { self.qnh_pa }
    pub fn wind_direction_deg(&self) -> f64 { self.wind_direction_deg }
    pub fn wind_speed_kt(&self) -> f64 { self.wind_speed_kt }
    pub fn turbulence_intensity(&self) -> f64 { self.turbulence_intensity }
    pub fn visibility_m(&self) -> f64 { self.visibility_setting_m }
    pub fn precipitation_mm_h(&self) -> f64 { self.precipitation_mm_h }
    pub fn time_of_day_s(&self) -> f64 { self.time_of_day_s }
    pub fn cloud_base_m(&self) -> f64 { self.cloud_base_m }
    pub fn cloud_layers(&self) -> [CloudLayer; 3] { self.cloud_layers }
    pub fn sun_elevation_rad(&self) -> f64 { self.sun_elevation_rad }
    pub fn sun_azimuth_rad(&self) -> f64 { self.sun_azimuth_rad }
    pub fn gust_m_s(&self) -> f64 { self.gust_m_s }
    pub fn steady_wind_ned(&self) -> [f64; 3] { self.steady_wind_ned }
    pub fn turbulence_ned(&self) -> [f64; 3] { self.turbulence_ned }
    pub fn atmosphere(&self) -> AtmosphereSample { self.atmosphere }
    pub fn seed(&self) -> u64 { self.seed }
    pub fn sun_latitude_deg(&self) -> f64 { self.sun_latitude_deg }
    pub fn sun_day_of_year(&self) -> f64 { self.sun_day_of_year }

    /// Read-only renderer snapshot: sun direction, visibility and clouds.
    /// This is a copy of data already owned by this subsystem; it does not
    /// modify `AircraftState` or the frozen C ABI.
    pub fn render_state(&self) -> RenderWeatherState { self.render_state }

    /// Last computed ISA temperature at the aircraft altitude, in °C.
    pub fn temperature_c(&self) -> f64 { self.atmosphere.temperature_k - 273.15 }

    /// Visibility reduced by heavy precipitation and darkness. Kept separate
    /// from the reported `visibility_m` so that `set_visibility` is exact.
    pub fn effective_visibility_m(&self) -> f64 {
        let precip = (self.precipitation_mm_h / 25.0).clamp(0.0, 1.0);
        let daylight = (self.sun_elevation_rad.sin().max(0.0)).clamp(0.0, 1.0);
        let factor = (1.0 - 0.6 * precip) * (0.7 + 0.3 * daylight);
        (self.visibility_setting_m * factor).max(0.0)
    }
}

impl Subsystem for Weather {
    fn name(&self) -> &'static str { "weather" }

    fn update(&mut self, state: &mut AircraftState, env: &Environment) -> Result<(), SimError> {
        if !env.dt.is_finite() || env.dt < 0.0 {
            return Err(SimError::InvalidConfiguration(
                "weather: dt must be finite and non-negative".to_owned(),
            ));
        }

        let altitude_m = state.physics.altitude_m();
        let t0 = match self.sea_level_temperature_override {
            Some(t) => t,
            None if env.sea_level_temperature_k.is_finite() && env.sea_level_temperature_k > 0.0 => {
                env.sea_level_temperature_k
            }
            _ => T0_K,
        };
        self.atmosphere = isa_atmosphere(altitude_m, self.qnh_pa, t0);
        if !self.atmosphere.density_kg_m3.is_finite()
            || !self.atmosphere.temperature_k.is_finite()
            || !self.atmosphere.pressure_pa.is_finite()
            || !self.atmosphere.speed_of_sound_m_s.is_finite()
        {
            return Err(SimError::NumericalFailure(
                "weather: non-finite ISA sample".to_owned(),
            ));
        }

        // Steady wind + along-track gust. Gust amplitude scales with wind
        // speed and turbulence intensity; calm wind stays calm.
        let speed_m_s = kt_to_m_s(self.wind_speed_kt);
        let dir_rad = self.wind_direction_deg * DEG_TO_RAD;
        let unit_n = -dir_rad.cos();
        let unit_e = -dir_rad.sin();
        let gust_fraction = GUST_FRACTION_BASE + GUST_FRACTION_TURB * self.turbulence_intensity;
        self.gust_m_s = speed_m_s * gust_fraction * self.gust_noise.next(env.dt);
        let total_speed = (speed_m_s + self.gust_m_s).max(0.0);
        self.steady_wind_ned = [unit_n * speed_m_s, unit_e * speed_m_s, 0.0];
        let wind_ned = [unit_n * total_speed, unit_e * total_speed, 0.0];

        // Three independent smooth turbulence streams, one per NED axis.
        let cap = MAX_TURBULENCE_M_S * self.turbulence_intensity;
        for i in 0..3 {
            let sample = self.turbulence_noise[i].next(env.dt);
            self.turbulence_ned[i] = (sample * cap).clamp(-cap, cap);
        }

        // Publish the weather summary (this subsystem owns all of it).
        state.weather = WeatherState {
            wind_direction_deg: self.wind_direction_deg,
            wind_speed_kt: self.wind_speed_kt,
            visibility_m: self.visibility_setting_m,
            cloud_base_m: self.cloud_base_m,
            precipitation_mm_h: self.precipitation_mm_h,
            turbulence: self.turbulence_intensity,
            temperature_c: self.atmosphere.temperature_k - 273.15,
            qnh_pa: self.qnh_pa,
        };

        // Publish only the authorized physics inputs (INTERFACES.md §4).
        {
            let p = &mut state.physics;
            p.rho_kg_m3 = self.atmosphere.density_kg_m3;
            p.temperature_k = self.atmosphere.temperature_k;
            p.pressure_pa = self.atmosphere.pressure_pa;
            p.speed_of_sound = self.atmosphere.speed_of_sound_m_s;
            p.wind_ned = wind_ned;
            p.turbulence_ned = self.turbulence_ned;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn env(dt: f64) -> Environment {
        Environment {
            dt,
            time_of_day_s: 43_200.0,
            sea_level_pressure_pa: P0_PA,
            sea_level_temperature_k: T0_K,
        }
    }

    fn state_at(altitude_m: f64) -> AircraftState {
        let mut s = AircraftState::default();
        s.physics.position_ned[2] = -altitude_m;
        s
    }

    #[test]
    fn isa_sea_level_matches_standard_atmosphere() {
        let a = isa_atmosphere(0.0, P0_PA, T0_K);
        assert!((a.temperature_k - 288.15).abs() < 1e-6);
        assert!((a.pressure_pa - 101_325.0).abs() < 1e-3);
        assert!((a.density_kg_m3 - 1.225_000_018).abs() < 1e-6);
        assert!((a.speed_of_sound_m_s - 340.293_988).abs() < 1e-4);
    }

    #[test]
    fn isa_10000m_matches_standard_atmosphere() {
        let a = isa_atmosphere(10_000.0, P0_PA, T0_K);
        assert!((a.temperature_k - 223.15).abs() < 1e-6);
        assert!((a.pressure_pa - 26_436.242_593).abs() < 1e-3);
        assert!((a.density_kg_m3 - 0.412_706_153).abs() < 1e-7);
        assert!((a.speed_of_sound_m_s - 299.463_165).abs() < 1e-4);
    }

    #[test]
    fn isa_layers_are_continuous_and_monotonic() {
        let below = isa_atmosphere(10_999.9, P0_PA, T0_K);
        let above = isa_atmosphere(11_000.1, P0_PA, T0_K);
        assert!((below.pressure_pa - above.pressure_pa).abs() < 5.0);
        // Isothermal lower stratosphere: constant temperature 216.65 K.
        assert!((isa_atmosphere(20_000.0, P0_PA, T0_K).temperature_k - 216.65).abs() < 1e-6);
        let mut prev = isa_atmosphere(0.0, P0_PA, T0_K).density_kg_m3;
        for h in (1_000..=45_000).step_by(1_000) {
            let rho = isa_atmosphere(h as f64, P0_PA, T0_K).density_kg_m3;
            assert!(rho < prev, "density must decrease at {} m", h);
            prev = rho;
        }
    }

    #[test]
    fn pressure_altitude_inverts_isa() {
        for h in [0.0, 5_000.0, 10_000.0, 15_000.0, 20_000.0, 30_000.0] {
            let p = isa_atmosphere(h, P0_PA, T0_K).pressure_pa;
            assert!((pressure_altitude_m(p) - h).abs() < 1e-3, "h = {}", h);
        }
        assert_eq!(pressure_altitude_m(0.0), 0.0);
        assert_eq!(pressure_altitude_m(f64::NAN), 0.0);
    }

    #[test]
    fn wind_components_cardinal_directions() {
        let s = 20.0;
        let n = wind_components_ned(0.0, s);
        let e = wind_components_ned(90.0, s);
        let so = wind_components_ned(180.0, s);
        let w = wind_components_ned(270.0, s);
        assert!((n[0] + s).abs() < 1e-9 && n[1].abs() < 1e-9); // from N -> south
        assert!((e[1] + s).abs() < 1e-9 && e[0].abs() < 1e-9); // from E -> west
        assert!((so[0] - s).abs() < 1e-9 && so[1].abs() < 1e-9); // from S -> north
        assert!((w[1] - s).abs() < 1e-9 && w[0].abs() < 1e-9); // from W -> east
        assert!(n[2] == 0.0 && e[2] == 0.0 && so[2] == 0.0 && w[2] == 0.0);
    }

    #[test]
    fn wind_knots_converted_to_metres_per_second() {
        let mut w = Weather::new_with_seed(1);
        w.set_wind(0.0, 100.0);
        let mut s = state_at(0.0);
        w.update(&mut s, &env(1.0 / 120.0)).unwrap();
        let expected = -kt_to_m_s(100.0);
        // One small gust step can only change the magnitude slightly.
        assert!((s.physics.wind_ned[0] - expected).abs() < expected.abs() * 0.1 + 1e-9);
        assert!(s.weather.wind_speed_kt == 100.0);
    }

    #[test]
    fn turbulence_is_bounded() {
        let mut w = Weather::new_with_seed(7);
        w.set_wind(270.0, 35.0);
        w.set_turbulence(1.0);
        let mut s = state_at(10_000.0);
        for _ in 0..5_000 {
            w.update(&mut s, &env(1.0 / 60.0)).unwrap();
            for component in &s.physics.turbulence_ned {
                assert!(component.is_finite());
                assert!(
                    component.abs() <= MAX_TURBULENCE_M_S + 1e-9,
                    "turbulence component out of bounds"
                );
            }
        }
    }

    #[test]
    fn zero_turbulence_means_zero_turbulence_velocity() {
        let mut w = Weather::new_with_seed(9);
        w.set_turbulence(0.0);
        let mut s = state_at(1_000.0);
        for _ in 0..100 {
            w.update(&mut s, &env(0.05)).unwrap();
            assert_eq!(s.physics.turbulence_ned, [0.0, 0.0, 0.0]);
        }
    }

    #[test]
    fn same_seed_is_deterministic() {
        let run = |seed| {
            let mut w = Weather::new_with_seed(seed);
            w.set_wind(240.0, 45.0);
            w.set_turbulence(0.8);
            let mut s = state_at(2_000.0);
            let mut trace = Vec::new();
            for _ in 0..200 {
                w.update(&mut s, &env(1.0 / 60.0)).unwrap();
                trace.push((s.physics.wind_ned, s.physics.turbulence_ned));
            }
            trace
        };
        assert_eq!(run(0xC0FFEE), run(0xC0FFEE));
        assert_ne!(run(0xC0FFEE), run(0xC0FFEF));
    }

    #[test]
    fn changing_seed_resets_and_changes_output() {
        let mut w = Weather::new_with_seed(11);
        w.set_wind(90.0, 60.0);
        w.set_turbulence(1.0);
        let mut s = state_at(500.0);
        for _ in 0..100 {
            w.update(&mut s, &env(0.02)).unwrap();
        }
        let before = s.physics.turbulence_ned;
        w.set_seed(12);
        w.update(&mut s, &env(0.02)).unwrap();
        assert_ne!(before, s.physics.turbulence_ned);
    }

    #[test]
    fn weather_changes_authorized_physics_inputs_only() {
        let mut w = Weather::new_with_seed(3);
        w.set_qnh(100_000.0);
        w.set_wind(90.0, 50.0);
        w.set_turbulence(0.9);
        w.set_visibility(3_000.0);
        w.set_precipitation(12.0);
        w.set_time_of_day(6.0 * 3_600.0);

        let mut before = state_at(8_000.0);
        let before_physics = before.physics;
        w.update(&mut before, &env(1.0 / 120.0)).unwrap();

        assert_ne!(before.physics.rho_kg_m3, before_physics.rho_kg_m3);
        assert_ne!(before.physics.temperature_k, before_physics.temperature_k);
        assert_ne!(before.physics.pressure_pa, before_physics.pressure_pa);
        assert_ne!(before.physics.speed_of_sound, before_physics.speed_of_sound);
        assert_ne!(before.physics.wind_ned, before_physics.wind_ned);
        assert_ne!(before.physics.turbulence_ned, before_physics.turbulence_ned);

        // Weather summary fields are set from controls.
        assert_eq!(before.weather.qnh_pa, 100_000.0);
        assert_eq!(before.weather.wind_direction_deg, 90.0);
        assert_eq!(before.weather.wind_speed_kt, 50.0);
        assert_eq!(before.weather.visibility_m, 3_000.0);
        assert_eq!(before.weather.precipitation_mm_h, 12.0);
        assert_eq!(before.weather.turbulence, 0.9);
        assert!((before.weather.temperature_c - (isa_atmosphere(8_000.0, 100_000.0, T0_K).temperature_k - 273.15)).abs() < 1e-9);

        // Restore the six authorized fields; every other physics field must
        // then be byte-identical to its pre-update value.
        let mut restored = before;
        restored.physics.rho_kg_m3 = before_physics.rho_kg_m3;
        restored.physics.temperature_k = before_physics.temperature_k;
        restored.physics.pressure_pa = before_physics.pressure_pa;
        restored.physics.speed_of_sound = before_physics.speed_of_sound;
        restored.physics.wind_ned = before_physics.wind_ned;
        restored.physics.turbulence_ned = before_physics.turbulence_ned;
        assert_eq!(restored.physics, before_physics);
    }

    #[test]
    fn qnh_scales_pressure_and_density() {
        let low = isa_atmosphere(1_000.0, 98_000.0, T0_K);
        let std = isa_atmosphere(1_000.0, P0_PA, T0_K);
        assert!(low.pressure_pa < std.pressure_pa);
        assert!(low.density_kg_m3 < std.density_kg_m3);
        assert!((low.temperature_k - std.temperature_k).abs() < 1e-12);
    }

    #[test]
    fn sun_angle_sanity() {
        let mut w = Weather::new_with_seed(0);
        w.set_time_of_day(6.0 * 3_600.0);
        assert!(w.sun_elevation_rad().abs() < 1e-6);
        w.set_time_of_day(12.0 * 3_600.0);
        assert!((w.sun_elevation_rad() - std::f64::consts::FRAC_PI_2).abs() < 1e-6);
        w.set_time_of_day(18.0 * 3_600.0);
        assert!(w.sun_elevation_rad().abs() < 1e-6);
        w.set_time_of_day(0.0);
        assert!((w.sun_elevation_rad() + std::f64::consts::FRAC_PI_2).abs() < 1e-6);
    }

    #[test]
    fn controls_and_accessors_are_clamped_and_consistent() {
        let mut w = Weather::new_with_seed(42);
        w.set_qnh(f64::NAN);
        w.set_wind(-45.0, -10.0);
        w.set_turbulence(5.0);
        w.set_visibility(-100.0);
        w.set_precipitation(-1.0);
        assert_eq!(w.qnh_pa(), P0_PA);
        assert_eq!(w.wind_direction_deg(), 315.0);
        assert_eq!(w.wind_speed_kt(), 0.0);
        assert_eq!(w.turbulence_intensity(), 1.0);
        assert_eq!(w.visibility_m(), 0.0);
        assert_eq!(w.precipitation_mm_h(), 0.0);
        assert_eq!(module_name(), "weather");
        assert_eq!(<Weather as Subsystem>::name(&w), "weather");
    }

    #[test]
    fn non_finite_samples_are_guarded() {
        let a = isa_atmosphere(f64::NAN, f64::NAN, -3.0);
        assert!(a.pressure_pa.is_finite() && a.temperature_k.is_finite());
        assert!(a.density_kg_m3.is_finite() && a.speed_of_sound_m_s.is_finite());
        assert_eq!(dynamic_pressure(f64::NAN, 10.0), 0.0);
        let mut w = Weather::new_with_seed(1);
        let mut s = state_at(0.0);
        assert!(w.update(&mut s, &env(f64::NAN)).is_err());
    }

    #[test]
    fn render_snapshot_tracks_controls_without_changing_frozen_state() {
        const NOON: f64 = 12.0 * 3_600.0;
        let mut w = Weather::new_with_seed(5);
        w.set_sun_location(37.619806, 172.0);
        w.set_time_of_day(NOON);
        w.set_visibility(8_000.0);
        w.set_precipitation(10.0);
        let r = w.render_state();
        assert_eq!(r.visibility_m, 8_000.0);
        assert!(r.effective_visibility_m < r.visibility_m);
        assert_eq!(r.precipitation_mm_h, 10.0);
        assert_eq!(r.sun, solar_position(NOON, 37.619806, 172.0));
        assert_eq!(r.sky_ambient_factor, r.sun.daylight_factor);
        assert_eq!(r.cloud_base_m, w.cloud_base_m());
        assert_eq!(r.cloud_layers, w.cloud_layers());

        // Normal stepping must not disturb the renderer snapshot, and the
        // frozen WeatherState still exposes only its original eight fields.
        let mut s = state_at(0.0);
        w.update(&mut s, &env(1.0 / 120.0)).unwrap();
        assert_eq!(w.render_state(), r);
        assert_eq!(s.weather.visibility_m, 8_000.0);
        assert_eq!(s.weather.cloud_base_m, r.cloud_base_m);
    }

    #[test]
    fn render_snapshot_is_deterministic_and_location_aware() {
        const NOON: f64 = 12.0 * 3_600.0;
        let snapshot = |lat: f64, day: f64, time: f64| {
            let mut w = Weather::new_with_seed(123);
            w.set_sun_location(lat, day);
            w.set_time_of_day(time);
            w.set_visibility(12_000.0);
            w.render_state()
        };
        let ksfo_summer = snapshot(37.619806, 172.0, NOON);
        assert_eq!(ksfo_summer, snapshot(37.619806, 172.0, NOON));
        assert_ne!(ksfo_summer.sun, snapshot(-33.0, 172.0, NOON).sun);
        assert_ne!(ksfo_summer.sun, snapshot(37.619806, 355.0, NOON).sun);
        assert_ne!(ksfo_summer.sun, snapshot(37.619806, 172.0, 2.0 * 3_600.0).sun);
    }
}
