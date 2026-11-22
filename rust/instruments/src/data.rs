//! Read-only display data produced by the instruments computation layer.
//!
//! Every numeric field here is derived from an `AircraftState` field by
//! `crate::compute::compute_instruments`. Nothing in this module performs I/O,
//! rendering or state mutation. The types are deliberately plain (Strings and
//! f64s) so a 2D renderer, a web layer or the CLI ASCII debug view can all
//! consume the same snapshot.

/// Airspeed indications. All speeds are derived from the physics output.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AirspeedData {
    /// Indicated airspeed, knots. Derived from `eas_m_s` with a documented
    /// subsonic compressibility correction based on `mach`.
    pub ias_kt: f64,
    /// Equivalent airspeed, knots. `physics.eas_m_s` converted to knots.
    pub eas_kt: f64,
    /// True airspeed, knots. `physics.tas_m_s` converted to knots.
    pub tas_kt: f64,
    /// Mach number, straight from `physics.mach`.
    pub mach: f64,
    /// Ground speed from `nav.ground_speed_kt`.
    pub ground_speed_kt: f64,
}

/// Altitude indications and vertical speed.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AltitudeData {
    /// Pressure altitude, feet, from `physics.pressure_pa` via the ISA relation.
    pub pressure_altitude_ft: f64,
    /// Height above the local terrain datum, feet (`position_ned` minus
    /// `ground_elevation_m`). A physical floor of 0 ft is applied.
    pub radio_altitude_ft: f64,
    /// Geometric altitude above the sea-level datum, metres, from `position_ned`.
    pub geometric_altitude_m: f64,
    /// Vertical speed, feet per minute, from `velocity_ned[2]` (NED z is down).
    pub vertical_speed_fpm: f64,
}

/// Attitude and flight-path indications.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AttitudeData {
    /// Pitch angle, degrees nose-up, extracted from `physics.quat`.
    pub pitch_deg: f64,
    /// Roll angle, degrees right-wing-down, extracted from `physics.quat`.
    pub roll_deg: f64,
    /// True heading, degrees, from `nav.heading_true_deg` (no magnetic model).
    pub heading_true_deg: f64,
    /// Yaw extracted from the same quaternion, provided as a cross-check for
    /// the nav heading. The displayed heading is `heading_true_deg`.
    pub quat_yaw_deg: f64,
    /// Ground track, degrees, from `nav.track_deg`.
    pub track_deg: f64,
    /// Load factor in g, from `physics.g_load`.
    pub load_factor_g: f64,
    /// Angle of attack, degrees, from `physics.alpha_rad`.
    pub alpha_deg: f64,
    /// Sideslip angle, degrees, from `physics.beta_rad`.
    pub beta_deg: f64,
}

/// Flight Mode Annunciator plus flight-director command data.
///
/// The mode codes in `ApState` have no published enumeration in the frozen
/// interfaces, so `crate::fma` defines an explicit, documented convention.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FmaData {
    pub autopilot_engaged: bool,
    pub flight_director_on: bool,
    pub auto_thrust: bool,
    pub active_lateral: String,
    pub active_vertical: String,
    pub armed_lateral: String,
    pub armed_vertical: String,
    /// MCP/FCU selections, used to derive FD commands.
    pub selected_heading_deg: f64,
    pub selected_altitude_ft: f64,
    pub selected_speed_kt: f64,
    /// Roll command bar deflection, degrees, from heading error.
    pub fd_roll_command_deg: f64,
    /// Pitch command bar deflection, degrees, from altitude/speed error.
    pub fd_pitch_command_deg: f64,
    /// Speed error that contributes to the pitch bar, knots.
    pub fd_speed_error_kt: f64,
}

/// One engine's displayed parameters, from `state.engines[i]`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EngineDisplay {
    pub n1_percent: f64,
    pub n2_percent: f64,
    pub egt_c: f64,
    pub fuel_flow_kg_s: f64,
    pub fuel_flow_kg_h: f64,
    pub thrust_n: f64,
    pub running: bool,
    pub fuel_on: bool,
}

/// Fuel quantities from `state.fuel`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FuelDisplay {
    pub total_kg: f64,
    pub total_lb: f64,
    pub outer_left_kg: f64,
    pub inner_left_kg: f64,
    pub center_kg: f64,
    pub inner_right_kg: f64,
    pub outer_right_kg: f64,
    pub pumps_on: bool,
}

/// Landing gear indication from `state.gear`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GearDisplay {
    /// Normalised gear position, 0 = up, 1 = down, from `gear.position`.
    pub position: f64,
    pub doors_open: f64,
    pub down_and_locked: [bool; 3],
    pub brakes: [f64; 2],
    pub parking_brake: bool,
    /// Textual status derived from position and down-and-locked flags.
    pub status: String,
}

/// Electrical bus data from `state.electrical`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ElectricalDisplay {
    pub battery_v: f64,
    pub battery_soc: f64,
    pub ac_bus_1_v: f64,
    pub ac_bus_2_v: f64,
    pub dc_bus_1_v: f64,
    pub dc_bus_2_v: f64,
    pub apu_running: bool,
    pub apu_gen_on: bool,
    pub external_power: bool,
    pub gen_1_on: bool,
    pub gen_2_on: bool,
}

/// Hydraulic system pressures from `state.hydraulic`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HydraulicDisplay {
    pub green_pa: f64,
    pub yellow_pa: f64,
    pub blue_pa: f64,
    pub green_psi: f64,
    pub yellow_psi: f64,
    pub blue_psi: f64,
}

/// Navigation data from `state.nav` (and wind from `state.weather`) used by ND.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NavigationDisplay {
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub active_waypoint: String,
    pub route_len: usize,
    pub wind_direction_deg: f64,
    pub wind_speed_kt: f64,
    pub outside_air_temp_c: f64,
    pub visibility_m: f64,
    pub qnh_pa: f64,
}

/// Severity of an ECAM-style alert.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum AlertSeverity {
    Warning,
    Caution,
    Advisory,
}

/// A single warning / caution / advisory row.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Alert {
    /// Stable machine-readable identifier.
    pub id: String,
    /// Human-readable text for a renderer.
    pub text: String,
    pub severity: AlertSeverity,
}

/// The complete, deterministic display snapshot for one physics step.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct InstrumentData {
    /// Simulation time, from `state.t`.
    pub time_s: f64,
    pub airspeed: AirspeedData,
    pub altitude: AltitudeData,
    pub attitude: AttitudeData,
    pub fma: FmaData,
    pub engines: [EngineDisplay; 2],
    pub fuel: FuelDisplay,
    pub gear: GearDisplay,
    pub electrical: ElectricalDisplay,
    pub hydraulic: HydraulicDisplay,
    pub navigation: NavigationDisplay,
    /// Ordered alert list from `state.warnings` plus subsystem states.
    pub alerts: Vec<Alert>,
    pub master_warning: bool,
    pub master_caution: bool,
    /// Provenance / approximation labels (e.g. fallbacks that were applied).
    /// These are metadata, not display values.
    pub notes: Vec<String>,
}
