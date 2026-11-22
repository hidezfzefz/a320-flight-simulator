//! Canonical simulation state. See docs/architecture/STATE_OWNERSHIP.md.

/// Byte-compatible mirror of the C `A320PhysicsState` in `cpp/include/a320_ffi.h`.
/// Field order and types must never change without an ABI version bump.
#[repr(C)]
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct A320PhysicsState {
    pub position_ned: [f64; 3],
    pub velocity_ned: [f64; 3],
    pub uvw: [f64; 3],
    pub quat: [f64; 4],
    pub pqr: [f64; 3],
    pub mass_kg: f64,
    pub cg_offset: [f64; 3],
    pub inertia: [f64; 3],

    pub elevator_rad: f64,
    pub aileron_rad: f64,
    pub rudder_rad: f64,
    pub spoiler: f64,
    pub flap_rad: f64,
    pub slat_rad: f64,
    pub throttle: [f64; 2],
    pub gear_position: f64,
    pub brake: [f64; 2],
    pub steering_rad: f64,
    pub parking_brake: i32,
    pub on_ground: i32,

    pub rho_kg_m3: f64,
    pub temperature_k: f64,
    pub pressure_pa: f64,
    pub speed_of_sound: f64,
    pub wind_ned: [f64; 3],
    pub turbulence_ned: [f64; 3],
    pub ground_elevation_m: f64,

    pub qbar_pa: f64,
    pub alpha_rad: f64,
    pub beta_rad: f64,
    pub tas_m_s: f64,
    pub eas_m_s: f64,
    pub mach: f64,
    pub lift_n: f64,
    pub drag_n: f64,
    pub side_force_n: f64,
    pub pitch_mom: f64,
    pub roll_mom: f64,
    pub yaw_mom: f64,

    pub n1: [f64; 2],
    pub n2: [f64; 2],
    pub egt_c: [f64; 2],
    pub fuel_flow_kg_s: [f64; 2],
    pub thrust_n: [f64; 2],
    pub oil_pressure_psi: [f64; 2],
    pub vibration: [f64; 2],
    pub engine_running: [i32; 2],

    pub accel_body: [f64; 3],
    pub gear_compression: [f64; 4],
    pub wheel_speed: [f64; 3],
    pub g_load: f64,
    pub contact: i32,
}

impl A320PhysicsState {
    /// A plausible on-runway, engines-off starting state (SI units).
    pub fn parked() -> Self {
        let mut s = Self::default();
        s.quat[0] = 1.0;
        // NED z is positive down: CG sits 2.45 m ABOVE the runway plane,
        // so its NED z coordinate is negative.
        s.position_ned[2] = -2.45;
        s.mass_kg = 64_000.0;
        s.inertia = [1.4e6, 3.1e6, 4.1e6];
        s.rho_kg_m3 = crate::units::RHO0_KG_M3;
        s.temperature_k = crate::units::T0_K;
        s.pressure_pa = crate::units::P0_PA;
        s.speed_of_sound = 340.29;
        s.on_ground = 1;
        s.gear_position = 1.0;
        s.ground_elevation_m = 0.0;
        s
    }

    /// Altitude above the datum (metres), derived from NED z (down positive).
    pub fn altitude_m(&self) -> f64 { -self.position_ned[2] }
}

/// Summary of one engine for instruments and systems (C++ owns the model,
/// Rust mirrors the outputs here for display; these are read-only views).
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct EngineSummary {
    pub n1: f64,
    pub n2: f64,
    pub egt_c: f64,
    pub fuel_flow_kg_s: f64,
    pub thrust_n: f64,
    pub running: bool,
    pub fuel_on: bool,
    pub starter: bool,
    pub igniter: bool,
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct ElectricalState {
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

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct FuelSummary {
    pub total_kg: f64,
    pub outer_left_kg: f64,
    pub inner_left_kg: f64,
    pub center_kg: f64,
    pub inner_right_kg: f64,
    pub outer_right_kg: f64,
    pub pumps_on: bool,
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct HydraulicSummary {
    /// Green, Yellow, Blue system pressures in Pa.
    pub pressure_pa: [f64; 3],
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct GearSummary {
    pub position: f64,
    pub doors_open: f64,
    pub down_and_locked: [bool; 3],
    pub brakes: [f64; 2],
    pub parking_brake: bool,
    pub steering_rad: f64,
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct ApState {
    pub engaged: bool,
    pub flight_director_on: bool,
    pub auto_thrust: bool,
    pub selected_heading_deg: f64,
    pub selected_altitude_ft: f64,
    pub selected_speed_kt: f64,
    pub active_lateral_mode: u8,
    pub active_vertical_mode: u8,
    pub armed_lateral_mode: u8,
    pub armed_vertical_mode: u8,
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct NavState {
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub heading_true_deg: f64,
    pub track_deg: f64,
    pub ground_speed_kt: f64,
    pub active_waypoint: [u8; 8],
    pub route_len: usize,
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct WeatherState {
    pub wind_direction_deg: f64,
    pub wind_speed_kt: f64,
    pub visibility_m: f64,
    pub cloud_base_m: f64,
    pub precipitation_mm_h: f64,
    pub turbulence: f64,
    pub temperature_c: f64,
    pub qnh_pa: f64,
}

/// The single, explicitly-passed state object shared by every subsystem.
/// Subsystems write only the fields they own (see STATE_OWNERSHIP.md) and
/// read fields they depend on.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct AircraftState {
    pub t: f64,
    pub physics: A320PhysicsState,
    pub engines: [EngineSummary; 2],
    pub electrical: ElectricalState,
    pub fuel: FuelSummary,
    pub hydraulic: HydraulicSummary,
    pub gear: GearSummary,
    pub autoflight: ApState,
    pub nav: NavState,
    pub weather: WeatherState,
    /// Master warning/caution latched by the warning system (bitmask).
    pub warnings: u64,
    /// Set to true when any subsystem reports a failure condition.
    pub failure_active: bool,
}

/// Environment inputs shared by all subsystems (not mutated by them).
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Environment {
    pub dt: f64,
    pub time_of_day_s: f64,
    pub sea_level_pressure_pa: f64,
    pub sea_level_temperature_k: f64,
}
