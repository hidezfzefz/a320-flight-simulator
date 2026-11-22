//! Safe Rust wrapper around the C++ flight-model C ABI.
//! Owned by the principal architect; subagents may use but not edit it.

#![deny(unsafe_op_in_unsafe_fn)]

use sim_types::state::A320PhysicsState;

pub const API_VERSION: i32 = 1;

#[repr(C)]
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct A320Config {
    pub mass_empty_kg: f64,
    pub mass_max_takeoff_kg: f64,
    pub wing_area_m2: f64,
    pub wing_span_m: f64,
    pub mac_m: f64,
    pub cg_ref_x_m: f64,
    pub ixx: f64,
    pub iyy: f64,
    pub izz: f64,
    pub ixz: f64,
    pub thrust_max_per_engine_n: f64,
    pub engine_spool_time_s: f64,
    pub cd0: f64,
    pub oswald_efficiency: f64,
    pub cl_alpha: f64,
    pub cl_max_clean: f64,
    pub cl_max_landing: f64,
    pub stall_alpha_deg: f64,
    pub gear_height_m: f64,
    pub wheelbase_m: f64,
    pub track_m: f64,
}

#[repr(C)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Status {
    Ok = 0,
    NullPointer = -1,
    InvalidArgument = -2,
    Version = -3,
    Internal = -4,
    NotInitialized = -5,
}

impl Status {
    fn from_raw(v: i32) -> Self {
        match v {
            0 => Status::Ok,
            -1 => Status::NullPointer,
            -2 => Status::InvalidArgument,
            -3 => Status::Version,
            -4 => Status::Internal,
            -5 => Status::NotInitialized,
            _ => Status::Internal,
        }
    }
    pub fn is_ok(self) -> bool { self == Status::Ok }
}

#[repr(C)]
struct Handle { _private: [u8; 0] }

unsafe extern "C" {
    fn a320_api_version() -> i32;
    fn a320_version_string() -> *const std::os::raw::c_char;
    fn a320_config_default(cfg: *mut A320Config) -> StatusRaw;
    fn a320_create(cfg: *const A320Config) -> *mut Handle;
    fn a320_destroy(handle: *mut Handle);
    fn a320_step(handle: *mut Handle, state: *mut A320PhysicsState, dt: f64) -> StatusRaw;
    fn a320_reset(handle: *mut Handle, state: *const A320PhysicsState) -> StatusRaw;
    fn a320_set_engine_control(handle: *mut Handle, engine: i32, fuel_on: i32,
                               starter: i32, igniter: i32) -> StatusRaw;
}
type StatusRaw = i32;

/// Owned handle to the C++ flight model. Not `Sync`: call from one thread.
pub struct FlightModel {
    handle: *mut Handle,
}

impl FlightModel {
    /// Create a model with default (documented-estimate) configuration.
    pub fn new() -> Result<Self, Status> {
        Self::with_config(&default_config())
    }

    /// Create a model with an explicit configuration.
    pub fn with_config(cfg: &A320Config) -> Result<Self, Status> {
        // SAFETY: cfg is a valid repr(C) pointer for the call duration.
        let h = unsafe { a320_create(cfg as *const A320Config) };
        if h.is_null() {
            Err(Status::Internal)
        } else {
            Ok(FlightModel { handle: h })
        }
    }

    /// Advance one fixed step. `state` INPUT fields must be set by the caller.
    pub fn step(&mut self, state: &mut A320PhysicsState, dt: f64) -> Result<(), Status> {
        // SAFETY: handle is owned and valid; state is a valid repr(C) pointer.
        let s = unsafe { a320_step(self.handle, state as *mut A320PhysicsState, dt) };
        Status::from_raw(s).is_ok().then_some(()).ok_or(Status::from_raw(s))
    }

    /// Reset internal integrator/filter state from `state`.
    pub fn reset(&mut self, state: &A320PhysicsState) -> Result<(), Status> {
        let s = unsafe { a320_reset(self.handle, state as *const A320PhysicsState) };
        Status::from_raw(s).is_ok().then_some(()).ok_or(Status::from_raw(s))
    }

    /// Set fuel/starter/igniter for engine 0 or 1.
    pub fn set_engine_control(&mut self, engine: usize, fuel_on: bool,
                              starter: bool, igniter: bool) -> Result<(), Status> {
        if engine > 1 { return Err(Status::InvalidArgument); }
        let s = unsafe {
            a320_set_engine_control(self.handle, engine as i32, fuel_on as i32,
                                     starter as i32, igniter as i32)
        };
        Status::from_raw(s).is_ok().then_some(()).ok_or(Status::from_raw(s))
    }
}

impl Drop for FlightModel {
    fn drop(&mut self) {
        // SAFETY: handle is owned exclusively by this instance.
        unsafe { a320_destroy(self.handle) }
    }
}

/// Returns the ABI version reported by the C++ library.
pub fn abi_version() -> i32 { unsafe { a320_api_version() } }

/// Implementation version string from C++.
pub fn version_string() -> &'static str {
    unsafe {
        let p = a320_version_string();
        if p.is_null() {
            "unknown"
        } else {
            std::ffi::CStr::from_ptr(p).to_str().unwrap_or("invalid-utf8")
        }
    }
}

/// Default documented-estimate configuration, queried from the C++ library.
pub fn default_config() -> A320Config {
    let mut c = A320Config::default();
    // SAFETY: c is a valid repr(C) pointer; C++ only writes to it.
    let _ = unsafe { a320_config_default(&mut c as *mut A320Config) };
    c
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn abi_version_matches_header() {
        assert_eq!(abi_version(), API_VERSION);
    }

    #[test]
    fn version_string_is_available() {
        assert!(!version_string().is_empty());
    }

    #[test]
    fn default_config_is_sane() {
        let c = default_config();
        assert!(c.mass_empty_kg > 0.0);
        assert!(c.wing_area_m2 > 0.0);
    }

    #[test]
    fn step_rejects_bad_dt() {
        let mut m = FlightModel::new().expect("create model");
        let mut s = sim_types::state::A320PhysicsState::parked();
        assert!(!m.step(&mut s, 0.0).is_ok());
        assert!(!m.step(&mut s, -0.1).is_ok());
    }

    #[test]
    fn step_on_ground_is_finite() {
        let mut m = FlightModel::new().expect("create model");
        let mut s = sim_types::state::A320PhysicsState::parked();
        m.reset(&s).expect("reset");
        for _ in 0..100 {
            m.step(&mut s, 1.0 / 120.0).expect("step");
        }
        assert!(s.tas_m_s.is_finite());
        assert!(s.lift_n.is_finite());
        assert!(s.position_ned.iter().all(|v| v.is_finite()));
    }
}
