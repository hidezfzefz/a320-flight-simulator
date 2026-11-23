//! Shared, deterministic test fixtures for the three display renderers.
//!
//! Compiled only for `cargo test -p cockpit`. Nothing here is used by the
//! renderer code itself; it exists so the state-change sensitivity tests of
//! PFD, ND and ECAM all exercise the same well-defined baseline.

use crate::pfd::display_list::{DisplayItem, DisplayList};
use instruments::{compute_instruments, InstrumentData};
use sim_types::state::{A320PhysicsState, AircraftState};

/// A finite, valid flight snapshot that produces no fallback notes in the
/// instruments layer. Every subsystem field is populated with a distinct,
/// non-saturated value so single-field mutations are observable.
pub fn flight_state() -> AircraftState {
    let mut state = AircraftState::default();
    state.t = 1_234.5;

    state.physics = A320PhysicsState::parked();
    state.physics.position_ned = [1_000.0, -400.0, -1_000.0];
    state.physics.velocity_ned = [80.0, 10.0, -5.0];
    state.physics.quat = [1.0, 0.0, 0.0, 0.0];
    state.physics.ground_elevation_m = 0.0;
    // ~9.9k ft pressure altitude, so the FD pitch command is not saturated.
    state.physics.pressure_pa = 70_000.0;
    state.physics.alpha_rad = 0.05;
    state.physics.beta_rad = -0.02;
    state.physics.tas_m_s = 140.0;
    state.physics.eas_m_s = 120.0;
    state.physics.mach = 0.42;
    state.physics.g_load = 1.1;

    state.engines[0].n1 = 82.0;
    state.engines[0].n2 = 91.0;
    state.engines[0].egt_c = 640.0;
    state.engines[0].fuel_flow_kg_s = 0.72;
    state.engines[0].thrust_n = 74_000.0;
    state.engines[0].running = true;
    state.engines[0].fuel_on = true;
    state.engines[1].n1 = 80.0;
    state.engines[1].n2 = 90.0;
    state.engines[1].egt_c = 620.0;
    state.engines[1].fuel_flow_kg_s = 0.68;
    state.engines[1].thrust_n = 70_000.0;
    state.engines[1].running = true;
    state.engines[1].fuel_on = true;

    state.electrical.battery_v = 28.2;
    state.electrical.battery_soc = 0.86;
    state.electrical.ac_bus_1_v = 115.0;
    state.electrical.ac_bus_2_v = 114.5;
    state.electrical.dc_bus_1_v = 28.1;
    state.electrical.dc_bus_2_v = 27.9;
    state.electrical.apu_running = false;
    state.electrical.apu_gen_on = false;
    state.electrical.external_power = true;
    state.electrical.gen_1_on = true;
    state.electrical.gen_2_on = true;

    state.fuel.total_kg = 12_000.0;
    state.fuel.outer_left_kg = 2_000.0;
    state.fuel.inner_left_kg = 3_000.0;
    state.fuel.center_kg = 2_000.0;
    state.fuel.inner_right_kg = 3_000.0;
    state.fuel.outer_right_kg = 2_000.0;
    state.fuel.pumps_on = true;

    // 3000 psi-class systems, above the instruments caution threshold.
    state.hydraulic.pressure_pa = [2.0e7, 2.05e7, 1.95e7];

    state.gear.position = 0.4;
    state.gear.doors_open = 0.6;
    state.gear.down_and_locked = [true, false, true];
    state.gear.brakes = [0.2, 0.4];
    state.gear.parking_brake = false;

    state.autoflight.engaged = true;
    state.autoflight.flight_director_on = true;
    state.autoflight.auto_thrust = false;
    state.autoflight.selected_heading_deg = 135.0;
    state.autoflight.selected_altitude_ft = 10_000.0;
    state.autoflight.selected_speed_kt = 250.0;
    state.autoflight.active_lateral_mode = 2;
    state.autoflight.active_vertical_mode = 1;
    state.autoflight.armed_lateral_mode = 3;
    state.autoflight.armed_vertical_mode = 4;

    state.nav.latitude_deg = 37.618_9;
    state.nav.longitude_deg = -122.375_2;
    state.nav.heading_true_deg = 123.4;
    state.nav.track_deg = 120.1;
    state.nav.ground_speed_kt = 246.0;
    state.nav.active_waypoint = *b"KSFO    ";
    state.nav.route_len = 5;

    state.weather.wind_direction_deg = 280.0;
    state.weather.wind_speed_kt = 18.0;
    state.weather.visibility_m = 9_000.0;
    state.weather.temperature_c = 14.0;
    state.weather.qnh_pa = 101_325.0;

    state.warnings = 0;
    state.failure_active = false;
    state
}

/// A deliberately degraded snapshot used to verify fallback *labelling*.
pub fn fallback_state() -> AircraftState {
    let mut state = flight_state();
    state.physics.quat = [0.0; 4];
    state.physics.pressure_pa = 0.0;
    state.physics.ground_elevation_m = 2_000.0;
    state.physics.mach = 1.4;
    state.nav.active_waypoint = [0; 8];
    state
}

/// Hamilton product of two scalar-first quaternions.
fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let (aw, ax, ay, az) = (a[0], a[1], a[2], a[3]);
    let (bw, bx, by, bz) = (b[0], b[1], b[2], b[3]);
    [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]
}

/// Applies a pure body-axis pitch increment (keeps the quaternion unit).
pub fn rotate_pitch(state: &mut AircraftState, degrees: f64) {
    let half = degrees.to_radians() / 2.0;
    state.physics.quat = quat_mul(state.physics.quat, [half.cos(), 0.0, half.sin(), 0.0]);
}

/// Applies a pure body-axis roll increment (keeps the quaternion unit).
pub fn rotate_roll(state: &mut AircraftState, degrees: f64) {
    let half = degrees.to_radians() / 2.0;
    state.physics.quat = quat_mul(state.physics.quat, [half.cos(), half.sin(), 0.0, 0.0]);
}

/// Asserts that mutating one state field changes exactly the identified
/// reading (text and, where present, numeric value) and its rendered text.
pub fn assert_sensitive<R>(
    base: &AircraftState,
    id: &'static str,
    mutate: impl Fn(&mut AircraftState),
    render: R,
) where
    R: Fn(&InstrumentData) -> DisplayList,
{
    let mut changed = *base;
    mutate(&mut changed);
    assert_ne!(*base, changed, "mutation for {} was a no-op", id);

    let before = render(&compute_instruments(base));
    let after = render(&compute_instruments(&changed));
    let a = before.value(id).unwrap_or_else(|| panic!("missing value {}", id));
    let b = after.value(id).unwrap_or_else(|| panic!("missing value {}", id));
    assert_ne!(a.text, b.text, "text of {} did not follow state", id);
    if let (Some(x), Some(y)) = (a.numeric, b.numeric) {
        assert_ne!(x, y, "numeric value of {} did not follow state", id);
    }
    assert_draws_value(&before, id, &a.text);
    assert_draws_value(&after, id, &b.text);
}

fn assert_draws_value(list: &DisplayList, id: &str, text: &str) {
    assert!(
        list.items.iter().any(|item| matches!(
            item,
            DisplayItem::Text(t) if t.value_id.as_deref() == Some(id) && t.text == text
        )),
        "value {} ({:?}) was registered but not drawn",
        id,
        text
    );
}

/// Checks display-list hygiene: every reading is drawn, has a stable id and
/// names at least one source state field, and the ASCII fallback shows it.
pub fn assert_well_formed(list: &DisplayList) {
    let mut ids = std::collections::HashSet::new();
    for value in &list.values {
        assert!(ids.insert(value.id.as_str()), "duplicate value id {}", value.id);
        assert!(!value.sources.is_empty(), "value {} has no source field", value.id);
        assert!(!value.text.is_empty(), "value {} has empty text", value.id);
        if let Some(n) = value.numeric {
            assert!(n.is_finite(), "value {} is not finite", value.id);
        }
        assert_draws_value(list, &value.id, &value.text);
        assert!(
            list.ascii().contains(&value.id),
            "ASCII fallback omitted {}",
            value.id
        );
    }
    for item in &list.items {
        if let DisplayItem::Text(t) = item {
            if let Some(id) = t.value_id.as_deref() {
                let value = list.value(id).unwrap_or_else(|| panic!("dangling value id {}", id));
                assert_eq!(value.text, t.text, "drawn text differs from {}", id);
            }
        }
    }
    assert!(
        list.items
            .iter()
            .any(|item| matches!(item, DisplayItem::Shape(_))),
        "display list has no drawable geometry"
    );
}

/// Asserts that all advertised reading ids are present. Displays with
/// dynamic rows (e.g. ECAM alerts) may expose additional values.
pub fn assert_ids_present(list: &DisplayList, ids: &[&'static str]) {
    for id in ids {
        assert!(list.value(*id).is_some(), "missing advertised value {}", id);
    }
}

/// Asserts that no value exists beyond the advertised set (fixed-layout
/// displays only).
pub fn assert_no_extra_values(list: &DisplayList, ids: &[&'static str]) {
    assert_eq!(
        list.values.len(),
        ids.len(),
        "display list value set changed; update the advertisement and tests"
    );
}
