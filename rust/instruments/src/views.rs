//! Structured, renderer-agnostic views of `InstrumentData`.
//!
//! A 2D renderer can walk `groups` / `fields`; the CLI can pass the same view
//! to `crate::ascii::render_view_ascii`. `numeric` carries the unformatted value
//! so a graphical renderer can lay out tapes/needles without re-parsing text.

use crate::data::{AlertSeverity, InstrumentData};

/// One labelled value in a display group.
#[derive(Clone, Debug, PartialEq)]
pub struct ViewField {
    pub label: String,
    pub value: String,
    pub unit: String,
    /// The underlying number, when this field is numeric.
    pub numeric: Option<f64>,
}

/// A named block of fields (e.g. "Airspeed", "Engines").
#[derive(Clone, Debug, PartialEq)]
pub struct ViewGroup {
    pub title: String,
    pub fields: Vec<ViewField>,
}

/// A complete PFD, ND or ECAM page description.
#[derive(Clone, Debug, PartialEq)]
pub struct DisplayView {
    pub title: String,
    pub groups: Vec<ViewGroup>,
}

fn num(label: &str, value: f64, unit: &str, digits: usize) -> ViewField {
    ViewField {
        label: label.to_string(),
        value: format!("{:.*}", digits, value),
        unit: unit.to_string(),
        numeric: Some(value),
    }
}

fn int_num(label: &str, value: f64, unit: &str) -> ViewField {
    ViewField {
        label: label.to_string(),
        value: format!("{:.0}", value),
        unit: unit.to_string(),
        numeric: Some(value),
    }
}

fn flag(label: &str, value: bool) -> ViewField {
    ViewField {
        label: label.to_string(),
        value: if value { "ON" } else { "OFF" }.to_string(),
        unit: String::new(),
        numeric: None,
    }
}

fn text(label: &str, value: &str) -> ViewField {
    ViewField {
        label: label.to_string(),
        value: value.to_string(),
        unit: String::new(),
        numeric: None,
    }
}

/// Primary Flight Display view: airspeed, attitude, altitude, heading, FD, FMA.
pub fn pfd_view(d: &InstrumentData) -> DisplayView {
    let groups = vec![
        ViewGroup {
            title: "Airspeed".to_string(),
            fields: vec![
                num("IAS", d.airspeed.ias_kt, "kt", 1),
                num("EAS", d.airspeed.eas_kt, "kt", 1),
                num("TAS", d.airspeed.tas_kt, "kt", 1),
                num("MACH", d.airspeed.mach, "", 3),
                num("GS", d.airspeed.ground_speed_kt, "kt", 1),
            ],
        },
        ViewGroup {
            title: "Attitude".to_string(),
            fields: vec![
                num("PITCH", d.attitude.pitch_deg, "deg", 1),
                num("ROLL", d.attitude.roll_deg, "deg", 1),
                num("G", d.attitude.load_factor_g, "g", 2),
                num("ALPHA", d.attitude.alpha_deg, "deg", 1),
                num("BETA", d.attitude.beta_deg, "deg", 1),
            ],
        },
        ViewGroup {
            title: "Altitude".to_string(),
            fields: vec![
                int_num("PRESS ALT", d.altitude.pressure_altitude_ft, "ft"),
                int_num("RADIO ALT", d.altitude.radio_altitude_ft, "ft"),
                int_num("V/S", d.altitude.vertical_speed_fpm, "fpm"),
            ],
        },
        ViewGroup {
            title: "Heading".to_string(),
            fields: vec![
                num("HDG TRUE", d.attitude.heading_true_deg, "deg", 1),
                num("TRACK", d.attitude.track_deg, "deg", 1),
            ],
        },
        ViewGroup {
            title: "Flight Director".to_string(),
            fields: vec![
                num("FD ROLL", d.fma.fd_roll_command_deg, "deg", 1),
                num("FD PITCH", d.fma.fd_pitch_command_deg, "deg", 1),
                num("SEL HDG", d.fma.selected_heading_deg, "deg", 1),
                int_num("SEL ALT", d.fma.selected_altitude_ft, "ft"),
                num("SEL SPD", d.fma.selected_speed_kt, "kt", 1),
            ],
        },
        ViewGroup {
            title: "FMA".to_string(),
            fields: vec![
                flag("AP", d.fma.autopilot_engaged),
                flag("FD", d.fma.flight_director_on),
                flag("A/THR", d.fma.auto_thrust),
                text("LATERAL", &d.fma.active_lateral),
                text("VERTICAL", &d.fma.active_vertical),
                text("ARM LAT", &d.fma.armed_lateral),
                text("ARM VERT", &d.fma.armed_vertical),
            ],
        },
    ];
    DisplayView {
        title: "PFD".to_string(),
        groups,
    }
}

/// Navigation Display view: position, route, wind and ground track.
pub fn nd_view(d: &InstrumentData) -> DisplayView {
    let groups = vec![
        ViewGroup {
            title: "Position".to_string(),
            fields: vec![
                num("LAT", d.navigation.latitude_deg, "deg", 4),
                num("LON", d.navigation.longitude_deg, "deg", 4),
                num("HDG TRUE", d.attitude.heading_true_deg, "deg", 1),
                num("TRACK", d.attitude.track_deg, "deg", 1),
                num("GS", d.airspeed.ground_speed_kt, "kt", 1),
            ],
        },
        ViewGroup {
            title: "Route".to_string(),
            fields: vec![
                text("TO WAYPOINT", &d.navigation.active_waypoint),
                ViewField {
                    label: "ROUTE LEN".to_string(),
                    value: d.navigation.route_len.to_string(),
                    unit: String::new(),
                    numeric: Some(d.navigation.route_len as f64),
                },
            ],
        },
        ViewGroup {
            title: "Wind / Weather".to_string(),
            fields: vec![
                num("WIND DIR", d.navigation.wind_direction_deg, "deg", 1),
                num("WIND SPD", d.navigation.wind_speed_kt, "kt", 1),
                num("OAT", d.navigation.outside_air_temp_c, "C", 1),
                int_num("VISIBILITY", d.navigation.visibility_m, "m"),
                num("QNH", d.navigation.qnh_pa, "Pa", 0),
            ],
        },
    ];
    DisplayView {
        title: "ND".to_string(),
        groups,
    }
}

/// Electronic Centralised Aircraft Monitor view: engines, systems, alerts.
pub fn ecam_view(d: &InstrumentData) -> DisplayView {
    let mut groups = vec![
        ViewGroup {
            title: "Engines".to_string(),
            fields: vec![
                num("N1 1", d.engines[0].n1_percent, "%", 1),
                num("EGT 1", d.engines[0].egt_c, "C", 0),
                num("FF 1", d.engines[0].fuel_flow_kg_s, "kg/s", 3),
                num("N1 2", d.engines[1].n1_percent, "%", 1),
                num("EGT 2", d.engines[1].egt_c, "C", 0),
                num("FF 2", d.engines[1].fuel_flow_kg_s, "kg/s", 3),
            ],
        },
        ViewGroup {
            title: "Fuel".to_string(),
            fields: vec![
                num("TOTAL FUEL", d.fuel.total_kg, "kg", 1),
                num("OUTER L", d.fuel.outer_left_kg, "kg", 1),
                num("INNER L", d.fuel.inner_left_kg, "kg", 1),
                num("CENTER", d.fuel.center_kg, "kg", 1),
                num("INNER R", d.fuel.inner_right_kg, "kg", 1),
                num("OUTER R", d.fuel.outer_right_kg, "kg", 1),
                flag("PUMPS", d.fuel.pumps_on),
            ],
        },
        ViewGroup {
            title: "Electrical".to_string(),
            fields: vec![
                num("AC BUS 1", d.electrical.ac_bus_1_v, "V", 1),
                num("AC BUS 2", d.electrical.ac_bus_2_v, "V", 1),
                num("DC BUS 1", d.electrical.dc_bus_1_v, "V", 1),
                num("DC BUS 2", d.electrical.dc_bus_2_v, "V", 1),
                num("BAT", d.electrical.battery_v, "V", 1),
                flag("APU GEN", d.electrical.apu_gen_on),
                flag("EXT PWR", d.electrical.external_power),
            ],
        },
        ViewGroup {
            title: "Hydraulic".to_string(),
            fields: vec![
                num("GREEN", d.hydraulic.green_psi, "psi", 0),
                num("YELLOW", d.hydraulic.yellow_psi, "psi", 0),
                num("BLUE", d.hydraulic.blue_psi, "psi", 0),
            ],
        },
        ViewGroup {
            title: "Gear".to_string(),
            fields: vec![
                num("GEAR POS", d.gear.position, "", 2),
                text("GEAR STATUS", &d.gear.status),
                num("DOORS", d.gear.doors_open, "", 2),
                flag("PARK BRK", d.gear.parking_brake),
            ],
        },
    ];

    let mut alert_fields = Vec::new();
    for alert in &d.alerts {
        let severity = match alert.severity {
            AlertSeverity::Warning => "WARN",
            AlertSeverity::Caution => "CAUT",
            AlertSeverity::Advisory => "ADV",
        };
        alert_fields.push(text(severity, &alert.text));
    }
    if alert_fields.is_empty() {
        alert_fields.push(text("NORMAL", "NO ALERTS"));
    }
    groups.push(ViewGroup {
        title: "Alerts".to_string(),
        fields: alert_fields,
    });

    DisplayView {
        title: "ECAM".to_string(),
        groups,
    }
}
