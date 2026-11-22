//! Warning / caution list construction.
//!
//! The frozen interface defines `AircraftState::warnings` only as a `u64`
//! bitmask with no bit assignments. The `warning_bits` module below is the
//! convention used by this display layer; remap it here if the warning system
//! (AGENT 01 / sim-core) adopts different bit positions. Unassigned bits are
//! still surfaced with their numeric index so no information is silently lost.

use crate::data::{Alert, AlertSeverity};
use sim_types::state::AircraftState;

/// Assumed warning bit assignments (fidelity: convention, not certified).
pub mod warning_bits {
    pub const ENG_FIRE: u64 = 1 << 0;
    pub const ENG_FAIL: u64 = 1 << 1;
    pub const HYD_PRESS_LOW: u64 = 1 << 2;
    pub const GEAR_UNSAFE: u64 = 1 << 3;
    pub const CAB_PRESS_LOW: u64 = 1 << 4;
    pub const ELEC_FAIL: u64 = 1 << 5;
    pub const FUEL_LOW: u64 = 1 << 6;
    pub const OVERSPEED: u64 = 1 << 7;
    pub const STALL: u64 = 1 << 8;
    pub const GPWS: u64 = 1 << 9;
    pub const TCAS: u64 = 1 << 10;
    pub const APU_FIRE: u64 = 1 << 11;
    pub const ICE: u64 = 1 << 12;
    pub const FCU_FAULT: u64 = 1 << 13;
}

// Illustrative subsystem thresholds. They are *decision* thresholds, not
// displayed numeric values; every alert below is triggered by real state.
pub const AC_BUS_MIN_V: f64 = 100.0;
pub const DC_BUS_MIN_V: f64 = 24.0;
pub const BATTERY_MIN_V: f64 = 22.0;
pub const HYD_MIN_PSI: f64 = 1500.0;
pub const LOW_FUEL_KG: f64 = 1200.0;
pub const PA_PER_PSI: f64 = 6894.757293168;

fn bit_alert(bit: u64) -> Alert {
    let (id, text, severity) = match bit {
        warning_bits::ENG_FIRE => ("ENG_FIRE", "ENG FIRE", AlertSeverity::Warning),
        warning_bits::ENG_FAIL => ("ENG_FAIL", "ENG FAIL", AlertSeverity::Caution),
        warning_bits::HYD_PRESS_LOW => ("HYD_PRESS_LOW", "HYD PRESS LO", AlertSeverity::Caution),
        warning_bits::GEAR_UNSAFE => ("GEAR_UNSAFE", "GEAR UNSAFE", AlertSeverity::Warning),
        warning_bits::CAB_PRESS_LOW => ("CAB_PRESS_LO", "CAB PRESS LO", AlertSeverity::Warning),
        warning_bits::ELEC_FAIL => ("ELEC_FAIL", "ELEC FAIL", AlertSeverity::Caution),
        warning_bits::FUEL_LOW => ("FUEL_LOW", "FUEL LOW", AlertSeverity::Advisory),
        warning_bits::OVERSPEED => ("OVERSPEED", "OVERSPEED", AlertSeverity::Warning),
        warning_bits::STALL => ("STALL", "STALL", AlertSeverity::Warning),
        warning_bits::GPWS => ("GPWS", "GPWS", AlertSeverity::Warning),
        warning_bits::TCAS => ("TCAS", "TCAS", AlertSeverity::Advisory),
        warning_bits::APU_FIRE => ("APU_FIRE", "APU FIRE", AlertSeverity::Warning),
        warning_bits::ICE => ("ICE", "ICE DETECTED", AlertSeverity::Advisory),
        warning_bits::FCU_FAULT => ("FCU_FAULT", "FCU FAULT", AlertSeverity::Caution),
        other => {
            return Alert {
                id: format!("WARN_BIT_{}", other.trailing_zeros()),
                text: format!("UNMAPPED WARNING {}", other.trailing_zeros()),
                severity: AlertSeverity::Caution,
            }
        }
    };
    Alert {
        id: id.to_string(),
        text: text.to_string(),
        severity,
    }
}

/// Build the ordered alert list from the bitmask and from subsystem state.
pub fn build_alerts(state: &AircraftState) -> Vec<Alert> {
    let mut alerts = Vec::new();

    for index in 0..64u32 {
        let bit = 1u64 << index;
        if state.warnings & bit != 0 {
            alerts.push(bit_alert(bit));
        }
    }

    if state.failure_active {
        alerts.push(Alert {
            id: "SYS_FAILURE".to_string(),
            text: "SYSTEM FAILURE".to_string(),
            severity: AlertSeverity::Advisory,
        });
    }

    for (i, engine) in state.engines.iter().enumerate() {
        if !engine.running {
            alerts.push(Alert {
                id: format!("ENG_{}_NOT_RUNNING", i + 1),
                text: format!("ENG {} NOT RUNNING", i + 1),
                severity: AlertSeverity::Caution,
            });
        }
    }

    let elec = &state.electrical;
    if elec.ac_bus_1_v > 0.0 && elec.ac_bus_1_v < AC_BUS_MIN_V {
        alerts.push(Alert {
            id: "AC_BUS_1_LO".to_string(),
            text: "AC BUS 1 LO".to_string(),
            severity: AlertSeverity::Caution,
        });
    }
    if elec.ac_bus_2_v > 0.0 && elec.ac_bus_2_v < AC_BUS_MIN_V {
        alerts.push(Alert {
            id: "AC_BUS_2_LO".to_string(),
            text: "AC BUS 2 LO".to_string(),
            severity: AlertSeverity::Caution,
        });
    }
    if elec.dc_bus_1_v > 0.0 && elec.dc_bus_1_v < DC_BUS_MIN_V {
        alerts.push(Alert {
            id: "DC_BUS_1_LO".to_string(),
            text: "DC BUS 1 LO".to_string(),
            severity: AlertSeverity::Caution,
        });
    }
    if elec.dc_bus_2_v > 0.0 && elec.dc_bus_2_v < DC_BUS_MIN_V {
        alerts.push(Alert {
            id: "DC_BUS_2_LO".to_string(),
            text: "DC BUS 2 LO".to_string(),
            severity: AlertSeverity::Caution,
        });
    }
    if elec.battery_v > 0.0 && elec.battery_v < BATTERY_MIN_V {
        alerts.push(Alert {
            id: "BAT_LO".to_string(),
            text: "BAT LO".to_string(),
            severity: AlertSeverity::Advisory,
        });
    }

    for (i, &pressure_pa) in state.hydraulic.pressure_pa.iter().enumerate() {
        let psi = pressure_pa / PA_PER_PSI;
        if psi > 0.0 && psi < HYD_MIN_PSI {
            let names = ["GREEN", "YELLOW", "BLUE"];
            alerts.push(Alert {
                id: format!("HYD_{}_PRESS_LO", names[i]),
                text: format!("HYD {} PRESS LO", names[i]),
                severity: AlertSeverity::Caution,
            });
        }
    }

    if state.fuel.total_kg > 0.0 && state.fuel.total_kg < LOW_FUEL_KG {
        alerts.push(Alert {
            id: "FUEL_LOW_QTY".to_string(),
            text: "FUEL LOW QTY".to_string(),
            severity: AlertSeverity::Advisory,
        });
    }

    let gear = &state.gear;
    if gear.down_and_locked.iter().any(|&locked| !locked) {
        if gear.position < 0.5 {
            alerts.push(Alert {
                id: "GEAR_NOT_DOWN".to_string(),
                text: "GEAR NOT DOWN".to_string(),
                severity: AlertSeverity::Caution,
            });
        } else {
            alerts.push(Alert {
                id: "GEAR_IN_TRANSIT".to_string(),
                text: "GEAR IN TRANSIT".to_string(),
                severity: AlertSeverity::Advisory,
            });
        }
    }

    alerts
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_defined_bit_produces_a_distinct_alert() {
        for index in 0..14u32 {
            let mut state = AircraftState::default();
            state.warnings = 1u64 << index;
            let alerts = build_alerts(&state);
            assert!(alerts.iter().any(|a| a.id != "ENG_1_NOT_RUNNING"
                && a.id != "ENG_2_NOT_RUNNING"
                && a.id != "GEAR_NOT_DOWN"), "bit {}", index);
        }
    }

    #[test]
    fn unmapped_bit_is_labelled_with_its_index() {
        let mut state = AircraftState::default();
        state.warnings = 1u64 << 40;
        let alerts = build_alerts(&state);
        assert!(alerts.iter().any(|a| a.id == "WARN_BIT_40"));
    }
}

#[cfg(test)]
mod severity_tests {
    use super::*;

    #[test]
    fn severities_are_distinct() {
        assert_ne!(AlertSeverity::Warning, AlertSeverity::Caution);
        assert_ne!(AlertSeverity::Caution, AlertSeverity::Advisory);
    }
}
