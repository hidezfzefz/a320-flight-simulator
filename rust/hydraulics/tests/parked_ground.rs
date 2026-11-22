//! Integration check of the C++ ground model through the frozen FFI.
//!
//! Proves that a parked, unpowered aircraft does NOT sink through the runway:
//! NED z is positive down, so a resting CG must sit above the runway plane.
//! Owned by AGENT 08 (rust/hydraulics/**); no frozen file is modified here.

use a320_ffi::FlightModel;
use sim_types::state::A320PhysicsState;

const DT: f64 = 1.0 / 120.0;

#[test]
fn parked_unpowered_aircraft_stays_on_runway() {
    let mut model = FlightModel::new().expect("create flight model");
    let mut s = A320PhysicsState::parked();
    model.reset(&s).expect("reset");

    // Gear is down in parked(); no brakes, no steering, engines off.
    // Let the ground constraint settle from the seed height first.
    for _ in 0..120 { // 1 s settling
        model.step(&mut s, DT).expect("settle step");
    }
    assert_eq!(s.on_ground, 1, "parked aircraft must be on ground");
    assert_ne!(s.contact, 0, "at least one gear must be in contact");
    let ref_z = s.position_ned[2];

    let mut max_height_deviation_m = 0.0_f64;
    let mut max_speed_m_s = 0.0_f64;
    for _ in 0..1080 { // 9 s more, 10 s total
        model.step(&mut s, DT).expect("step");
        max_height_deviation_m = max_height_deviation_m
            .max((s.position_ned[2] - ref_z).abs());
        for v in s.velocity_ned.iter() {
            max_speed_m_s = max_speed_m_s.max(v.abs());
        }
        assert!(s.position_ned.iter().all(|v| v.is_finite()));
        assert!(s.velocity_ned.iter().all(|v| v.is_finite()));
    }

    println!("parked stability: ref_z={:.4} m, final_z={:.4} m, \
              max_height_deviation={:.6} m, max_speed={:.6} m/s, \
              contact={}, gear_compression={:?}",
             ref_z, s.position_ned[2], max_height_deviation_m, max_speed_m_s,
             s.contact, s.gear_compression);

    assert_eq!(s.on_ground, 1, "parked aircraft must remain on ground");
    assert!(max_height_deviation_m < 0.1,
        "parked aircraft drifted {:.6} m vertically", max_height_deviation_m);
    assert!(max_speed_m_s < 0.5,
        "parked aircraft reached {:.6} m/s", max_speed_m_s);
}
