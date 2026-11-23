//! Unit tests for the visual dataset: JSON validity, provenance coverage,
//! geometry consistency with the verified airport data, light expansion and
//! deterministic output. No rendering is involved.

use super::*;
use crate::geo::{geodetic_to_ned, GeoOrigin};
use crate::model::Surface;
use crate::World;

fn visual() -> AirportVisual {
    AirportVisual::ksfo().expect("embedded visual dataset must validate")
}

#[test]
fn embedded_visual_json_is_valid_and_complete() {
    let v = visual();
    assert_eq!(v.id, "ksfo_visual_v1");
    assert_eq!(v.airport_icao, "KSFO");
    assert_eq!(v.source_dataset, "data/airports/ksfo.json");
    assert_eq!(v.reference.latitude_deg, 37.619806);
    assert_eq!(v.reference.longitude_deg, -122.374821);
    assert_eq!(v.reference.elevation_m, 3.9624);
    assert_eq!(v.runway_patches().len(), 4);
    assert_eq!(v.building_patches().len(), 5);
    assert_eq!(v.taxiway_patches().len(), 4);
    assert_eq!(v.apron_patches().len(), 2);
    assert_eq!(v.light_runs().len(), 41);
    assert_eq!(v.point_lights().len(), 2);
    assert_eq!(v.terrain_patches().len(), 32);
    assert_eq!(v.markings().len(), 44);
    assert_eq!(v.runways[0].surface, Surface::Asphalt);
    // Each published runway end has a threshold bar and an approach light run.
    for r in &v.runways {
        for end in &r.ends {
            assert!(v
                .light_runs()
                .iter()
                .any(|l| l.id.starts_with(&format!("{}-{}", r.id, end.id))
                    && l.kind == LightKind::Threshold));
            assert!(v
                .light_runs()
                .iter()
                .any(|l| l.id.starts_with(&format!("{}-{}", r.id, end.id))
                    && l.kind == LightKind::Approach));
        }
    }
}

#[test]
fn provenance_is_licensed_and_every_entity_is_labelled() {
    let v = visual();
    let legend: Vec<&str> = v
        .provenance_legend()
        .iter()
        .map(|e| e.label.as_str())
        .collect();
    assert_eq!(
        legend,
        vec![
            "verified_source_derived",
            "estimated",
            "procedural",
            "placeholder",
        ]
    );
    assert!(v.licence.contains("Unlicense"));
    assert!(v.licence.contains("CC0-1.0"));

    // Every geometry entity carries a label that exists in the legend.
    for r in &v.runways {
        assert!(legend.contains(&r.provenance.as_str()));
        assert_eq!(r.provenance, Provenance::VerifiedSourceDerived);
        assert!(r
            .ends
            .iter()
            .all(|e| e.provenance == Provenance::VerifiedSourceDerived));
        assert!(r
            .markings
            .iter()
            .all(|m| m.provenance == Provenance::Procedural));
    }
    for t in &v.taxiways {
        assert_eq!(t.provenance, Provenance::Estimated);
        assert!(t
            .markings
            .iter()
            .all(|m| m.provenance == Provenance::Procedural));
    }
    assert!(v
        .aprons
        .iter()
        .all(|a| a.provenance == Provenance::Estimated));
    assert!(v
        .buildings
        .iter()
        .all(|b| b.provenance == Provenance::Estimated));
    assert!(v
        .light_runs
        .iter()
        .all(|l| l.provenance == Provenance::Procedural));
    assert!(v
        .point_lights
        .iter()
        .all(|l| l.provenance == Provenance::Procedural));
    assert!(v
        .terrain_patches
        .iter()
        .all(|p| p.provenance == Provenance::Procedural));
}

#[test]
fn runway_geometry_matches_verified_threshold_data() {
    let v = visual();
    let world = World::new();
    let origin = GeoOrigin {
        latitude_deg: v.reference.latitude_deg,
        longitude_deg: v.reference.longitude_deg,
        elevation_m: v.reference.elevation_m,
    };
    for visual_runway in &v.runways {
        let source = world
            .airport()
            .runway(&visual_runway.id)
            .expect("visual runway must exist in verified dataset");
        assert_eq!(visual_runway.width_m, source.width_m);
        assert_eq!(visual_runway.surface, source.surface);
        for (i, end) in source.ends().iter().enumerate() {
            let expected = geodetic_to_ned(
                end.threshold.latitude_deg,
                end.threshold.longitude_deg,
                end.elevation_m,
                &origin,
            );
            let actual = visual_runway.ends[i].threshold_ned;
            // Coordinates are stored to millimetre resolution.
            assert!((actual[0] - expected[0]).abs() <= 0.001 + f64::EPSILON);
            assert!((actual[1] - expected[1]).abs() <= 0.001 + f64::EPSILON);
            assert_eq!(visual_runway.centerline_ned[i], actual);
            assert_eq!(visual_runway.ends[i].id, end.id);
            assert_eq!(visual_runway.ends[i].heading_true_deg, end.heading_true_deg);
            assert_eq!(visual_runway.ends[i].elevation_m, end.elevation_m);
            assert_eq!(
                visual_runway.ends[i].displaced_threshold_m,
                end.displaced_threshold_m
            );
        }
    }
}

#[test]
fn markings_are_finite_well_formed_and_unique() {
    let v = visual();
    for m in v.markings() {
        assert!(!m.id.is_empty());
        assert!(m.width_m > 0.0);
        for line in &m.lines {
            assert!(line.len() >= 2);
            for p in line {
                assert!(p[0].is_finite() && p[1].is_finite());
            }
        }
        for area in &m.areas {
            assert!(area.len() >= 3);
            for p in area {
                assert!(p[0].is_finite() && p[1].is_finite());
            }
        }
    }
    // Runway designator labels are data; the renderer supplies glyph geometry.
    let designators: Vec<&str> = v
        .markings()
        .iter()
        .filter(|m| m.kind == MarkingKind::Designator)
        .filter_map(|m| m.label.as_deref())
        .collect();
    assert_eq!(
        designators,
        vec!["10L", "28R", "10R", "28L", "1L", "19R", "1R", "19L"]
    );
}

#[test]
fn light_positions_expand_deterministically() {
    let v = visual();
    let expected_count: usize =
        v.light_runs().iter().map(|r| r.count).sum::<usize>() + v.point_lights().len();
    let lights = v.light_positions();
    assert_eq!(lights.len(), expected_count);
    assert_eq!(lights, v.light_positions());
    for light in &lights {
        assert!(light.position_ned.iter().all(|x| x.is_finite()));
    }
    // First runway edge run starts at its declared start point (up positive).
    let run = &v.light_runs()[0];
    assert_eq!(
        lights[0].position_ned,
        [run.start_ned[0], run.start_ned[1], run.up_m]
    );
    assert!((lights[0].position_ned[2] - 0.05).abs() < 1e-12);
    // The two explicit point lights are appended last at their authored heights.
    let tail = &lights[lights.len() - 2..];
    assert_eq!(tail[0].position_ned, [1720.0, 540.0, 57.0]);
    assert_eq!(tail[1].position_ned, [1450.0, 450.0, 24.0]);
}

#[test]
fn terrain_patches_are_procedural_data_only() {
    let v = visual();
    assert!(v.terrain_patches().iter().any(|p| p.detail_level == 2));
    assert!(v.terrain_patches().iter().any(|p| p.detail_level == 1));
    for p in v.terrain_patches() {
        assert!(p.half_size_m > 0.0 && p.half_size_m.is_finite());
        assert!(p.mean_elevation_m.is_finite());
        assert!(p.center_ned.iter().all(|x| x.is_finite()));
        // The near grid lies on the published flat platform.
        if p.detail_level == 2 {
            assert!((p.mean_elevation_m - v.reference.elevation_m).abs() < 1e-9);
        }
    }
}

#[test]
fn parse_twice_is_identical_and_fingerprint_is_stable() {
    let a = visual();
    let b = AirportVisual::from_json(default_visual_json()).expect("parse");
    assert_eq!(a, b);
    assert_eq!(a.canonical_fingerprint(), b.canonical_fingerprint());
    // Pinned digest of the shipped v1 dataset; any silent data drift breaks
    // this test. Recompute deliberately by rerunning with --nocapture.
    assert_eq!(a.canonical_fingerprint(), "aee6c5b18721696e");
}

#[test]
fn malformed_documents_are_rejected() {
    let base = default_visual_json();
    assert!(AirportVisual::from_json("{}").is_err());
    assert!(AirportVisual::from_json("not json").is_err());
    assert!(AirportVisual::from_json(
        &base.replace("\"schema_version\": 1", "\"schema_version\": 2")
    )
    .is_err());
    // Unknown provenance label.
    assert!(AirportVisual::from_json(&base.replace(
        "\"provenance\": \"estimated\"",
        "\"provenance\": \"invented\""
    ))
    .is_err());
    // Non-finite coordinate.
    assert!(AirportVisual::from_json(&base.replace("[1700.0, 520.0]", "[1e999, 520.0]")).is_err());
    // Invalid building height and out-of-range terrain detail level.
    assert!(
        AirportVisual::from_json(&base.replace("\"height_m\": 22.0", "\"height_m\": -1.0"))
            .is_err()
    );
    assert!(
        AirportVisual::from_json(&base.replace("\"detail_level\": 2", "\"detail_level\": 9"))
            .is_err()
    );
}

#[test]
fn world_convenience_wrapper_matches_direct_parse() {
    let w = World::new();
    let from_world = w.default_visual().expect("wrapper");
    assert_eq!(from_world, visual());
}
