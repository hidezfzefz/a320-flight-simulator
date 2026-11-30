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

fn egll_visual() -> AirportVisual {
    AirportVisual::egll().expect("embedded EGLL visual dataset must validate")
}

#[test]
fn embedded_egll_visual_json_is_valid_and_complete() {
    let v = egll_visual();
    assert_eq!(v.id, "egll_visual_v1");
    assert_eq!(v.airport_icao, "EGLL");
    assert_eq!(v.source_dataset, "data/airports/egll.json");
    assert_eq!(v.reference.latitude_deg, 51.470748);
    assert_eq!(v.reference.longitude_deg, -0.459909);
    assert_eq!(v.reference.elevation_m, 25.2984);
    assert_eq!(v.runway_patches().len(), 2);
    assert_eq!(v.taxiway_patches().len(), 5);
    assert_eq!(v.apron_patches().len(), 2);
    assert_eq!(v.building_patches().len(), 6);
    assert_eq!(v.light_runs().len(), 23);
    assert_eq!(v.point_lights().len(), 2);
    assert_eq!(v.terrain_patches().len(), 20);
    assert_eq!(v.markings().len(), 25);
    assert!(v.licence.contains("Unlicense"));
    assert!(v.licence.contains("CC0-1.0"));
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
    for r in &v.runways {
        assert_eq!(r.provenance, Provenance::VerifiedSourceDerived);
        assert!(r.ends.iter().all(|e| e.provenance == Provenance::VerifiedSourceDerived));
        assert!(r.markings.iter().all(|m| m.provenance == Provenance::Procedural));
        for end in &r.ends {
            assert!(v.light_runs().iter().any(|l| {
                l.id.starts_with(&format!("{}-{}", r.id, end.id)) && l.kind == LightKind::Threshold
            }));
            assert!(v.light_runs().iter().any(|l| {
                l.id.starts_with(&format!("{}-{}", r.id, end.id)) && l.kind == LightKind::Approach
            }));
        }
    }
    assert!(v.taxiways.iter().all(|t| t.provenance == Provenance::Estimated));
    assert!(v.aprons.iter().all(|a| a.provenance == Provenance::Estimated));
    assert!(v.buildings.iter().all(|b| b.provenance == Provenance::Estimated));
    assert!(v.light_runs.iter().all(|l| l.provenance == Provenance::Procedural));
    assert!(v.point_lights.iter().all(|l| l.provenance == Provenance::Procedural));
    assert!(v.terrain_patches.iter().all(|p| p.provenance == Provenance::Procedural));
}

#[test]
fn egll_runway_geometry_matches_verified_threshold_data() {
    let v = egll_visual();
    let world = World::new();
    let egll = World::load_airport("EGLL").expect("EGLL base dataset");
    let origin = GeoOrigin {
        latitude_deg: v.reference.latitude_deg,
        longitude_deg: v.reference.longitude_deg,
        elevation_m: v.reference.elevation_m,
    };
    assert_eq!(world.airport().icao, "KSFO"); // loading another airport does not mutate the default
    for visual_runway in &v.runways {
        let source = egll.runway(&visual_runway.id).expect("visual runway exists in source");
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
            assert!((actual[0] - expected[0]).abs() <= 0.001 + f64::EPSILON);
            assert!((actual[1] - expected[1]).abs() <= 0.001 + f64::EPSILON);
            assert_eq!(visual_runway.centerline_ned[i], actual);
            assert_eq!(visual_runway.ends[i].id, end.id);
            assert_eq!(visual_runway.ends[i].heading_true_deg, end.heading_true_deg);
            assert_eq!(visual_runway.ends[i].elevation_m, end.elevation_m);
            assert_eq!(visual_runway.ends[i].displaced_threshold_m, end.displaced_threshold_m);
        }
    }
    // Every estimated taxiway centreline must be the exact conversion of the
    // base dataset's hand-authored points.
    for taxiway in &v.taxiways {
        let source = egll.taxiways.iter().find(|t| t.id == taxiway.id).expect("taxiway");
        for (actual, point) in taxiway.centerline_ned.iter().zip(source.centreline.iter()) {
            let expected = geodetic_to_ned(
                point.latitude_deg,
                point.longitude_deg,
                v.reference.elevation_m,
                &origin,
            );
            assert!((actual[0] - expected[0]).abs() <= 0.001 + f64::EPSILON);
            assert!((actual[1] - expected[1]).abs() <= 0.001 + f64::EPSILON);
        }
    }
}

#[test]
fn egll_marking_light_and_terrain_geometry_is_well_formed() {
    let v = egll_visual();
    for m in v.markings() {
        assert!(m.width_m > 0.0 && m.width_m.is_finite());
        assert!(m.lines.iter().all(|line| line.len() >= 2));
        assert!(m.areas.iter().all(|area| area.len() >= 3));
        assert!(m.lines.iter().flatten().chain(m.areas.iter().flatten())
            .all(|p| p[0].is_finite() && p[1].is_finite()));
    }
    let designators: Vec<&str> = v.markings().iter()
        .filter(|m| m.kind == MarkingKind::Designator)
        .filter_map(|m| m.label.as_deref())
        .collect();
    assert_eq!(designators, vec!["09L", "27R", "09R", "27L"]);
    let expected_lights: usize = v.light_runs().iter().map(|r| r.count).sum::<usize>()
        + v.point_lights().len();
    let lights = v.light_positions();
    assert_eq!(lights.len(), expected_lights);
    assert_eq!(lights, v.light_positions());
    assert!(lights.iter().all(|l| l.position_ned.iter().all(|x| x.is_finite())));
    for p in v.terrain_patches() {
        assert!(p.half_size_m > 0.0 && p.half_size_m.is_finite());
        assert!(p.mean_elevation_m.is_finite());
        if p.detail_level == 2 {
            assert!((p.mean_elevation_m - v.reference.elevation_m).abs() < 1e-9);
        }
    }
}

#[test]
fn egll_fingerprint_is_stable() {
    let a = egll_visual();
    let b = AirportVisual::from_json(egll_visual_json()).expect("parse");
    assert_eq!(a, b);
    assert_eq!(a.canonical_fingerprint(), b.canonical_fingerprint());
    // Pinned digest of the shipped EGLL v1 dataset; any silent data drift
    // breaks this test. Recompute deliberately by editing the constant.
    assert_eq!(a.canonical_fingerprint(), "8e072c05dbd43a75");
}

fn lfpg_visual() -> AirportVisual {
    AirportVisual::lfpg().expect("embedded LFPG visual dataset must validate")
}

#[test]
fn embedded_lfpg_visual_json_is_valid_and_complete() {
    let v = lfpg_visual();
    assert_eq!(v.id, "lfpg_visual_v1");
    assert_eq!(v.airport_icao, "LFPG");
    assert_eq!(v.source_dataset, "data/airports/lfpg.json");
    assert_eq!(v.reference.latitude_deg, 49.00896);
    assert_eq!(v.reference.longitude_deg, 2.554117);
    assert_eq!(v.reference.elevation_m, 119.4816);
    assert_eq!(v.runway_patches().len(), 4);
    assert_eq!(v.taxiway_patches().len(), 4);
    assert_eq!(v.apron_patches().len(), 2);
    assert_eq!(v.building_patches().len(), 6);
    assert_eq!(v.light_runs().len(), 38);
    assert_eq!(v.point_lights().len(), 2);
    assert_eq!(v.terrain_patches().len(), 20);
    assert_eq!(v.markings().len(), 44);
    assert!(v.licence.contains("Unlicense"));
    assert!(v.licence.contains("CC0-1.0"));
    let legend: Vec<&str> = v.provenance_legend().iter().map(|e| e.label.as_str()).collect();
    assert_eq!(legend, vec![
        "verified_source_derived", "estimated", "procedural", "placeholder"
    ]);
    for r in &v.runways {
        assert_eq!(r.provenance, Provenance::VerifiedSourceDerived);
        assert!(r.ends.iter().all(|e| e.provenance == Provenance::VerifiedSourceDerived));
        assert!(r.markings.iter().all(|m| m.provenance == Provenance::Procedural));
        for end in &r.ends {
            assert!(v.light_runs().iter().any(|l| {
                l.id.starts_with(&format!("{}-{}", r.id, end.id)) && l.kind == LightKind::Threshold
            }));
            assert!(v.light_runs().iter().any(|l| {
                l.id.starts_with(&format!("{}-{}", r.id, end.id)) && l.kind == LightKind::Approach
            }));
        }
    }
    assert!(v.taxiways.iter().all(|t| t.provenance == Provenance::Estimated));
    assert!(v.aprons.iter().all(|a| a.provenance == Provenance::Estimated));
    assert!(v.buildings.iter().all(|b| b.provenance == Provenance::Estimated));
    assert!(v.light_runs.iter().all(|l| l.provenance == Provenance::Procedural));
    assert!(v.point_lights.iter().all(|l| l.provenance == Provenance::Procedural));
    assert!(v.terrain_patches.iter().all(|p| p.provenance == Provenance::Procedural));
}

#[test]
fn lfpg_runway_and_taxiway_geometry_matches_verified_source() {
    let v = lfpg_visual();
    let source = World::load_airport("LFPG").expect("LFPG base dataset");
    let origin = GeoOrigin {
        latitude_deg: v.reference.latitude_deg,
        longitude_deg: v.reference.longitude_deg,
        elevation_m: v.reference.elevation_m,
    };
    for visual_runway in &v.runways {
        let r = source.runway(&visual_runway.id).expect("visual runway exists in source");
        assert_eq!(visual_runway.width_m, r.width_m);
        assert_eq!(visual_runway.surface, r.surface);
        for (i, end) in r.ends().iter().enumerate() {
            let expected = geodetic_to_ned(
                end.threshold.latitude_deg, end.threshold.longitude_deg,
                end.elevation_m, &origin,
            );
            let actual = visual_runway.ends[i].threshold_ned;
            assert!((actual[0] - expected[0]).abs() <= 0.001 + f64::EPSILON);
            assert!((actual[1] - expected[1]).abs() <= 0.001 + f64::EPSILON);
            assert_eq!(visual_runway.centerline_ned[i], actual);
            assert_eq!(visual_runway.ends[i].id, end.id);
            assert_eq!(visual_runway.ends[i].heading_true_deg, end.heading_true_deg);
            assert_eq!(visual_runway.ends[i].elevation_m, end.elevation_m);
            assert_eq!(visual_runway.ends[i].displaced_threshold_m, end.displaced_threshold_m);
        }
    }
    for taxiway in &v.taxiways {
        let twy = source.taxiways.iter().find(|t| t.id == taxiway.id).expect("taxiway");
        for (actual, point) in taxiway.centerline_ned.iter().zip(twy.centreline.iter()) {
            let expected = geodetic_to_ned(
                point.latitude_deg, point.longitude_deg, v.reference.elevation_m, &origin,
            );
            assert!((actual[0] - expected[0]).abs() <= 0.001 + f64::EPSILON);
            assert!((actual[1] - expected[1]).abs() <= 0.001 + f64::EPSILON);
        }
    }
}

#[test]
fn lfpg_marking_light_and_terrain_geometry_is_well_formed() {
    let v = lfpg_visual();
    for m in v.markings() {
        assert!(m.width_m > 0.0 && m.width_m.is_finite());
        assert!(m.lines.iter().all(|line| line.len() >= 2));
        assert!(m.areas.iter().all(|area| area.len() >= 3));
        assert!(m.lines.iter().flatten().chain(m.areas.iter().flatten())
            .all(|p| p[0].is_finite() && p[1].is_finite()));
    }
    let designators: Vec<&str> = v.markings().iter()
        .filter(|m| m.kind == MarkingKind::Designator)
        .filter_map(|m| m.label.as_deref())
        .collect();
    assert_eq!(designators,
        vec!["08L", "26R", "08R", "26L", "09L", "27R", "09R", "27L"]);
    let expected_lights: usize = v.light_runs().iter().map(|r| r.count).sum::<usize>()
        + v.point_lights().len();
    let lights = v.light_positions();
    assert_eq!(lights.len(), expected_lights);
    assert_eq!(lights, v.light_positions());
    assert!(lights.iter().all(|l| l.position_ned.iter().all(|x| x.is_finite())));
    for p in v.terrain_patches() {
        assert!(p.half_size_m > 0.0 && p.half_size_m.is_finite());
        assert!(p.mean_elevation_m.is_finite());
        assert!(p.center_ned.iter().all(|x| x.is_finite()));
        if p.detail_level == 2 {
            assert!((p.mean_elevation_m - v.reference.elevation_m).abs() < 1e-9);
        }
    }
}

#[test]
fn lfpg_fingerprint_is_stable() {
    let a = lfpg_visual();
    let b = AirportVisual::from_json(lfpg_visual_json()).expect("parse");
    assert_eq!(a, b);
    assert_eq!(a.canonical_fingerprint(), b.canonical_fingerprint());
    // Pinned digest of the shipped LFPG v1 dataset; any silent data drift
    // breaks this test. Recompute deliberately by editing the constant.
    assert_eq!(a.canonical_fingerprint(), "895ed11f0a7b8465");
}

fn ksea_visual() -> AirportVisual {
    AirportVisual::ksea().expect("embedded KSEA visual dataset must validate")
}

#[test]
fn embedded_ksea_visual_json_is_valid_and_complete() {
    let v = ksea_visual();
    assert_eq!(v.id, "ksea_visual_v1");
    assert_eq!(v.airport_icao, "KSEA");
    assert_eq!(v.source_dataset, "data/airports/extra/ksea.json");
    assert_eq!(v.reference.latitude_deg, 47.447943);
    assert_eq!(v.reference.longitude_deg, -122.310276);
    assert_eq!(v.reference.elevation_m, 131.9784);
    assert_eq!(v.runway_patches().len(), 3);
    assert_eq!(v.taxiway_patches().len(), 4);
    assert_eq!(v.apron_patches().len(), 2);
    assert_eq!(v.building_patches().len(), 6);
    assert_eq!(v.light_runs().len(), 28);
    assert_eq!(v.point_lights().len(), 2);
    assert_eq!(v.terrain_patches().len(), 20);
    assert_eq!(v.markings().len(), 34);
    assert!(v.licence.contains("Unlicense"));
    assert!(v.licence.contains("CC0-1.0"));
    let legend: Vec<&str> = v.provenance_legend().iter().map(|e| e.label.as_str()).collect();
    assert_eq!(legend, vec![
        "verified_source_derived", "estimated", "procedural", "placeholder"
    ]);
    for r in &v.runways {
        assert_eq!(r.provenance, Provenance::VerifiedSourceDerived);
        assert_eq!(r.surface.code(), "PEM"); // published OurAirports surface code
        assert!(r.ends.iter().all(|e| e.provenance == Provenance::VerifiedSourceDerived));
        assert!(r.markings.iter().all(|m| m.provenance == Provenance::Procedural));
        for end in &r.ends {
            assert!(v.light_runs().iter().any(|l| {
                l.id.starts_with(&format!("{}-{}", r.id, end.id)) && l.kind == LightKind::Threshold
            }));
            assert!(v.light_runs().iter().any(|l| {
                l.id.starts_with(&format!("{}-{}", r.id, end.id)) && l.kind == LightKind::Approach
            }));
        }
    }
    assert!(v.taxiways.iter().all(|t| t.provenance == Provenance::Estimated));
    assert!(v.aprons.iter().all(|a| a.provenance == Provenance::Estimated));
    assert!(v.buildings.iter().all(|b| b.provenance == Provenance::Estimated));
    assert!(v.light_runs.iter().all(|l| l.provenance == Provenance::Procedural));
    assert!(v.point_lights.iter().all(|l| l.provenance == Provenance::Procedural));
    assert!(v.terrain_patches.iter().all(|p| p.provenance == Provenance::Procedural));
}

#[test]
fn ksea_runway_and_taxiway_geometry_matches_verified_source() {
    let v = ksea_visual();
    let source = World::load_airport("KSEA").expect("KSEA base dataset");
    let origin = GeoOrigin {
        latitude_deg: v.reference.latitude_deg,
        longitude_deg: v.reference.longitude_deg,
        elevation_m: v.reference.elevation_m,
    };
    for visual_runway in &v.runways {
        let r = source.runway(&visual_runway.id).expect("visual runway exists in source");
        assert_eq!(visual_runway.width_m, r.width_m);
        assert_eq!(visual_runway.surface, r.surface);
        for (i, end) in r.ends().iter().enumerate() {
            let expected = geodetic_to_ned(
                end.threshold.latitude_deg, end.threshold.longitude_deg,
                end.elevation_m, &origin,
            );
            let actual = visual_runway.ends[i].threshold_ned;
            assert!((actual[0] - expected[0]).abs() <= 0.001 + f64::EPSILON);
            assert!((actual[1] - expected[1]).abs() <= 0.001 + f64::EPSILON);
            assert_eq!(visual_runway.centerline_ned[i], actual);
            assert_eq!(visual_runway.ends[i].id, end.id);
            assert_eq!(visual_runway.ends[i].heading_true_deg, end.heading_true_deg);
            assert_eq!(visual_runway.ends[i].elevation_m, end.elevation_m);
            assert_eq!(visual_runway.ends[i].displaced_threshold_m, end.displaced_threshold_m);
        }
    }
    for taxiway in &v.taxiways {
        let twy = source.taxiways.iter().find(|t| t.id == taxiway.id).expect("taxiway");
        for (actual, point) in taxiway.centerline_ned.iter().zip(twy.centreline.iter()) {
            let expected = geodetic_to_ned(
                point.latitude_deg, point.longitude_deg, v.reference.elevation_m, &origin,
            );
            assert!((actual[0] - expected[0]).abs() <= 0.001 + f64::EPSILON);
            assert!((actual[1] - expected[1]).abs() <= 0.001 + f64::EPSILON);
        }
    }
}

#[test]
fn ksea_marking_light_and_terrain_geometry_is_well_formed() {
    let v = ksea_visual();
    for m in v.markings() {
        assert!(m.width_m > 0.0 && m.width_m.is_finite());
        assert!(m.lines.iter().all(|line| line.len() >= 2));
        assert!(m.areas.iter().all(|area| area.len() >= 3));
        assert!(m.lines.iter().flatten().chain(m.areas.iter().flatten())
            .all(|p| p[0].is_finite() && p[1].is_finite()));
    }
    let designators: Vec<&str> = v.markings().iter()
        .filter(|m| m.kind == MarkingKind::Designator)
        .filter_map(|m| m.label.as_deref())
        .collect();
    assert_eq!(designators, vec!["16C", "34C", "16L", "34R", "16R", "34L"]);
    let expected_lights: usize = v.light_runs().iter().map(|r| r.count).sum::<usize>()
        + v.point_lights().len();
    let lights = v.light_positions();
    assert_eq!(lights.len(), expected_lights);
    assert_eq!(lights, v.light_positions());
    assert!(lights.iter().all(|l| l.position_ned.iter().all(|x| x.is_finite())));
    for p in v.terrain_patches() {
        assert!(p.half_size_m > 0.0 && p.half_size_m.is_finite());
        assert!(p.mean_elevation_m.is_finite());
        assert!(p.center_ned.iter().all(|x| x.is_finite()));
        if p.detail_level == 2 {
            assert!((p.mean_elevation_m - v.reference.elevation_m).abs() < 1e-9);
        }
    }
}

#[test]
fn ksea_fingerprint_is_stable() {
    let a = ksea_visual();
    let b = AirportVisual::from_json(ksea_visual_json()).expect("parse");
    assert_eq!(a, b);
    assert_eq!(a.canonical_fingerprint(), b.canonical_fingerprint());
    // Pinned digest of the shipped KSEA v1 dataset; any silent data drift
    // breaks this test. Recompute deliberately by editing the constant.
    assert_eq!(a.canonical_fingerprint(), "2ca15786b4a4a084");
}

#[test]
fn visual_loader_resolves_four_airports_and_rejects_unknowns() {
    assert_eq!(AirportVisual::for_icao("ksfo").unwrap(), visual());
    assert_eq!(AirportVisual::for_icao("EGLL").unwrap(), egll_visual());
    assert_eq!(AirportVisual::for_icao("lfpg").unwrap(), lfpg_visual());
    assert_eq!(AirportVisual::for_icao("ksea").unwrap(), ksea_visual());
    assert!(visual_json_for_icao("ZZZZ").is_err());
    assert!(visual_json_for_icao("").is_err());
    let mut w = World::new();
    assert!(w.set_airport("EGLL").is_ok());
    assert_eq!(w.visual().unwrap().airport_icao, "EGLL");
    assert!(w.set_airport("LFPG").is_ok());
    assert_eq!(w.visual().unwrap().airport_icao, "LFPG");
    assert!(w.set_airport("KSEA").is_ok());
    assert_eq!(w.visual().unwrap().airport_icao, "KSEA");
}

#[test]
fn visual_terrain_lod_bands_are_deterministic() {
    let v = egll_visual();
    assert!(v.visible_terrain_patches(&[0.0, 0.0], 0.0).is_empty());
    let near = v.visible_terrain_patches(&[0.0, 0.0], 1000.0);
    assert!(!near.is_empty());
    assert!(near.iter().all(|p| p.detail_level == 2));
    let far = v.visible_terrain_patches(&[0.0, 0.0], 20_000.0);
    assert!(far.len() > near.len());
    assert!(far.iter().any(|p| p.detail_level == 1));
    assert_eq!(near, v.visible_terrain_patches(&[0.0, 0.0], 1000.0));
}
