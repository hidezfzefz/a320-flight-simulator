//! Emissive-part classification and per-frame ambient adjustment (`gpu`).
//!
//! A2 authors navigation/airport lights as `DrawLayer::Emissive` parts with
//! `Material::glow` colours and `LightData` intensities. A1 renders them with
//! additive blending so they read as self-luminous rather than opaque paint.
//! The remaining lit parts are adjusted each frame by the ratio of A2's
//! current `Lighting` ambient term to the ambient baked into the scene at
//! construction time — a cheap, honest time-of-day cue.
//!
//! Both helpers are pure and testable without a device. Nothing here mutates
//! simulation state or A2's scene.

use crate::scene::lighting::Lighting;
use crate::scene::{DrawLayer, Material, MAT_ADDITIVE};

/// Lower/upper bounds for the ambient correction, so a bad descriptor cannot
/// erase the scene or blow out to white.
pub const AMBIENT_SCALE_MIN: f32 = 0.15;
pub const AMBIENT_SCALE_MAX: f32 = 2.0;
/// Tiny floor keeps the ratio finite at deep night.
const AMBIENT_EPS: f32 = 0.02;

/// True for A2 materials the backend must draw additively.
pub fn is_emissive(material: &Material) -> bool {
    material.layer == DrawLayer::Emissive || material.flags & MAT_ADDITIVE != 0
}

/// Self-luminous RGB contribution of an A2 material (base tint + emissive
/// term). `Material::glow` already multiplies its colour by the dataset
/// intensity; no extra brightness is invented here.
pub fn emissive_tint(material: &Material) -> [f32; 3] {
    let mut out = [0.0_f32; 3];
    for i in 0..3 {
        let v = material.base_color[i] + material.emissive[i];
        out[i] = if v.is_finite() { v.max(0.0) } else { 0.0 };
    }
    out
}

/// Per-channel correction from the lighting baked into a scene to the current
/// frame's lighting. `1.0` means "no change"; night returns a darkening scale
/// while emissive parts (handled separately) keep their full brightness.
pub fn ambient_scale(baked: &Lighting, current: &Lighting) -> [f32; 3] {
    let mut out = [1.0_f32; 3];
    for i in 0..3 {
        let b = baked.ambient.intensity * baked.ambient.sky_color[i] + AMBIENT_EPS;
        let c = current.ambient.intensity * current.ambient.sky_color[i] + AMBIENT_EPS;
        if b.is_finite() && c.is_finite() && b.abs() > 1e-9 {
            out[i] = (c / b).clamp(AMBIENT_SCALE_MIN, AMBIENT_SCALE_MAX);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::lighting::lighting_from_state;
    use sim_types::state::AircraftState;

    fn lighting_at(seconds: f64) -> Lighting {
        lighting_from_state(&AircraftState::default(), Some(seconds), Some(37.619806), 172)
    }

    #[test]
    fn emissive_classification_uses_a2_layer_and_flags() {
        let glow = crate::scene::materials::nav_red();
        assert!(is_emissive(&glow));
        let tint = emissive_tint(&glow);
        assert!(tint.iter().all(|v| v.is_finite() && *v >= 0.0));
        assert!(tint[0] > tint[1], "nav red should be red-dominant: {tint:?}");

        let opaque = crate::scene::materials::fuselage();
        assert!(!is_emissive(&opaque));
        // `emissive_tint` is base tint + emissive by definition; an opaque
        // material has a zero emissive term but a non-zero base tint. The
        // backend only calls this helper for emissive parts.
        assert_eq!(&emissive_tint(&opaque)[..], &opaque.base_color[..3]);
    }

    #[test]
    fn ambient_scale_is_identity_at_same_time_and_darkens_at_night() {
        let noon = lighting_at(43_200.0);
        let midnight = lighting_at(0.0);
        assert_eq!(ambient_scale(&noon, &noon), [1.0, 1.0, 1.0]);
        let night = ambient_scale(&noon, &midnight);
        assert!(night.iter().all(|v| *v >= AMBIENT_SCALE_MIN && *v <= AMBIENT_SCALE_MAX));
        assert!(night.iter().all(|v| *v < 1.0), "night must darken lit parts: {night:?}");
        let day = ambient_scale(&midnight, &noon);
        assert!(day.iter().all(|v| *v > 1.0), "day must brighten a night-baked scene: {day:?}");
        assert!(night.iter().chain(day.iter()).all(|v| v.is_finite()));
    }

    #[test]
    fn opaque_and_transparent_materials_stay_non_emissive() {
        use crate::scene::{materials, DrawLayer, Material};
        use crate::scene::MAT_UNLIT;

        let emissive_layer = Material {
            name: "emissive-no-flags".to_owned(),
            base_color: [0.4, 0.5, 0.6, 1.0],
            metallic: 0.0,
            roughness: 1.0,
            emissive: [0.1, 0.2, 0.3],
            flags: 0,
            layer: DrawLayer::Emissive,
            texture: None,
        };
        assert!(is_emissive(&emissive_layer), "layer alone marks a part emissive");

        let opaque_additive = Material {
            layer: DrawLayer::Opaque,
            flags: MAT_ADDITIVE,
            ..emissive_layer.clone()
        };
        assert!(is_emissive(&opaque_additive), "additive blending is emissive");

        let transparent = Material {
            layer: DrawLayer::Transparent,
            flags: MAT_UNLIT,
            ..emissive_layer
        };
        assert!(!is_emissive(&transparent));

        for material in [
            materials::fuselage(), materials::runway(), materials::asphalt(),
            materials::taxiway(), materials::concrete(), materials::terrain(),
            materials::building(), materials::paint_white(), materials::sky(),
        ] {
            assert!(!is_emissive(&material), "{} must stay opaque/non-emissive", material.name);
            // No glow term is invented for opaque materials: the tint helper
            // only adds the (zero) emissive term to the base tint.
            assert_eq!(&emissive_tint(&material)[..], &material.base_color[..3],
                "{}: unexpected glow", material.name);
        }
    }

    #[test]
    fn emissive_tint_sanitises_non_finite_and_negative_channels() {
        let mut material = crate::scene::materials::nav_red();
        material.base_color = [f32::NAN, -0.5, 0.25, 1.0];
        material.emissive = [1.0, 2.0, -2.0];
        let tint = emissive_tint(&material);
        assert_eq!(tint, [0.0, 1.5, 0.0], "NaN/negative channels must clamp");

        material.emissive = [f32::INFINITY, f32::NEG_INFINITY, f32::NAN];
        material.base_color = [0.6, 0.6, 0.6, 1.0];
        let tint = emissive_tint(&material);
        assert!(tint.iter().all(|v| v.is_finite() && *v >= 0.0), "{tint:?}");
        assert_eq!(tint, [0.0; 3]);

        // Deterministic for identical (even degenerate) input.
        assert_eq!(tint, emissive_tint(&material));
    }

    #[test]
    fn ambient_scale_stays_finite_and_bounded_for_degenerate_lighting() {
        let good = lighting_at(43_200.0);
        let mut bad = Vec::new();
        for (intensity, sky_color) in [
            (f32::NAN, [f32::NAN; 3]),
            (f32::INFINITY, [f32::INFINITY; 3]),
            (f32::NEG_INFINITY, [f32::NEG_INFINITY; 3]),
            (-5.0, [-10.0; 3]),
            (0.0, [0.0; 3]),
        ] {
            let mut l = good.clone();
            l.ambient.intensity = intensity;
            l.ambient.sky_color = sky_color;
            bad.push(l);
        }

        for baked in &bad {
            for current in &bad {
                let scale = ambient_scale(baked, current);
                assert!(scale.iter().all(|v| v.is_finite()), "{scale:?}");
                assert!(scale.iter().all(|v| *v >= AMBIENT_SCALE_MIN && *v <= AMBIENT_SCALE_MAX),
                    "{scale:?}");
                assert_eq!(scale, ambient_scale(baked, current), "deterministic");
            }
            for (baked_arg, current_arg) in [(baked, &good), (&good, baked)] {
                let scale = ambient_scale(baked_arg, current_arg);
                assert!(scale.iter().all(|v| v.is_finite() && *v >= AMBIENT_SCALE_MIN && *v <= AMBIENT_SCALE_MAX),
                    "{scale:?}");
            }
        }

        // Real day/night snapshots are already exercised, but assert the
        // documented bounds explicitly in both directions.
        let noon = lighting_at(43_200.0);
        let midnight = lighting_at(0.0);
        for scale in [ambient_scale(&noon, &midnight), ambient_scale(&midnight, &noon)] {
            assert!(scale.iter().all(|v| v.is_finite() && *v >= AMBIENT_SCALE_MIN && *v <= AMBIENT_SCALE_MAX),
                "{scale:?}");
        }
    }

    #[test]
    fn degenerate_lighting_never_produces_nan() {
        let mut broken = lighting_at(43_200.0);
        broken.ambient.intensity = f32::NAN;
        broken.ambient.sky_color = [f32::NAN; 3];
        let good = lighting_at(0.0);
        assert_eq!(ambient_scale(&good, &broken), [1.0, 1.0, 1.0]);
        assert_eq!(ambient_scale(&broken, &good), [1.0, 1.0, 1.0]);
    }
}
