//! Sun, ambient and shadow descriptors derived from read-only state.
//!
//! The sun direction comes from a **time-of-day + latitude + day-of-year**
//! approximation (declination = -23.44° cos(2π(day+10)/365), solar noon at
//! 12:00). It deliberately has no equation of time, refraction, season
//! calendar or site longitude; it is a *visual cue*, not an ephemeris.
//! Weather (`state.weather`) attenuates intensity and tints the sky.
//!
//! **Implementation status:** this module produces descriptors only; the
//! wgpu backend consumes them to render one directional shadow map
//! (`backend::shadow`, `Depth32Float`, comparison sampling) in `gpu` builds.
//! A headless consumer can ignore the descriptor without losing determinism;
//! see `ShadowMapDescriptor` and `scene/README.md`.

use sim_types::state::AircraftState;

use std::f64::consts::PI;

/// A directional light. `direction` is a unit vector **from the surface
/// toward the light** in scene coordinates `[east, north, up]`.
#[derive(Clone, Debug, PartialEq)]
pub struct DirectionalLight {
    pub name: String,
    pub direction: [f32; 3],
    pub color: [f32; 3],
    pub intensity: f32,
}

/// Generic two-tone ambient (hemisphere) approximation.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct AmbientLight {
    pub sky_color: [f32; 3],
    pub ground_color: [f32; 3],
    pub intensity: f32,
}

/// Shadow-map parameters a backend can consume. **Descriptor only.**
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ShadowMapDescriptor {
    /// Intended to be enabled; the actual pass is NOT implemented here.
    pub enabled: bool,
    pub resolution_px: u32,
    /// Half extents of the light's orthographic volume (metres).
    pub ortho_half_extent_m: [f32; 3],
    pub depth_bias: f32,
    pub normal_bias: f32,
    pub cascade_count: u8,
    /// The volume should be recentred on the camera each frame.
    pub follow_camera: bool,
}

impl Default for ShadowMapDescriptor {
    fn default() -> Self {
        Self {
            enabled: true,
            resolution_px: 2048,
            ortho_half_extent_m: [700.0, 700.0, 400.0],
            depth_bias: 0.0005,
            normal_bias: 0.02,
            cascade_count: 1,
            follow_camera: true,
        }
    }
}

/// Complete lighting snapshot for one frame.
#[derive(Clone, Debug, PartialEq)]
pub struct Lighting {
    pub sun: DirectionalLight,
    pub ambient: AmbientLight,
    pub shadow: ShadowMapDescriptor,
    pub sky_zenith: [f32; 3],
    pub sky_horizon: [f32; 3],
    /// Geometric sun elevation in degrees (negative = below horizon).
    pub sun_elevation_deg: f32,
    /// Smooth daylight factor in `[0, 1]`; 0 at night, 1 in full day.
    pub daylight: f32,
    pub time_of_day_s: f64,
    pub latitude_deg: f64,
}

/// Solar unit vector in scene coordinates `[east, north, up]`.
///
/// `time_of_day_s` is seconds since local solar midnight (wrapped into a day),
/// `latitude_deg` is the site latitude and `day_of_year` is 1..=365.
pub fn sun_direction(time_of_day_s: f64, latitude_deg: f64, day_of_year: u16) -> [f64; 3] {
    let tod = if time_of_day_s.is_finite() { time_of_day_s.rem_euclid(86_400.0) } else { 43_200.0 };
    let lat = if latitude_deg.is_finite() { latitude_deg.clamp(-89.0, 89.0) } else { 37.619806 };
    let day = day_of_year.clamp(1, 365) as f64;
    let declination = -23.44_f64.to_radians() * (2.0 * PI * (day + 10.0) / 365.0).cos();
    let hour_angle = (tod / 3600.0 - 12.0) * 15.0_f64.to_radians();
    let (sl, cl) = (lat.to_radians().sin(), lat.to_radians().cos());
    let (sd, cd) = (declination.sin(), declination.cos());
    let (sh, ch) = (hour_angle.sin(), hour_angle.cos());
    let up = sl * sd + cl * cd * ch;
    let north = cl * sd - sl * cd * ch;
    let east = -cd * sh;
    let len = (east * east + north * north + up * up).sqrt();
    if len < 1e-9 { [0.0, 0.0, 1.0] } else { [east / len, north / len, up / len] }
}

fn lerp3(a: [f32; 3], b: [f32; 3], t: f32) -> [f32; 3] {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]
}

fn smoothstep(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Emissive multiplier for aerodrome lights (0.06 by day, 1.0 at night).
///
/// Pure function of the same `daylight` factor used for the sun, which is
/// derived from `time_of_day_s` (explicit weather clock or read-only `state.t`),
/// latitude and day-of-year. Weather's visibility/precipitation attenuation is
/// already reflected in the ambient sky colour, changing perceived contrast.
pub fn aerodrome_light_intensity(lighting: &Lighting) -> f32 {
    0.06 + 0.94 * (1.0 - lighting.daylight.clamp(0.0, 1.0))
}

/// Build the descriptor set from a read-only frame snapshot.
///
/// `time_of_day_s`: seconds since local midnight. Callers with a weather clock
/// should pass it explicitly (e.g. `Weather::time_of_day_s()`); when `None`,
/// the read-only `state.t` is interpreted modulo 24 h as a documented fallback
/// because `AircraftState` has no time-of-day field (frozen API).
/// `latitude_deg`: site latitude; `None` falls back to `state.nav.latitude_deg`
/// when non-zero, then to KSFO (37.619806°).
pub fn lighting_from_state(
    state: &AircraftState,
    time_of_day_s: Option<f64>,
    latitude_deg: Option<f64>,
    day_of_year: u16,
) -> Lighting {
    let tod = time_of_day_s.unwrap_or(state.t);
    let latitude = latitude_deg.unwrap_or_else(|| {
        if state.nav.latitude_deg.abs() > 1e-9 { state.nav.latitude_deg } else { 37.619806 }
    });
    let dir = sun_direction(tod, latitude, day_of_year);
    let daylight = smoothstep((dir[2] as f32 + 0.10) / 0.30);

    // Visibility / precipitation / low cloud attenuate the direct beam.
    let w = &state.weather;
    let visibility = if w.visibility_m.is_finite() && w.visibility_m > 0.0 { w.visibility_m } else { 10_000.0 };
    let vis_factor = (visibility / 10_000.0).clamp(0.12, 1.0) as f32;
    let precip = if w.precipitation_mm_h.is_finite() { w.precipitation_mm_h.clamp(0.0, 25.0) / 25.0 } else { 0.0 } as f32;
    let cloud = if w.cloud_base_m.is_finite() { (1.0 - w.cloud_base_m / 3000.0).clamp(0.0, 1.0) } else { 0.0 } as f32;
    let attenuation = vis_factor * (1.0 - 0.5 * precip) * (1.0 - 0.2 * cloud);

    let warm = [1.0_f32, 0.48, 0.28];
    let noon = [1.0_f32, 0.96, 0.90];
    let sun = DirectionalLight {
        name: "sun".to_owned(),
        direction: [dir[0] as f32, dir[1] as f32, dir[2] as f32],
        color: lerp3(warm, noon, daylight),
        intensity: (2.8 * daylight * attenuation).max(0.0),
    };
    let ambient = AmbientLight {
        sky_color: lerp3([0.04, 0.06, 0.12], [0.52, 0.68, 0.92], daylight),
        ground_color: lerp3([0.03, 0.03, 0.05], [0.33, 0.31, 0.27], daylight),
        intensity: (0.15 + 0.85 * daylight) * attenuation,
    };
    Lighting {
        sun,
        ambient,
        shadow: ShadowMapDescriptor::default(),
        sky_zenith: lerp3([0.015, 0.025, 0.07], [0.20, 0.42, 0.78], daylight),
        sky_horizon: lerp3([0.05, 0.06, 0.10], [0.66, 0.78, 0.92], daylight),
        sun_elevation_deg: (dir[2].asin() * 180.0 / PI) as f32,
        daylight,
        time_of_day_s: tod,
        latitude_deg: latitude,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sun_directions_at_equinox_are_cardinal() {
        let noon = sun_direction(43_200.0, 0.0, 80); // ~equinox
        assert!((noon[2] - 1.0).abs() < 0.02, "{noon:?}");
        let sunrise = sun_direction(21_600.0, 37.619806, 80);
        assert!(sunrise[0] > 0.95, "sun should rise in the east: {sunrise:?}");
        assert!(sunrise[2].abs() < 0.05, "{sunrise:?}");
        let sunset = sun_direction(64_800.0, 37.619806, 80);
        assert!(sunset[0] < -0.95, "sun should set in the west: {sunset:?}");
        let midnight = sun_direction(0.0, 37.619806, 80);
        assert!(midnight[2] < 0.0, "sun below horizon at midnight: {midnight:?}");
    }

    #[test]
    fn directions_are_finite_and_unit_length() {
        for day in [1, 80, 172, 355] {
            for hour in 0..24 {
                let d = sun_direction(hour as f64 * 3600.0, 37.619806, day);
                assert!(d.iter().all(|x| x.is_finite()));
                let len2: f64 = d.iter().map(|x| x * x).sum();
                assert!((len2 - 1.0).abs() < 1e-12, "{d:?}");
            }
        }
        let d = sun_direction(f64::NAN, f64::NAN, 9999);
        assert!(d.iter().all(|x| x.is_finite()));
    }

    #[test]
    fn weather_attenuates_and_night_is_dark() {
        let mut s = AircraftState::default();
        s.nav.latitude_deg = 37.619806;
        s.weather.visibility_m = 10_000.0;
        let day = lighting_from_state(&s, Some(43_200.0), None, 172);
        assert!(day.daylight > 0.99);
        assert!(day.sun.intensity > 2.0);
        let night = lighting_from_state(&s, Some(0.0), None, 172);
        assert_eq!(night.sun.intensity, 0.0);
        assert!(night.daylight == 0.0);
        s.weather.visibility_m = 500.0;
        let fog = lighting_from_state(&s, Some(43_200.0), None, 172);
        assert!(fog.sun.intensity < day.sun.intensity);
        assert_eq!(fog, lighting_from_state(&s, Some(43_200.0), None, 172));
    }

    #[test]
    fn aerodrome_lights_brighten_as_daylight_fades() {
        let mut s = AircraftState::default();
        s.nav.latitude_deg = 37.619806;
        let day = lighting_from_state(&s, Some(43_200.0), None, 172);
        let dusk = lighting_from_state(&s, Some(68_400.0), None, 172); // 19:00 local solar
        let night = lighting_from_state(&s, Some(0.0), None, 172);
        let day_gain = aerodrome_light_intensity(&day);
        let dusk_gain = aerodrome_light_intensity(&dusk);
        let night_gain = aerodrome_light_intensity(&night);
        assert!((day_gain - 0.06).abs() < 1e-6, "{day_gain}");
        assert!(dusk_gain > day_gain && night_gain > dusk_gain, "{day_gain} {dusk_gain} {night_gain}");
        assert!((night_gain - 1.0).abs() < 1e-6, "{night_gain}");
        // Same function of the read-only snapshot: deterministic.
        assert_eq!(aerodrome_light_intensity(&night), aerodrome_light_intensity(&night));
    }

    #[test]
    fn shadow_descriptor_is_honestly_labelled() {
        let shadow = ShadowMapDescriptor::default();
        assert!(shadow.enabled); // consumed by backend::shadow in gpu builds
        assert!(shadow.cascade_count >= 1);
        assert!(shadow.resolution_px > 0);
        assert!(shadow.depth_bias.is_finite() && shadow.normal_bias.is_finite());
    }
}
