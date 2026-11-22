//! Local NED tangent-plane <-> WGS84 geodetic conversion.
//!
//! The simulation's physics state uses a North-East-Down (NED) frame whose
//! origin is a fixed ground reference — normally a runway threshold. This
//! module converts between that frame and geodetic lat/lon/height.
//!
//! Method: the reference origin is converted to ECEF once; its local N/E/D
//! unit vectors form an orthonormal basis. Offsets are applied in ECEF and
//! the result is converted back with the WGS84 ellipsoid. This is exact
//! geometry, but a *single* tangent plane is only a good approximation of
//! the Earth's surface close to the origin: keep positions within a few tens
//! of kilometres of the origin (airport/manoeuvring area). Heights produced
//! here are ellipsoidal heights, not MSL altitudes.

use sim_types::units::DEG_TO_RAD;
use sim_types::SimError;

use crate::geo::{ecef_to_wgs84, wgs84_to_ecef};

/// Geodetic reference origin (runway threshold) for the local NED frame.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct GeoOrigin {
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    /// Height of the origin above the WGS84 ellipsoid (metres).
    pub altitude_m: f64,
}

impl GeoOrigin {
    /// Construct and validate a geodetic origin.
    pub fn new(latitude_deg: f64, longitude_deg: f64, altitude_m: f64) -> Result<Self, SimError> {
        if !latitude_deg.is_finite() || !(-90.0..=90.0).contains(&latitude_deg) {
            return Err(SimError::InvalidConfiguration(format!(
                "origin latitude out of range: {}",
                latitude_deg
            )));
        }
        if !longitude_deg.is_finite() || !(-180.0..=180.0).contains(&longitude_deg) {
            return Err(SimError::InvalidConfiguration(format!(
                "origin longitude out of range: {}",
                longitude_deg
            )));
        }
        if !altitude_m.is_finite() {
            return Err(SimError::InvalidConfiguration(
                "origin altitude must be finite".to_string(),
            ));
        }
        Ok(Self {
            latitude_deg,
            longitude_deg,
            altitude_m,
        })
    }

    /// Precompute the ECEF origin and basis vectors for repeated conversions.
    pub fn to_frame(self) -> Result<LocalFrame, SimError> {
        LocalFrame::new(self)
    }
}

/// Precomputed local NED tangent frame at a geodetic origin.
#[derive(Copy, Clone, Debug)]
pub struct LocalFrame {
    origin: GeoOrigin,
    origin_ecef_m: [f64; 3],
    north_ecef: [f64; 3],
    east_ecef: [f64; 3],
    down_ecef: [f64; 3],
}

impl LocalFrame {
    /// Build a local frame for `origin`, validating it.
    pub fn new(origin: GeoOrigin) -> Result<Self, SimError> {
        GeoOrigin::new(origin.latitude_deg, origin.longitude_deg, origin.altitude_m)?;
        let phi = origin.latitude_deg * DEG_TO_RAD;
        let lambda = origin.longitude_deg * DEG_TO_RAD;
        let (sin_p, cos_p) = (phi.sin(), phi.cos());
        let (sin_l, cos_l) = (lambda.sin(), lambda.cos());

        // Local north, east and down expressed in ECEF axes.
        let north_ecef = [-sin_p * cos_l, -sin_p * sin_l, cos_p];
        let east_ecef = [-sin_l, cos_l, 0.0];
        let down_ecef = [-cos_p * cos_l, -cos_p * sin_l, -sin_p];
        let origin_ecef_m =
            wgs84_to_ecef(origin.latitude_deg, origin.longitude_deg, origin.altitude_m);

        Ok(Self {
            origin,
            origin_ecef_m,
            north_ecef,
            east_ecef,
            down_ecef,
        })
    }

    /// Convenience constructor directly from origin coordinates.
    pub fn from_origin(
        latitude_deg: f64,
        longitude_deg: f64,
        altitude_m: f64,
    ) -> Result<Self, SimError> {
        Self::new(GeoOrigin::new(latitude_deg, longitude_deg, altitude_m)?)
    }

    /// The reference origin of this frame.
    #[inline]
    pub fn origin(&self) -> &GeoOrigin {
        &self.origin
    }

    /// Convert NED offsets from the origin (metres, down positive) into
    /// `(latitude_deg, longitude_deg, ellipsoidal_height_m)`.
    pub fn to_geodetic(&self, north_m: f64, east_m: f64, down_m: f64) -> (f64, f64, f64) {
        let mut x = self.origin_ecef_m[0];
        let mut y = self.origin_ecef_m[1];
        let mut z = self.origin_ecef_m[2];
        for i in 0..3 {
            let offset = north_m * self.north_ecef[i]
                + east_m * self.east_ecef[i]
                + down_m * self.down_ecef[i];
            match i {
                0 => x += offset,
                1 => y += offset,
                _ => z += offset,
            }
        }
        ecef_to_wgs84(x, y, z)
    }

    /// Convert geodetic coordinates into NED offsets from the origin.
    /// Returns `[north_m, east_m, down_m]`.
    pub fn to_ned(&self, latitude_deg: f64, longitude_deg: f64, altitude_m: f64) -> [f64; 3] {
        let p = wgs84_to_ecef(latitude_deg, longitude_deg, altitude_m);
        let dx = p[0] - self.origin_ecef_m[0];
        let dy = p[1] - self.origin_ecef_m[1];
        let dz = p[2] - self.origin_ecef_m[2];
        [
            dx * self.north_ecef[0] + dy * self.north_ecef[1] + dz * self.north_ecef[2],
            dx * self.east_ecef[0] + dy * self.east_ecef[1] + dz * self.east_ecef[2],
            dx * self.down_ecef[0] + dy * self.down_ecef[1] + dz * self.down_ecef[2],
        ]
    }
}

/// One-shot NED -> geodetic conversion using a temporary frame.
pub fn ned_to_geodetic(
    north_m: f64,
    east_m: f64,
    down_m: f64,
    origin: &GeoOrigin,
) -> Result<(f64, f64, f64), SimError> {
    Ok(origin.to_frame()?.to_geodetic(north_m, east_m, down_m))
}

/// One-shot geodetic -> NED conversion using a temporary frame.
pub fn geodetic_to_ned(
    latitude_deg: f64,
    longitude_deg: f64,
    altitude_m: f64,
    origin: &GeoOrigin,
) -> Result<[f64; 3], SimError> {
    Ok(origin
        .to_frame()?
        .to_ned(latitude_deg, longitude_deg, altitude_m))
}
