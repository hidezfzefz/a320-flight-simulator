//! Procedural, GPU-ready scene: aircraft, airport, terrain, sky and lights.
//!
//! # What this actually produces
//!
//! Real, validated CPU-side geometry: interleaved vertices (position, normal,
//! UV, colour), `u32` index buffers, material descriptors, per-draw transforms,
//! a directional sun derived from time-of-day and weather, and a shadow-map
//! **descriptor**. `Scene::draw_commands()` is the hand-off to a GPU backend.
//!
//! It does **not** open a window, upload buffers, rasterise triangles, sample
//! textures or render a shadow map. Whether anything appears on screen depends
//! on a backend consuming these commands (see `rendering::gpu_backend`,
//! currently a documented stub). See `scene/README.md` for the full fidelity
//! statement and the provenance of every dimension.
//!
//! # Frame convention
//!
//! Scene vertices are `[east_m, north_m, up_m]` relative to the airport
//! reference. Simulation state uses NED `[north, east, down]`; convert with
//! `[E, N, U] = [ned[1], ned[0], -ned[2]]`. The aircraft mesh is authored in
//! body axes `[forward, right, down]` and its draw command carries the
//! body-to-scene rotation from `state.physics.quat`.
//!
//! The cockpit interior is a separate, opt-in set of body-axis parts
//! ([`cockpit`]) that can be attached to the aircraft via
//! `SceneBuilder::set_cockpit(true)` or built alone with [`Scene::from_cockpit`].

pub mod cockpit;
pub mod geometry;
pub mod json;
pub mod layout;
pub mod lighting;
pub mod texture;
pub mod upload;
#[cfg(feature = "gpu")]
pub mod gpu_hook;

pub use texture::{
    atlas, cell, uv_rect, AtlasCell, TextureAtlas, TextureBinding, ATLAS_ID, CELLS,
    CELL_ASPHALT, CELL_CONCRETE, CELL_COCKPIT_LABEL, CELL_COCKPIT_METAL,
    CELL_COCKPIT_PANEL, CELL_COCKPIT_TRIM, CELL_LIVERY_GREY, CELL_LIVERY_WHITE,
    CELL_NACELLE, CELL_PAINT_RED, CELL_PAINT_WHITE, CELL_PAINT_YELLOW, CELL_RUNWAY,
    CELL_TAXIWAY, CELL_TERRAIN, CELL_WINGLET,
};
pub use layout::{
    airport_from_json_text, geodetic_to_scene, named_color, terrain_height, visual_from_json_text,
    visual_ned_to_scene, AirportData, ApronData, BuildingData, GeoOrigin, LightData, MarkingData,
    RunwayData, RunwayEndData, TaxiwayData, TerrainConfig, VisualData, EARTH_RADIUS_M,
};
pub use lighting::{
    lighting_from_state, sun_direction, AmbientLight, DirectionalLight, Lighting,
    ShadowMapDescriptor,
};

use sim_types::SimError;

use crate::mesh::{validate_mesh, GeometryReport, Mesh, Transform};

/// Embedded canonical airport dataset (the same file `world` loads).
pub fn default_airport_json() -> &'static str {
    include_str!("../../../../data/airports/ksfo.json")
}

/// Errors while turning data files into a scene.
#[derive(Clone, Debug, PartialEq)]
pub enum SceneError {
    Json(String),
    InvalidData(String),
    Io(String),
}

impl std::fmt::Display for SceneError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SceneError::Json(s) => write!(f, "scene JSON: {s}"),
            SceneError::InvalidData(s) => write!(f, "scene data: {s}"),
            SceneError::Io(s) => write!(f, "scene I/O: {s}"),
        }
    }
}
impl std::error::Error for SceneError {}
impl From<SceneError> for SimError {
    fn from(e: SceneError) -> Self { SimError::InvalidConfiguration(e.to_string()) }
}

/// Material flags (bitmask; the backend decides how to interpret them).
pub const MAT_VERTEX_COLOR: u32 = 1 << 0;
pub const MAT_UNLIT: u32 = 1 << 1;
pub const MAT_DOUBLE_SIDED: u32 = 1 << 2;
pub const MAT_ADDITIVE: u32 = 1 << 3;

/// Where a draw call belongs in the frame.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DrawLayer { Sky, Opaque, Transparent, Emissive }

/// Backend-agnostic material descriptor. Colours are linear RGBA.
///
/// `texture` is `None` for baked-colour materials (sky, screens, lights) and
/// `Some` for materials that address one cell of the procedural atlas. When a
/// [`Part`] is built from a textured material its mesh UVs are remapped into
/// that cell, so the UVs a backend sees are already atlas-space.
#[derive(Clone, Debug, PartialEq)]
pub struct Material {
    pub name: String,
    pub base_color: [f32; 4],
    pub metallic: f32,
    pub roughness: f32,
    pub emissive: [f32; 3],
    pub flags: u32,
    pub layer: DrawLayer,
    pub texture: Option<TextureBinding>,
}

impl Material {
    pub fn lit(name: &str, color: [f32; 4], roughness: f32) -> Self {
        Self { name: name.to_owned(), base_color: color, metallic: 0.0,
            roughness: roughness.clamp(0.0, 1.0), emissive: [0.0; 3], flags: MAT_VERTEX_COLOR,
            layer: DrawLayer::Opaque, texture: None }
    }
    pub fn glow(name: &str, color: [f32; 3], intensity: f32) -> Self {
        Self {
            name: name.to_owned(),
            base_color: [color[0], color[1], color[2], 1.0],
            metallic: 0.0, roughness: 1.0,
            emissive: [color[0] * intensity, color[1] * intensity, color[2] * intensity],
            flags: MAT_UNLIT | MAT_DOUBLE_SIDED, layer: DrawLayer::Emissive,
            texture: None,
        }
    }

    /// Bind a named cell of the shared procedural atlas.
    pub fn with_atlas_cell(mut self, cell_name: &'static str) -> Self {
        self.texture = Some(TextureBinding::new(cell_name));
        self
    }
}

/// Named material presets. Dimensions, colours and every texture cell are
/// **estimated visual approximations**, not airline-specific livery data.
pub mod materials {
    use super::texture::{
        CELL_ASPHALT, CELL_CONCRETE, CELL_LIVERY_GREY, CELL_LIVERY_WHITE, CELL_NACELLE,
        CELL_PAINT_RED, CELL_PAINT_WHITE, CELL_PAINT_YELLOW, CELL_RUNWAY, CELL_TAXIWAY,
        CELL_TERRAIN, CELL_WINGLET,
    };
    use super::{Material, MAT_DOUBLE_SIDED, MAT_UNLIT};

    pub fn sky() -> Material {
        Material {
            name: "sky-gradient".to_owned(), base_color: [1.0; 4], metallic: 0.0, roughness: 1.0,
            emissive: [0.0; 3], flags: super::MAT_VERTEX_COLOR | MAT_UNLIT | MAT_DOUBLE_SIDED,
            layer: super::DrawLayer::Sky, texture: None,
        }
    }
    pub fn terrain() -> Material {
        Material::lit("terrain", [0.31, 0.36, 0.26, 1.0], 0.95).with_atlas_cell(CELL_TERRAIN)
    }
    pub fn asphalt() -> Material {
        Material::lit("asphalt", [0.14, 0.15, 0.16, 1.0], 0.92).with_atlas_cell(CELL_ASPHALT)
    }
    pub fn runway() -> Material {
        Material::lit("runway-asphalt", [0.16, 0.17, 0.18, 1.0], 0.92).with_atlas_cell(CELL_RUNWAY)
    }
    pub fn taxiway() -> Material {
        Material::lit("taxiway-asphalt", [0.18, 0.19, 0.19, 1.0], 0.92).with_atlas_cell(CELL_TAXIWAY)
    }
    pub fn concrete() -> Material {
        Material::lit("concrete", [0.36, 0.36, 0.34, 1.0], 0.9).with_atlas_cell(CELL_CONCRETE)
    }
    pub fn paint_white() -> Material {
        Material::lit("paint-white", [0.88, 0.89, 0.86, 1.0], 0.8).with_atlas_cell(CELL_PAINT_WHITE)
    }
    pub fn paint_yellow() -> Material {
        Material::lit("paint-yellow", [0.86, 0.68, 0.10, 1.0], 0.8).with_atlas_cell(CELL_PAINT_YELLOW)
    }
    pub fn paint_red() -> Material {
        Material::lit("paint-red", [0.55, 0.12, 0.10, 1.0], 0.85).with_atlas_cell(CELL_PAINT_RED)
    }
    pub fn fuselage() -> Material {
        Material::lit("fuselage-white", [0.90, 0.91, 0.92, 1.0], 0.42).with_atlas_cell(CELL_LIVERY_WHITE)
    }
    pub fn belly() -> Material {
        Material::lit("belly-grey", [0.62, 0.65, 0.69, 1.0], 0.55).with_atlas_cell(CELL_LIVERY_GREY)
    }
    pub fn winglet() -> Material {
        Material::lit("winglet-white", [0.88, 0.89, 0.90, 1.0], 0.45).with_atlas_cell(CELL_WINGLET)
    }
    pub fn glass() -> Material { Material::lit("cockpit-glass", [0.10, 0.16, 0.24, 1.0], 0.12) }
    pub fn nacelle() -> Material {
        Material::lit("engine-nacelle", [0.44, 0.47, 0.50, 1.0], 0.35).with_atlas_cell(CELL_NACELLE)
    }
    /// Backwards-compatible alias for the nacelle texture.
    pub fn metal() -> Material { nacelle() }
    pub fn tyre() -> Material { Material::lit("tyre", [0.07, 0.07, 0.08, 1.0], 0.95) }
    pub fn building() -> Material { Material::lit("building", [0.52, 0.54, 0.56, 1.0], 0.8) }
    pub fn nav_red() -> Material { Material::glow("nav-red", [1.0, 0.1, 0.1], 3.0) }
    pub fn nav_green() -> Material { Material::glow("nav-green", [0.1, 1.0, 0.25], 3.0) }
    pub fn light_white() -> Material { Material::glow("light-white", [1.0, 0.92, 0.72], 2.5) }
}

/// One draw call: a mesh index, a material and a model transform.
#[derive(Clone, Debug, PartialEq)]
pub struct DrawCommand {
    pub name: String,
    pub mesh: usize,
    pub material: Material,
    pub transform: Transform,
    pub casts_shadow: bool,
    pub receives_shadow: bool,
}

impl DrawCommand {
    pub fn layer(&self) -> DrawLayer { self.material.layer }
}

/// Internal owned part waiting to be indexed into a [`Scene`].
#[derive(Clone, Debug, PartialEq)]
pub struct Part {
    pub name: String,
    pub mesh: Mesh,
    pub material: Material,
    pub transform: Transform,
    pub casts_shadow: bool,
    pub receives_shadow: bool,
}

impl Part {
    pub fn new(name: impl Into<String>, mut mesh: Mesh, material: Material) -> Self {
        // A textured material addresses one atlas cell: convert the mesh's
        // source UVs (unit or metric) into atlas space once, at construction.
        if let Some(binding) = material.texture.as_ref() {
            mesh.remap_uv(binding.uv_rect);
        }
        Self {
            name: name.into(), mesh, material, transform: Transform::IDENTITY,
            casts_shadow: true, receives_shadow: true,
        }
    }
    pub fn with_transform(mut self, t: Transform) -> Self { self.transform = t; self }
    pub fn no_shadow(mut self) -> Self { self.casts_shadow = false; self.receives_shadow = false; self }
}

#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct SceneStats {
    pub vertices: usize,
    pub triangles: usize,
    pub draw_calls: usize,
    pub meshes: usize,
    pub runway_count: usize,
    pub taxiway_count: usize,
    pub building_count: usize,
    pub light_count: usize,
}

/// A complete, immutable scene snapshot for one frame.
#[derive(Clone, Debug, PartialEq)]
pub struct Scene {
    meshes: Vec<Mesh>,
    commands: Vec<DrawCommand>,
    lighting: Lighting,
    stats: SceneStats,
}

impl Scene {
    fn from_parts(parts: Vec<Part>, lighting: Lighting, stats: SceneStats) -> Self {
        let meshes = parts.iter().map(|p| p.mesh.clone()).collect::<Vec<_>>();
        let commands = parts.into_iter().enumerate().map(|(i, p)| DrawCommand {
            name: p.name, mesh: i, material: p.material, transform: p.transform,
            casts_shadow: p.casts_shadow, receives_shadow: p.receives_shadow,
        }).collect::<Vec<_>>();
        Self { meshes, commands, lighting, stats }
    }

    /// The draw call list consumed by a backend.
    pub fn draw_commands(&self) -> &[DrawCommand] { &self.commands }
    pub fn meshes(&self) -> &[Mesh] { &self.meshes }
    pub fn mesh(&self, index: usize) -> Option<&Mesh> { self.meshes.get(index) }
    pub fn lighting(&self) -> &Lighting { &self.lighting }
    pub fn stats(&self) -> &SceneStats { &self.stats }

    /// Geometry sanity report for every mesh (finite, unit normals, triangles).
    pub fn validate(&self) -> Vec<GeometryReport> {
        self.meshes.iter().map(|m| validate_mesh(m, 1e-3)).collect()
    }

    /// Convenience constructor from an airport JSON string.
    pub fn from_airport_json(text: &str, state: &sim_types::AircraftState) -> Result<Self, SceneError> {
        SceneBuilder::new().with_airport_json(text)?.build(state)
    }

    /// Convenience constructor from an already-parsed [`AirportData`].
    pub fn from_airport(airport: &AirportData, state: &sim_types::AircraftState) -> Self {
        SceneBuilder::new().with_airport(airport.clone()).build(state)
            .expect("typed AirportData always builds")
    }

    /// Cockpit-interior-only scene for a cockpit camera.
    ///
    /// The interior is authored in body axes and attached to the aircraft with
    /// the same read-only state transform as the exterior. The result is a
    /// normal [`Scene`]: A1's `SceneRenderHook` consumes it through
    /// `upload::upload_scene` with no special case. Texture slots are
    /// documented placeholders (`cockpit::texture_data_stubs`).
    pub fn from_cockpit(state: &sim_types::AircraftState) -> Self {
        cockpit::CockpitScene::new(state).into_scene(state)
    }
}

/// Build a [`Scene`] from world data. Deterministic: no RNG, no wall clock.
#[derive(Clone, Debug)]
pub struct SceneBuilder {
    airport: Option<AirportData>,
    visual: Option<VisualData>,
    time_of_day_s: Option<f64>,
    latitude_deg: Option<f64>,
    day_of_year: u16,
    terrain_extent_m: f64,
    terrain_step_m: f64,
    /// Added to the aircraft's scene-frame position; use when the physics NED
    /// origin is not the airport reference point (default: zero).
    aircraft_position_offset: [f64; 3],
    aircraft: bool,
    /// Off by default so existing airport scenes are unchanged. Enable for a
    /// walkthrough/cockpit camera; shares `aircraft_position_offset`.
    cockpit: bool,
    buildings: bool,
    lights: bool,
    terrain: bool,
    sky: bool,
}

impl Default for SceneBuilder {
    fn default() -> Self { Self::new() }
}

impl SceneBuilder {
    pub fn new() -> Self {
        Self {
            airport: None,
            visual: None,
            time_of_day_s: None,
            latitude_deg: None,
            day_of_year: 172, // approximate June solstice; documented default
            terrain_extent_m: 9_000.0,
            terrain_step_m: 300.0,
            aircraft_position_offset: [0.0; 3],
            aircraft: true,
            cockpit: false,
            buildings: true,
            lights: true,
            terrain: true,
            sky: true,
        }
    }

    /// Parse and set the airport dataset (`data/airports/ksfo.json`).
    pub fn with_airport_json(&mut self, text: &str) -> Result<&mut Self, SceneError> {
        self.airport = Some(airport_from_json_text(text)?);
        Ok(self)
    }

    /// Use the embedded canonical KSFO dataset.
    pub fn with_embedded_ksfo(&mut self) -> Result<&mut Self, SceneError> {
        self.with_airport_json(default_airport_json())
    }

    /// Set an already-parsed airport (e.g. converted from `world::Airport`).
    pub fn with_airport(&mut self, airport: AirportData) -> &mut Self {
        self.airport = Some(airport);
        self
    }

    /// Parse optional visual data produced by the environment-visual role.
    pub fn with_visual_json(&mut self, text: &str) -> Result<&mut Self, SceneError> {
        let origin = self.airport.as_ref().map(|a| a.reference).unwrap_or_else(|| {
            airport_from_json_text(default_airport_json()).expect("embedded KSFO").reference
        });
        self.visual = Some(layout::visual_from_json_text(text, &origin)?);
        Ok(self)
    }

    /// Try to read `path` as visual data; silently ignore a missing file.
    pub fn with_visual_file(&mut self, path: &str) -> &mut Self {
        if let Ok(text) = std::fs::read_to_string(path) {
            if let Ok(v) = self.with_visual_json(&text) { let _ = v; }
        }
        self
    }

    /// Load `data/airports/ksfo_visual.json` (role 8's dataset) if it exists.
    /// Search paths cover running from the repo root or from a crate directory.
    pub fn with_ksfo_visual_dataset(&mut self) -> &mut Self {
        for base in ["data/airports", "../data/airports", "../../data/airports", "../../../data/airports"] {
            let path = std::path::Path::new(base).join("ksfo_visual.json");
            if let Ok(text) = std::fs::read_to_string(&path) {
                if let Ok(v) = layout::visual_from_json_text(&text, &self.airport_reference()) {
                    self.visual = Some(v);
                }
                break;
            }
        }
        self
    }

    fn airport_reference(&self) -> GeoOrigin {
        self.airport.as_ref().map(|a| a.reference).unwrap_or_else(|| {
            airport_from_json_text(default_airport_json()).expect("embedded KSFO").reference
        })
    }

    pub fn with_time_of_day_s(&mut self, seconds: f64) -> &mut Self {
        self.time_of_day_s = if seconds.is_finite() { Some(seconds.rem_euclid(86_400.0)) } else { None };
        self
    }
    pub fn with_latitude_deg(&mut self, latitude_deg: f64) -> &mut Self {
        self.latitude_deg = if latitude_deg.is_finite() { Some(latitude_deg) } else { None };
        self
    }
    pub fn with_day_of_year(&mut self, day: u16) -> &mut Self { self.day_of_year = day; self }
    pub fn with_terrain_grid(&mut self, extent_m: f64, step_m: f64) -> &mut Self {
        self.terrain_extent_m = extent_m.max(step_m);
        self.terrain_step_m = step_m.max(1.0);
        self
    }
    /// Correct for a physics NED origin that differs from the airport
    /// reference point: `[delta_east_m, delta_north_m, delta_up_m]`.
    pub fn with_aircraft_position_offset(&mut self, offset: [f64; 3]) -> &mut Self {
        self.aircraft_position_offset = offset;
        self
    }
    pub fn set_aircraft(&mut self, on: bool) -> &mut Self { self.aircraft = on; self }
    /// Include the procedural cockpit interior (uses the same body transform
    /// and position offset as the exterior). Independent of `set_aircraft`.
    pub fn set_cockpit(&mut self, on: bool) -> &mut Self { self.cockpit = on; self }
    pub fn set_buildings(&mut self, on: bool) -> &mut Self { self.buildings = on; self }
    pub fn set_lights(&mut self, on: bool) -> &mut Self { self.lights = on; self }
    pub fn set_terrain(&mut self, on: bool) -> &mut Self { self.terrain = on; self }
    pub fn set_sky(&mut self, on: bool) -> &mut Self { self.sky = on; self }

    /// Build the scene. Uses embedded KSFO if no airport was supplied.
    pub fn build(&self, state: &sim_types::AircraftState) -> Result<Scene, SceneError> {
        let airport = match &self.airport {
            Some(a) => a.clone(),
            None => airport_from_json_text(default_airport_json())?,
        };
        // Consume role 8's visual dataset when available; otherwise the
        // documented procedural fallbacks below are used.
        if self.visual.is_none() {
            let mut probe = self.clone();
            probe.airport = Some(airport.clone());
            probe.with_ksfo_visual_dataset();
            // `with_ksfo_visual_dataset` mutates `probe`; copy only the result.
            let visual = probe.visual;
            let mut own = self.clone();
            own.visual = visual;
            return own.build_with_airport(state, airport);
        }
        self.build_with_airport(state, airport)
    }

    fn build_with_airport(&self, state: &sim_types::AircraftState, airport: AirportData) -> Result<Scene, SceneError> {
        let lighting = lighting_from_state(state, self.time_of_day_s, self.latitude_deg, self.day_of_year);
        let visual_markings = self.visual.as_ref().map(|v| !v.markings.is_empty()).unwrap_or(false);
        let mut parts = Vec::new();
        if self.sky {
            parts.push(geometry::sky_dome(&lighting));
        }
        if self.terrain {
            parts.push(geometry::terrain_grid(&airport, self.terrain_extent_m, self.terrain_step_m));
        }
        for runway in &airport.runways {
            parts.extend(geometry::runway(runway, self.lights, !visual_markings));
        }
        for taxiway in &airport.taxiways {
            parts.extend(geometry::taxiway(taxiway, !visual_markings));
        }
        parts.extend(geometry::aprons(&airport, self.visual.as_ref()));
        if visual_markings {
            if let Some(v) = self.visual.as_ref() {
                parts.extend(geometry::visual_markings(v));
            }
        }
        let fallback_buildings = geometry::fallback_buildings(&airport);
        let buildings: &[BuildingData] = self.visual.as_ref().filter(|v| !v.buildings.is_empty())
            .map(|v| v.buildings.as_slice()).unwrap_or(&fallback_buildings);
        if self.buildings {
            for (i, b) in buildings.iter().enumerate() {
                parts.push(geometry::building(b, i));
            }
        }
        if self.aircraft {
            parts.extend(geometry::aircraft(state, self.aircraft_position_offset));
        }
        if self.cockpit {
            parts.extend(cockpit::cockpit_parts(state, self.aircraft_position_offset));
        }
        if self.lights {
            let visual_lights = self.visual.as_ref().map(|v| v.lights.as_slice()).unwrap_or(&[]);
            parts.extend(geometry::point_lights(buildings, visual_lights));
        }
        let stats = SceneStats {
            vertices: parts.iter().map(|p| p.mesh.vertex_count()).sum(),
            triangles: parts.iter().map(|p| p.mesh.triangle_count()).sum(),
            draw_calls: parts.len(),
            meshes: parts.len(),
            runway_count: airport.runways.len(),
            taxiway_count: airport.taxiways.len(),
            building_count: if self.buildings { buildings.len() } else { 0 },
            light_count: 0, // filled just below
        };
        let mut light_count = 0usize;
        for p in &parts {
            if p.material.layer == DrawLayer::Emissive { light_count += 1; }
        }
        let stats = SceneStats { light_count, ..stats };
        Ok(Scene::from_parts(parts, lighting, stats))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_types::state::AircraftState;

    fn scene() -> Scene {
        SceneBuilder::new().build(&AircraftState::default()).expect("scene")
    }

    #[test]
    fn all_meshes_pass_geometry_sanity() {
        let s = scene();
        let reports = s.validate();
        assert!(reports.len() > 10, "too few meshes: {}", reports.len());
        for r in &reports {
            assert!(r.is_valid(), "{}: {:?}", r.name, r.issues);
            assert!(r.vertices > 0 && r.triangles > 0, "{}: empty mesh", r.name);
        }
        assert!(s.stats().vertices > 1_000);
        assert!(s.stats().runway_count == 4);
        assert_eq!(s.draw_commands().len(), s.meshes().len());
    }

    #[test]
    fn draw_commands_reference_valid_meshes() {
        let s = scene();
        for (i, c) in s.draw_commands().iter().enumerate() {
            assert_eq!(c.mesh, i);
            assert!(s.mesh(c.mesh).is_some());
            assert!(c.material.roughness.is_finite() && c.material.emissive.iter().all(|x| x.is_finite()));
            assert!(c.transform.model_matrix().iter().all(|x| x.is_finite()));
        }
    }

    #[test]
    fn scene_output_is_deterministic() {
        let state = AircraftState::default();
        let a = SceneBuilder::new().build(&state).unwrap();
        let b = SceneBuilder::new().build(&state).unwrap();
        assert_eq!(a, b);
        let reports_a = a.validate();
        let reports_b = b.validate();
        assert_eq!(reports_a, reports_b);
        for (ma, mb) in a.meshes().iter().zip(b.meshes()) {
            assert_eq!(ma.vertex_floats(), mb.vertex_floats());
            assert_eq!(ma.index_data(), mb.index_data());
        }
    }

    #[test]
    fn builder_options_change_output() {
        let state = AircraftState::default();
        let full = SceneBuilder::new().build(&state).unwrap();
        let sky_only = SceneBuilder::new().set_aircraft(false).set_buildings(false)
            .set_lights(false).set_terrain(false).build(&state).unwrap();
        assert!(sky_only.draw_commands().len() < full.draw_commands().len());
        let coarse = SceneBuilder::new().with_terrain_grid(1500.0, 500.0).build(&state).unwrap();
        assert!(coarse.stats().vertices < full.stats().vertices);
    }

    #[test]
    fn cockpit_can_be_enabled_and_is_a_separate_hook_ready_scene() {
        let state = AircraftState::default();
        let plain = SceneBuilder::new().build(&state).unwrap();
        let with_cockpit = SceneBuilder::new().set_cockpit(true).build(&state).unwrap();
        assert!(with_cockpit.draw_commands().len() > plain.draw_commands().len());
        assert!(with_cockpit.draw_commands().iter().any(|c| c.name == "cockpit/screen/pfd/quad"));

        let only = Scene::from_cockpit(&state);
        assert_eq!(only.stats().draw_calls, only.meshes().len());
        assert!(only.stats().vertices > 1_000);
        assert!(only.validate().iter().all(|r| r.is_valid()));
        assert!(only.draw_commands().iter().filter(|c| !c.casts_shadow).count() >= 5);
        // Default builder output must be unchanged by the new option.
        assert_eq!(plain.draw_commands().len(), SceneBuilder::new().build(&state).unwrap().draw_commands().len());
    }

    #[test]
    fn scene_draw_commands_carry_exact_atlas_bindings() {
        let s = scene();
        let find = |prefix: &str, suffix: &str| {
            s.draw_commands().iter().find(|c| c.name.starts_with(prefix) && c.name.ends_with(suffix))
                .unwrap_or_else(|| panic!("missing {prefix}*{suffix}"))
        };
        let runway = find("airport/runway/", "/surface");
        assert_eq!(runway.material.texture.as_ref().unwrap().cell, CELL_RUNWAY);
        let taxiway = find("airport/taxiway/", "/surface");
        assert_eq!(taxiway.material.texture.as_ref().unwrap().cell, CELL_TAXIWAY);
        let apron = find("airport/apron/", "");
        assert_eq!(apron.material.texture.as_ref().unwrap().cell, CELL_CONCRETE);
        let fuselage = find("aircraft/", "/exterior").material.texture.as_ref().unwrap();
        assert_eq!(fuselage.cell, CELL_LIVERY_WHITE);
        let engines = find("aircraft/", "/engines").material.texture.as_ref().unwrap();
        assert_eq!(engines.cell, CELL_NACELLE);
        let winglets = find("aircraft/", "/winglet-fences").material.texture.as_ref().unwrap();
        assert_eq!(winglets.cell, CELL_WINGLET);
        // Baked/unlit materials have no atlas cell.
        assert!(find("sky/", "/dome").material.texture.is_none());

        let cockpit = Scene::from_cockpit(&AircraftState::default());
        let panel = cockpit.draw_commands().iter()
            .find(|c| c.name == "cockpit/instrument-panel").unwrap();
        assert_eq!(panel.material.texture.as_ref().unwrap().cell, CELL_COCKPIT_PANEL);
        // Display quads use the dynamic B1 slot, not an atlas cell.
        let pfd = cockpit.draw_commands().iter()
            .find(|c| c.name == "cockpit/screen/pfd/quad").unwrap();
        assert!(pfd.material.texture.is_none());
    }

    #[test]
    fn from_airport_json_and_visual_json_work() {
        let state = AircraftState::default();
        let a = Scene::from_airport_json(default_airport_json(), &state).unwrap();
        let data = airport_from_json_text(default_airport_json()).unwrap();
        let b = Scene::from_airport(&data, &state);
        assert_eq!(a, b);
        let visual = r#"{"schema_version":1,"airport":{"buildings":[{"id":"T1","latitude_deg":37.622,"longitude_deg":-122.38,"size_m":[80,40,20]}]}}"#;
        let with_visual = SceneBuilder::new().with_visual_json(visual).unwrap().build(&state).unwrap();
        assert!(with_visual.draw_commands().iter().any(|c| c.name.contains("building/T1")));
        assert!(SceneBuilder::new().with_airport_json("{}").is_err());
    }

    #[test]
    fn error_converts_to_sim_error() {
        let e: SimError = SceneError::Io("missing".to_owned()).into();
        assert!(matches!(e, SimError::InvalidConfiguration(_)));
        assert_eq!(module_name_already_present(), "rendering");
    }
    fn module_name_already_present() -> &'static str { crate::module_name() }
}
