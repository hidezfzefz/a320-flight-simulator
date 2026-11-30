//! Procedural A320 cockpit interior: panes, glareshield, FCU, displays,
//! pedestal, throttle quadrant, sidestick and overhead panel.
//!
//! # Coordinate frame and fidelity
//!
//! Every mesh here is authored in **aircraft body axes** `[forward, right,
//! down]` in metres, the same convention as `scene::geometry::aircraft`. The
//! pilot eye used by `CameraRig` is body `[0.35, 0.0, -0.55]`; instrument faces
//! sit forward of the eye (larger `x`) and point aft (`-x`) toward the pilot.
//! Each [`CockpitPart`] carries the body-to-scene [`Transform`] derived from
//! the read-only `AircraftState`, so the interior stays attached to the
//! exterior as the aircraft rotates and translates.
//!
//! Dimensions are **estimated visual approximations**, not Airbus engineering
//! data: no verified cockpit geometry is present in this repository. Screen
//! quads carry real `[0,0]..[1,1]` UVs and **stable texture-slot ids**
//! [`SLOT_PFD`], [`SLOT_ND`], [`SLOT_ECAM`], each backed by a square
//! 768 x 768 descriptor (see [`PRIMARY_DISPLAY_TEXTURE_SIZE_PX`]). The slots
//! are explicit **texture-data stubs** with zero pixel bytes (see
//! [`TextureDataStub`]); live PFD/ND/ECAM content comes from role B1 display
//! lists, not from this geometry. Interior lighting is baked/unlit so panels
//! remain legible in a headless baked-colour backend — there is no real cabin
//! lighting, transparency, PBR or shadow pass.
//!
//! Nothing in this module writes `AircraftState`, opens a window or samples a
//! texture. Output is a pure function of the state snapshot (only the
//! transform changes with attitude/position).

use sim_types::state::AircraftState;

use crate::mesh::primitives::{box_into, cylinder_into, panel_into, sphere_into, Axis};
use crate::mesh::{validate_mesh, GeometryReport, Mesh, Transform};

use super::geometry::aircraft_transform;
use super::lighting::lighting_from_state;
use super::{DrawLayer, Material, Part, Scene, SceneStats, MAT_DOUBLE_SIDED, MAT_UNLIT, MAT_VERTEX_COLOR};

const WHITE: [f32; 4] = [1.0, 1.0, 1.0, 1.0];

/// Material descriptors for cockpit pieces.
///
/// Solid panels use cells of the shared procedural atlas; display surfaces and
/// glazing stay untextured because their pixels come from dynamic B1 rasters /
/// a future transparency pass.
pub mod materials {
    use crate::scene::texture::{
        CELL_COCKPIT_LABEL, CELL_COCKPIT_METAL, CELL_COCKPIT_PANEL, CELL_COCKPIT_TRIM,
    };
    use super::{DrawLayer, Material, MAT_DOUBLE_SIDED, MAT_UNLIT, MAT_VERTEX_COLOR};

    fn unlit(name: &str, color: [f32; 4], layer: DrawLayer) -> Material {
        Material {
            name: name.to_owned(), base_color: color, metallic: 0.0, roughness: 1.0,
            emissive: [0.0; 3], flags: MAT_UNLIT | MAT_VERTEX_COLOR, layer, texture: None,
        }
    }

    fn textured(name: &str, color: [f32; 4], layer: DrawLayer, cell: &'static str) -> Material {
        unlit(name, color, layer).with_atlas_cell(cell)
    }

    pub fn panel() -> Material {
        textured("cockpit-panel", [0.16, 0.18, 0.20, 1.0], DrawLayer::Opaque, CELL_COCKPIT_PANEL)
    }
    pub fn trim() -> Material {
        textured("cockpit-trim", [0.09, 0.10, 0.11, 1.0], DrawLayer::Opaque, CELL_COCKPIT_TRIM)
    }
    pub fn metal() -> Material {
        textured("cockpit-metal", [0.38, 0.41, 0.44, 1.0], DrawLayer::Opaque, CELL_COCKPIT_METAL)
    }
    pub fn lever() -> Material {
        textured("cockpit-lever", [0.24, 0.27, 0.30, 1.0], DrawLayer::Opaque, CELL_COCKPIT_METAL)
    }
    pub fn label() -> Material {
        textured("cockpit-label", [0.70, 0.78, 0.82, 1.0], DrawLayer::Opaque, CELL_COCKPIT_LABEL)
    }

    /// Tinted, double-sided placeholder glazing. Alpha is **not** honoured by
    /// the current baked-colour upload path; it is recorded for a future
    /// transparent material pass.
    pub fn glass() -> Material {
        let mut m = unlit("cockpit-glass", [0.14, 0.22, 0.30, 0.55], DrawLayer::Transparent);
        m.flags |= MAT_DOUBLE_SIDED;
        m
    }

    /// Unlit display surface. `tint` is the placeholder background colour;
    /// `intensity` fakes backlight for the baked shader.
    pub fn screen(name: &str, tint: [f32; 3], intensity: f32) -> Material {
        Material {
            name: name.to_owned(),
            base_color: [tint[0], tint[1], tint[2], 1.0],
            metallic: 0.0, roughness: 1.0,
            emissive: [tint[0] * intensity, tint[1] * intensity, tint[2] * intensity],
            flags: MAT_UNLIT | MAT_DOUBLE_SIDED,
            layer: DrawLayer::Emissive,
            texture: None,
        }
    }
}

/// Honest status printed on every texture stub: no asset pixels exist yet.
pub const TEXTURE_PLACEHOLDER_STATUS: &str =
    "PLACEHOLDER: no pixel bytes supplied; UVs only, asset data not available";

/// Stable texture-slot id of the captain's PFD screen.
pub const SLOT_PFD: &str = "pfd";
/// Stable texture-slot id of the captain's ND screen.
pub const SLOT_ND: &str = "nd";
/// Stable texture-slot id of the ECAM system display.
pub const SLOT_ECAM: &str = "ecam";

/// Pixel size of each primary display unit raster: square 768 x 768 RGBA8.
///
/// B1's `cockpit::raster::Rasterizer` can produce exactly this size; a backend
/// can bind one 768 x 768 texture per slot without resampling.
pub const PRIMARY_DISPLAY_TEXTURE_SIZE_PX: u32 = 768;

/// The three real display units: `(stable slot id, destination semantic)`.
///
/// Single source of truth for both the stub descriptors and the screen quads,
/// so the id used by a quad cannot drift from the id a backend looks up.
pub const PRIMARY_DISPLAY_SLOTS: [(&str, &str); 3] = [
    (SLOT_PFD, "Captain PFD screen"),
    (SLOT_ND, "Captain ND screen"),
    (SLOT_ECAM, "ECAM system display"),
];

/// A named texture slot with UVs ready but **no pixel data**.
///
/// `bytes` is always empty. The stub exists so a backend can see which slot a
/// cockpit part addresses and so tests can assert that every UV rectangle has
/// a documented destination. Filling these slots is an integration task; do
/// not present them as textures.
#[derive(Clone, Debug, PartialEq)]
pub struct TextureDataStub {
    pub slot: &'static str,
    pub semantic: &'static str,
    pub width_px: u32,
    pub height_px: u32,
    pub channels: u8,
    pub bytes: Vec<u8>,
    pub status: &'static str,
}

impl TextureDataStub {
    pub fn is_placeholder(&self) -> bool {
        self.bytes.is_empty() && self.status == TEXTURE_PLACEHOLDER_STATUS
    }
}

fn stub(slot: &'static str, semantic: &'static str, width_px: u32, height_px: u32) -> TextureDataStub {
    TextureDataStub {
        slot, semantic, width_px, height_px, channels: 4,
        bytes: Vec::new(), status: TEXTURE_PLACEHOLDER_STATUS,
    }
}

/// Fixed, deterministic list of all cockpit texture slots.
///
/// The first three entries are the real display units and always carry the
/// stable ids from [`PRIMARY_DISPLAY_SLOTS`] at
/// [`PRIMARY_DISPLAY_TEXTURE_SIZE_PX`].
pub fn texture_data_stubs() -> Vec<TextureDataStub> {
    let mut stubs = PRIMARY_DISPLAY_SLOTS.iter()
        .map(|(slot, semantic)| stub(slot, semantic,
            PRIMARY_DISPLAY_TEXTURE_SIZE_PX, PRIMARY_DISPLAY_TEXTURE_SIZE_PX))
        .collect::<Vec<_>>();
    stubs.extend([
        stub("fcu", "FCU faceplate", 512, 128),
        stub("glareshield-labels", "Glareshield label atlas (4 cells)", 512, 128),
        stub("overhead-labels", "Overhead panel label atlas", 512, 512),
        stub("pedestal-labels", "Pedestal label atlas", 256, 256),
        stub("throttle-labels", "Throttle quadrant label atlas", 256, 128),
        stub("windshield-tint", "Windshield tint / smudge map", 512, 512),
        stub("display-symbols", "Display symbol strip atlas", 256, 256),
    ]);
    stubs
}

/// Exact-id lookup for a cockpit texture slot.
///
/// Returns `None` for unknown ids; ids are matched byte-for-byte, never by
/// prefix or case, so a display can never silently bind to a different slot.
pub fn texture_stub(slot: &str) -> Option<TextureDataStub> {
    texture_data_stubs().into_iter().find(|s| s.slot == slot)
}

/// Resolve a cockpit draw-command name (e.g. `cockpit/screen/pfd/quad`) to its
/// stable primary-display slot id, or `None` for any other part.
///
/// Backends can call this instead of re-hardcoding the id/part-name mapping.
pub fn slot_for_quad_name(part_name: &str) -> Option<&'static str> {
    let id = part_name.strip_prefix("cockpit/screen/")?.strip_suffix("/quad")?;
    PRIMARY_DISPLAY_SLOTS.iter().map(|(slot, _)| *slot).find(|slot| *slot == id)
}

/// One cockpit draw part plus the (placeholder) texture slot its UVs address.
#[derive(Clone, Debug, PartialEq)]
pub struct CockpitPart {
    pub name: String,
    pub mesh: Mesh,
    pub material: Material,
    pub transform: Transform,
    pub casts_shadow: bool,
    pub receives_shadow: bool,
    pub texture_slot: Option<&'static str>,
}

impl CockpitPart {
    pub fn no_shadow(mut self) -> Self {
        self.casts_shadow = false;
        self.receives_shadow = false;
        self
    }

    /// Drop the texture-slot annotation and hand a plain [`Part`] to the
    /// existing scene/upload pipeline.
    pub fn into_part(self) -> Part {
        Part {
            name: self.name, mesh: self.mesh, material: self.material,
            transform: self.transform, casts_shadow: self.casts_shadow,
            receives_shadow: self.receives_shadow,
        }
    }
}

fn part(
    name: impl Into<String>, mesh: Mesh, material: Material, transform: Transform,
    slot: Option<&'static str>,
) -> CockpitPart {
    // Part::new remaps UVs into the material's atlas cell (when bound); the
    // dynamic display slots have no binding and keep their full [0,1] UVs.
    let name = name.into();
    let p = Part::new(name.clone(), mesh, material).with_transform(transform);
    CockpitPart {
        name, mesh: p.mesh, material: p.material, transform: p.transform,
        casts_shadow: true, receives_shadow: true, texture_slot: slot,
    }
}

// ---------------------------------------------------------------------------
// Geometry builders (all local body axes; all pure f32 maths)
// ---------------------------------------------------------------------------

fn windshield_mesh() -> Mesh {
    let mut m = Mesh::new("cockpit/panes/windshield");
    // Slanted forward panes: bottom aft at x=3.55/z=-0.56, top forward at
    // x=5.15/z=-1.20. Split by a central mullion.
    for side in [-1.0_f32, 1.0] {
        panel_into(&mut m, [4.35, side * 0.39, -0.88], [0.0, 0.36, 0.0],
            [0.80, 0.0, -0.32], [-0.4, 0.0, -0.9], [0.0, 0.0, 1.0, 1.0], WHITE);
    }
    // Two side windows, facing inward toward each pilot.
    for side in [-1.0_f32, 1.0] {
        panel_into(&mut m, [2.95, side * 1.45, -0.80], [0.85, 0.0, 0.0],
            [0.0, 0.0, -0.25], [0.0, -side, -0.1], [0.0, 0.0, 1.0, 1.0], WHITE);
    }
    m
}

fn mullion_mesh() -> Mesh {
    let mut m = Mesh::new("cockpit/panes/mullions");
    panel_into(&mut m, [4.35, 0.0, -0.88], [0.0, 0.025, 0.0],
        [0.80, 0.0, -0.32], [-0.4, 0.0, -0.9], [0.0, 0.0, 1.0, 1.0], WHITE);
    box_into(&mut m, [3.55, 0.0, -0.56], [0.08, 1.55, 0.06], WHITE);
    m
}

fn instrument_panel_mesh() -> Mesh {
    let mut m = Mesh::new("cockpit/instrument-panel");
    box_into(&mut m, [1.12, 0.0, -0.68], [0.10, 1.90, 0.90], WHITE);
    m
}

fn glareshield_mesh() -> Mesh {
    let mut m = Mesh::new("cockpit/glareshield");
    box_into(&mut m, [1.30, 0.0, -1.00], [0.42, 1.90, 0.12], WHITE);
    // Aft lip, slightly below the main shield (toward the pilots).
    box_into(&mut m, [1.08, 0.0, -0.92], [0.07, 1.90, 0.04], WHITE);
    m
}

fn glareshield_labels_mesh() -> Mesh {
    let mut m = Mesh::new("cockpit/glareshield/labels");
    for (i, y) in [-0.60_f32, -0.20, 0.20, 0.60].iter().enumerate() {
        let u0 = i as f32 * 0.25;
        panel_into(&mut m, [1.04, *y, -0.92], [0.0, 0.06, 0.0],
            [0.0, 0.0, -0.014], [-1.0, 0.0, 0.0], [u0, 0.0, u0 + 0.25, 1.0], WHITE);
    }
    m
}

fn fcu_mesh() -> Mesh {
    let mut m = Mesh::new("cockpit/fcu/body");
    box_into(&mut m, [1.02, 0.0, -0.58], [0.18, 0.46, 0.12], WHITE);
    m
}

fn fcu_face_mesh() -> Mesh {
    let mut m = Mesh::new("cockpit/fcu/face");
    panel_into(&mut m, [0.924, 0.0, -0.58], [0.0, 0.21, 0.0],
        [0.0, 0.0, -0.05], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 1.0], WHITE);
    m
}

fn fcu_knobs_mesh() -> Mesh {
    let mut m = Mesh::new("cockpit/fcu/knobs");
    for y in [-0.15_f32, 0.15] {
        cylinder_into(&mut m, [0.90, y, -0.58], Axis::X, 0.05, 0.025, 0.025, 12, WHITE);
    }
    m
}

fn screen_frame_mesh(name: &str, y: f32, z: f32, w: f32, h: f32) -> Mesh {
    let mut m = Mesh::new(name);
    box_into(&mut m, [1.075, y, z], [0.02, w + 0.05, h + 0.05], WHITE);
    m
}

fn screen_quad_mesh(name: &str, y: f32, z: f32, w: f32, h: f32) -> Mesh {
    let mut m = Mesh::new(name);
    // Full [0,1]^2 UV rectangle; normal points aft toward the pilot eye.
    panel_into(&mut m, [1.063, y, z], [0.0, w * 0.5, 0.0],
        [0.0, 0.0, -h * 0.5], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 1.0], WHITE);
    m
}

/// Body-axis `[y, z]` centre and placeholder tint of each DU face.
/// Positions/size are estimated; the slot ids are the stable contract.
const PRIMARY_DISPLAY_LAYOUT: [(&str, f32, f32, [f32; 3]); 3] = [
    (SLOT_PFD, -0.46, -0.66, [0.04, 0.16, 0.15]),
    (SLOT_ND, 0.46, -0.66, [0.08, 0.14, 0.18]),
    (SLOT_ECAM, 0.0, -0.92, [0.12, 0.13, 0.08]),
];

/// Square DU face (metres): a 768 x 768 raster maps 1:1 without stretching.
const PRIMARY_DISPLAY_QUAD_M: f32 = 0.40;

/// Build the framed PFD/ND/ECAM screen quads from the canonical slot ids.
///
/// Part name, material name and `texture_slot` all derive from the same `slot`
/// constant, so an id cannot be swapped between displays without changing the
/// single source of truth.
fn primary_display_parts(transform: Transform) -> Vec<CockpitPart> {
    let mut out = Vec::with_capacity(6);
    for (slot, y, z, tint) in PRIMARY_DISPLAY_LAYOUT {
        let frame_name = format!("cockpit/screen/{slot}/frame");
        let quad_name = format!("cockpit/screen/{slot}/quad");
        out.push(part(frame_name.clone(),
            screen_frame_mesh(&frame_name, y, z, PRIMARY_DISPLAY_QUAD_M, PRIMARY_DISPLAY_QUAD_M),
            materials::trim(), transform, None));
        out.push(part(quad_name.clone(),
            screen_quad_mesh(&quad_name, y, z, PRIMARY_DISPLAY_QUAD_M, PRIMARY_DISPLAY_QUAD_M),
            materials::screen(slot, tint, 0.55), transform, Some(slot)).no_shadow());
    }
    out
}

/// Small procedural symbol strips for each display. They are geometry-only
/// placeholders: real display content is produced by role B1's DisplayList.
fn display_overlay_mesh() -> Mesh {
    let mut m = Mesh::new("cockpit/screens/symbol-overlay");
    // PFD attitude horizon.
    panel_into(&mut m, [1.060, -0.46, -0.66], [0.0, 0.20, 0.0],
        [0.0, 0.0, -0.004], [-1.0, 0.0, 0.0], [0.0, 0.0, 0.5, 0.1], WHITE);
    // ND compass ticks.
    for (i, y) in [0.30_f32, 0.42, 0.54].iter().enumerate() {
        panel_into(&mut m, [1.060, *y, -0.52], [0.0, 0.035, 0.0],
            [0.0, 0.0, -0.005], [-1.0, 0.0, 0.0],
            [0.5 + i as f32 * 0.1, 0.2, 0.6 + i as f32 * 0.1, 0.4], WHITE);
    }
    // ECAM system lines.
    panel_into(&mut m, [1.060, 0.0, -0.84], [0.0, 0.14, 0.0],
        [0.0, 0.0, -0.004], [-1.0, 0.0, 0.0], [0.0, 0.5, 0.5, 0.6], WHITE);
    panel_into(&mut m, [1.060, 0.0, -0.98], [0.0, 0.14, 0.0],
        [0.0, 0.0, -0.004], [-1.0, 0.0, 0.0], [0.5, 0.5, 1.0, 0.6], WHITE);
    m
}

fn pedestal_mesh() -> Mesh {
    let mut m = Mesh::new("cockpit/pedestal");
    box_into(&mut m, [0.35, 0.0, -0.05], [1.00, 0.50, 0.34], WHITE);
    m
}

fn pedestal_labels_mesh() -> Mesh {
    let mut m = Mesh::new("cockpit/pedestal/labels");
    panel_into(&mut m, [-0.156, 0.0, -0.05], [0.0, 0.22, 0.0],
        [0.0, 0.0, -0.12], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 1.0], WHITE);
    m
}

fn throttle_quadrant_mesh() -> Mesh {
    let mut m = Mesh::new("cockpit/throttle-quadrant");
    box_into(&mut m, [0.48, 0.0, -0.27], [0.52, 0.36, 0.10], WHITE);
    m
}

fn throttle_labels_mesh() -> Mesh {
    let mut m = Mesh::new("cockpit/throttle/labels");
    panel_into(&mut m, [0.48, 0.0, -0.218], [0.22, 0.0, 0.0],
        [0.0, 0.17, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 1.0, 1.0], WHITE);
    m
}

fn throttle_levers_mesh() -> Mesh {
    let mut m = Mesh::new("cockpit/throttle/levers");
    for y in [-0.12_f32, 0.12] {
        cylinder_into(&mut m, [0.48, y, -0.42], Axis::Z, 0.20, 0.022, 0.022, 10, WHITE);
        sphere_into(&mut m, [0.48, y, -0.53], 0.032, 10, 6, WHITE);
    }
    m
}

fn sidestick_mesh(name: &str, side: f32) -> Mesh {
    let mut m = Mesh::new(name);
    box_into(&mut m, [0.10, side * 0.72, -0.02], [0.18, 0.16, 0.14], WHITE);
    cylinder_into(&mut m, [0.10, side * 0.72, -0.24], Axis::Z, 0.20, 0.035, 0.035, 10, WHITE);
    sphere_into(&mut m, [0.10, side * 0.72, -0.35], 0.040, 10, 6, WHITE);
    m
}

fn overhead_panel_mesh() -> Mesh {
    let mut m = Mesh::new("cockpit/overhead/panel");
    box_into(&mut m, [0.55, 0.0, -1.38], [1.50, 1.50, 0.08], WHITE);
    m
}

fn overhead_labels_mesh() -> Mesh {
    let mut m = Mesh::new("cockpit/overhead/labels");
    // Underside faces down (+z in body axes).
    panel_into(&mut m, [0.55, 0.0, -1.335], [0.60, 0.0, 0.0],
        [0.0, 0.60, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 1.0, 1.0], WHITE);
    m
}

fn overhead_controls_mesh() -> Mesh {
    let mut m = Mesh::new("cockpit/overhead/controls");
    for x in [0.10_f32, 0.45, 0.80, 1.15] {
        for y in [-0.45_f32, -0.15, 0.15, 0.45] {
            box_into(&mut m, [x, y, -1.325], [0.09, 0.09, 0.02], WHITE);
        }
        cylinder_into(&mut m, [x, 0.0, -1.30], Axis::Z, 0.05, 0.012, 0.012, 8, WHITE);
    }
    m
}

/// Build every cockpit part in local body axes, then apply `transform` to
/// place the interior in scene coordinates. Pure and deterministic.
pub fn build_cockpit_parts(transform: Transform) -> Vec<CockpitPart> {
    let t = transform;
    let mut parts = Vec::with_capacity(25);

    parts.push(part("cockpit/panes/windshield", windshield_mesh(), materials::glass(), t, Some("windshield-tint")).no_shadow());
    parts.push(part("cockpit/panes/mullions", mullion_mesh(), materials::trim(), t, None));
    parts.push(part("cockpit/instrument-panel", instrument_panel_mesh(), materials::panel(), t, None));

    parts.push(part("cockpit/glareshield", glareshield_mesh(), materials::panel(), t, None));
    parts.push(part("cockpit/glareshield/labels", glareshield_labels_mesh(), materials::label(), t, Some("glareshield-labels")).no_shadow());

    parts.push(part("cockpit/fcu/body", fcu_mesh(), materials::trim(), t, None));
    parts.push(part("cockpit/fcu/face", fcu_face_mesh(), materials::screen("fcu-face", [0.10, 0.22, 0.16], 0.35), t, Some("fcu")).no_shadow());
    parts.push(part("cockpit/fcu/knobs", fcu_knobs_mesh(), materials::metal(), t, None));

    parts.extend(primary_display_parts(t));
    parts.push(part("cockpit/screens/symbol-overlay", display_overlay_mesh(), materials::screen("display-symbols", [0.18, 0.85, 0.70], 0.8), t, Some("display-symbols")).no_shadow());

    parts.push(part("cockpit/pedestal", pedestal_mesh(), materials::panel(), t, None));
    parts.push(part("cockpit/pedestal/labels", pedestal_labels_mesh(), materials::label(), t, Some("pedestal-labels")).no_shadow());
    parts.push(part("cockpit/throttle-quadrant", throttle_quadrant_mesh(), materials::trim(), t, None));
    parts.push(part("cockpit/throttle/labels", throttle_labels_mesh(), materials::label(), t, Some("throttle-labels")).no_shadow());
    parts.push(part("cockpit/throttle/levers", throttle_levers_mesh(), materials::lever(), t, None));
    parts.push(part("cockpit/sidestick/left", sidestick_mesh("cockpit/sidestick/left", -1.0), materials::lever(), t, None));
    parts.push(part("cockpit/sidestick/right", sidestick_mesh("cockpit/sidestick/right", 1.0), materials::lever(), t, None));

    parts.push(part("cockpit/overhead/panel", overhead_panel_mesh(), materials::panel(), t, None));
    parts.push(part("cockpit/overhead/labels", overhead_labels_mesh(), materials::label(), t, Some("overhead-labels")).no_shadow());
    parts.push(part("cockpit/overhead/controls", overhead_controls_mesh(), materials::trim(), t, None));

    parts
}

/// Plain parts for the existing scene/upload pipeline (texture slot metadata
/// is available through [`build_cockpit_parts`] and [`texture_data_stubs`]).
pub fn cockpit_parts(state: &AircraftState, position_offset: [f64; 3]) -> Vec<Part> {
    build_cockpit_parts(aircraft_transform(state, position_offset))
        .into_iter().map(CockpitPart::into_part).collect()
}

/// The cockpit interior together with the transform that places it in the
/// scene. `Scene::from_cockpit` is the ready-to-upload wrapper.
#[derive(Clone, Debug, PartialEq)]
pub struct CockpitScene {
    parts: Vec<CockpitPart>,
    transform: Transform,
}

impl CockpitScene {
    pub fn new(state: &AircraftState) -> Self { Self::with_position_offset(state, [0.0; 3]) }

    pub fn with_position_offset(state: &AircraftState, position_offset: [f64; 3]) -> Self {
        Self::from_transform(aircraft_transform(state, position_offset))
    }

    pub fn from_transform(transform: Transform) -> Self {
        Self { parts: build_cockpit_parts(transform), transform }
    }

    pub fn parts(&self) -> &[CockpitPart] { &self.parts }
    pub fn transform(&self) -> Transform { self.transform }

    pub fn into_parts(self) -> Vec<Part> {
        self.parts.into_iter().map(CockpitPart::into_part).collect()
    }

    /// Build a standalone cockpit-only [`Scene`] consumable by A1's
    /// `SceneRenderHook` through `scene::upload::upload_scene`.
    pub fn into_scene(self, state: &AircraftState) -> Scene {
        let parts = self.into_parts();
        let light_count = parts.iter()
            .filter(|p| p.material.layer == DrawLayer::Emissive).count();
        let stats = SceneStats {
            vertices: parts.iter().map(|p| p.mesh.vertex_count()).sum(),
            triangles: parts.iter().map(|p| p.mesh.triangle_count()).sum(),
            draw_calls: parts.len(),
            meshes: parts.len(),
            light_count,
            ..SceneStats::default()
        };
        let lighting = lighting_from_state(state, None, None, 172);
        Scene::from_parts(parts, lighting, stats)
    }

    pub fn validate(&self) -> Vec<GeometryReport> {
        self.parts.iter().map(|p| validate_mesh(&p.mesh, 1e-3)).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::yaw_quat;
    use crate::scene::upload::upload_scene;
    use std::collections::BTreeSet;

    fn cockpit() -> CockpitScene { CockpitScene::new(&AircraftState::default()) }

    fn named<'a>(c: &'a CockpitScene, name: &str) -> &'a CockpitPart {
        c.parts().iter().find(|p| p.name == name).unwrap_or_else(|| panic!("missing {name}"))
    }

    #[test]
    fn all_required_cockpit_elements_are_present() {
        let c = cockpit();
        for name in [
            "cockpit/panes/windshield", "cockpit/glareshield", "cockpit/fcu/body",
            "cockpit/screen/pfd/quad", "cockpit/screen/nd/quad", "cockpit/screen/ecam/quad",
            "cockpit/pedestal", "cockpit/throttle-quadrant", "cockpit/sidestick/left",
            "cockpit/sidestick/right", "cockpit/overhead/panel",
        ] {
            let _ = named(&c, name);
        }
        assert!(c.parts().len() >= 20, "only {} parts", c.parts().len());
    }

    #[test]
    fn every_cockpit_mesh_passes_geometry_validation() {
        let c = cockpit();
        let reports = c.validate();
        assert_eq!(reports.len(), c.parts().len());
        for r in &reports {
            assert!(r.is_valid(), "{}: {:?}", r.name, r.issues);
            assert!(r.vertices > 0 && r.triangles > 0, "{}: empty", r.name);
        }
    }

    #[test]
    fn display_quads_have_full_uvs_and_face_the_pilot() {
        let c = cockpit();
        for name in ["cockpit/screen/pfd/quad", "cockpit/screen/nd/quad", "cockpit/screen/ecam/quad"] {
            let p = named(&c, name);
            assert_eq!(p.mesh.triangle_count(), 2, "{name}");
            assert!(p.mesh.vertices.iter().all(|v| v.normal[0] <= -0.999), "{name}: wrong facing");
            assert!(p.mesh.vertices.iter().all(|v| v.position[0] > 0.35), "{name}: behind eye");
            for axis in [0, 1] {
                let lo = p.mesh.vertices.iter().map(|v| v.uv[axis]).fold(f32::INFINITY, f32::min);
                let hi = p.mesh.vertices.iter().map(|v| v.uv[axis]).fold(f32::NEG_INFINITY, f32::max);
                assert!((lo - 0.0).abs() < 1e-6 && (hi - 1.0).abs() < 1e-6, "{name}: UV axis {axis}");
            }
            assert_eq!(p.material.layer, DrawLayer::Emissive);
            assert_ne!(p.material.flags & MAT_UNLIT, 0);
        }
        // Interior layout sanity relative to the pilot eye at x=0.35.
        let pane = named(&c, "cockpit/panes/windshield");
        assert!(pane.mesh.vertices.iter().all(|v| v.position[0] > 2.0));
        let overhead = named(&c, "cockpit/overhead/panel");
        assert!(overhead.mesh.bounds().0[2] < -1.3, "overhead should be above the eye");
        let pedestal = named(&c, "cockpit/pedestal");
        assert!(pedestal.mesh.bounds().1[2] > -0.20, "pedestal should be below the eye");
        let throttle_labels = named(&c, "cockpit/throttle/labels");
        assert!(throttle_labels.mesh.vertices.iter().all(|v| v.position[2] > -0.22),
            "throttle label quad must sit on the visible top face");
    }

    #[test]
    fn texture_slots_are_placeholders_and_fully_documented() {
        let stubs = texture_data_stubs();
        let slots: BTreeSet<&str> = stubs.iter().map(|s| s.slot).collect();
        assert_eq!(slots.len(), stubs.len(), "duplicate texture slot");
        assert!(stubs.iter().all(TextureDataStub::is_placeholder));
        assert!(stubs.iter().all(|s| s.width_px > 0 && s.height_px > 0 && s.channels == 4));
        let c = cockpit();
        let used: BTreeSet<&str> = c.parts().iter().filter_map(|p| p.texture_slot).collect();
        assert_eq!(used, slots, "every used slot needs a stub and every stub should be used");
        assert!(stubs.iter().all(|s| !s.semantic.is_empty()));
        // Atlas/screen UVs must stay inside the unit texture square.
        for p in c.parts() {
            assert!(p.mesh.vertices.iter().all(|v| v.uv.iter().all(|u| (0.0..=1.0).contains(u))), "{}", p.name);
        }
    }

    #[test]
    fn primary_display_slot_ids_are_stable_and_square_768px() {
        assert_eq!(SLOT_PFD, "pfd");
        assert_eq!(SLOT_ND, "nd");
        assert_eq!(SLOT_ECAM, "ecam");
        assert_eq!(PRIMARY_DISPLAY_TEXTURE_SIZE_PX, 768);
        assert_eq!(PRIMARY_DISPLAY_SLOTS.len(), 3);
        let canonical: BTreeSet<&str> = [SLOT_PFD, SLOT_ND, SLOT_ECAM].into_iter().collect();
        let declared: BTreeSet<&str> = PRIMARY_DISPLAY_SLOTS.iter().map(|(id, _)| *id).collect();
        assert_eq!(declared, canonical, "stable primary ids must not drift");
        for (id, semantic) in PRIMARY_DISPLAY_SLOTS {
            let stub = texture_stub(id).unwrap_or_else(|| panic!("no texture stub for {id}"));
            assert_eq!(stub.slot, id);
            assert_eq!(stub.semantic, semantic);
            assert_eq!(stub.width_px, PRIMARY_DISPLAY_TEXTURE_SIZE_PX, "{id} width");
            assert_eq!(stub.height_px, PRIMARY_DISPLAY_TEXTURE_SIZE_PX, "{id} height");
            assert_eq!(stub.channels, 4);
            assert!(stub.is_placeholder(), "{id} must stay an honest placeholder");
        }
        assert!(texture_stub("PFD").is_none(), "slot ids are case-sensitive");
        assert!(texture_stub("pfd-extra").is_none(), "slot ids match exactly");
    }

    #[test]
    fn each_display_quad_binds_to_its_own_stable_slot() {
        let c = cockpit();
        for (slot, _, _, _) in PRIMARY_DISPLAY_LAYOUT {
            let name = format!("cockpit/screen/{slot}/quad");
            let p = named(&c, &name);
            assert_eq!(p.texture_slot, Some(slot), "{name} bound to a different slot");
            assert_eq!(p.material.name, slot, "{name} material name must mirror the slot id");
            assert_eq!(slot_for_quad_name(&name), Some(slot), "{name}: name->slot lookup");
            let stub = texture_stub(slot).expect("canonical display slot");
            assert_eq!((stub.width_px, stub.height_px), (768, 768), "{name} resolution");
            // Square face: the square 768x768 raster is not stretched.
            let (lo, hi) = p.mesh.bounds();
            let width_m = hi[1] - lo[1];
            let height_m = hi[2] - lo[2];
            assert!((width_m - height_m).abs() < 1e-6, "{name}: {width_m} x {height_m} m");
            assert_eq!(p.mesh.triangle_count(), 2, "{name}");
            for axis in [0, 1] {
                let u_lo = p.mesh.vertices.iter().map(|v| v.uv[axis]).fold(f32::INFINITY, f32::min);
                let u_hi = p.mesh.vertices.iter().map(|v| v.uv[axis]).fold(f32::NEG_INFINITY, f32::max);
                assert!((u_lo - 0.0).abs() < 1e-6 && (u_hi - 1.0).abs() < 1e-6,
                    "{name}: UV axis {axis} must cover the full screen raster");
            }
        }
    }

    #[test]
    fn slot_bindings_are_one_to_one_and_not_cross_wired() {
        let c = cockpit();
        let actual: BTreeSet<(String, &str)> = c.parts().iter()
            .filter(|p| p.name.starts_with("cockpit/screen/") && p.name.ends_with("/quad"))
            .filter_map(|p| p.texture_slot.map(|slot| (p.name.clone(), slot)))
            .collect();
        let expected: BTreeSet<(String, &str)> = PRIMARY_DISPLAY_SLOTS.iter()
            .map(|(slot, _)| (format!("cockpit/screen/{slot}/quad"), *slot))
            .collect();
        assert_eq!(actual.len(), 3, "exactly three primary display quads");
        assert_eq!(actual, expected, "a quad is missing or bound to the wrong slot id");
        assert_eq!(slot_for_quad_name("cockpit/screen/pfd/frame"), None);
        assert_eq!(slot_for_quad_name("cockpit/screen/PFD/quad"), None);
        assert_eq!(slot_for_quad_name("cockpit/pedestal"), None);
    }

    #[test]
    fn slot_identity_survives_state_changes_and_all_build_paths() {
        let mut moved = AircraftState::default();
        moved.physics.quat = yaw_quat(0.6);
        moved.physics.position_ned = [10.0, -20.0, 300.0];
        let scenes = [
            cockpit(),
            CockpitScene::new(&moved),
            CockpitScene::with_position_offset(&moved, [4.0, 5.0, 6.0]),
        ];
        assert_ne!(scenes[0].transform(), scenes[1].transform(), "test state must move the cockpit");
        for c in &scenes {
            for (slot, _, _, _) in PRIMARY_DISPLAY_LAYOUT {
                assert_eq!(named(c, &format!("cockpit/screen/{slot}/quad")).texture_slot, Some(slot));
            }
        }
        // Part names (and therefore bound slot ids) survive the scene/upload path.
        let standalone = Scene::from_cockpit(&moved);
        let combined = crate::scene::SceneBuilder::new().set_cockpit(true).build(&moved).unwrap();
        for (slot, _, _, _) in PRIMARY_DISPLAY_LAYOUT {
            let quad = format!("cockpit/screen/{slot}/quad");
            for scene in [&standalone, &combined] {
                assert_eq!(scene.draw_commands().iter().filter(|cmd| cmd.name == quad).count(), 1,
                    "{quad} must appear exactly once under its stable id");
            }
        }
    }

    #[test]
    fn cockpit_panel_materials_bind_atlas_cells_with_cell_local_uvs() {
        use crate::scene::texture::{
            uv_rect, CELL_COCKPIT_LABEL, CELL_COCKPIT_METAL, CELL_COCKPIT_PANEL, CELL_COCKPIT_TRIM,
        };
        let c = cockpit();
        for (name, cell) in [
            ("cockpit/instrument-panel", CELL_COCKPIT_PANEL),
            ("cockpit/glareshield", CELL_COCKPIT_PANEL),
            ("cockpit/glareshield/labels", CELL_COCKPIT_LABEL),
            ("cockpit/fcu/knobs", CELL_COCKPIT_METAL),
            ("cockpit/overhead/panel", CELL_COCKPIT_PANEL),
            ("cockpit/overhead/controls", CELL_COCKPIT_TRIM),
        ] {
            let p = named(&c, name);
            let binding = p.material.texture.as_ref().unwrap_or_else(|| panic!("{name} has no atlas cell"));
            assert_eq!(binding.cell, cell, "{name}");
            assert_eq!(binding.uv_rect, uv_rect(cell).unwrap(), "{name}");
            let [u0, v0, u1, v1] = binding.uv_rect;
            assert!(p.mesh.vertices.iter().all(|v| v.uv[0] >= u0 - 1e-6 && v.uv[0] <= u1 + 1e-6
                && v.uv[1] >= v0 - 1e-6 && v.uv[1] <= v1 + 1e-6), "{name}: UV outside cell");
        }
        // The three live display slots stay unbound so their UVs cover [0,1].
        for slot in [SLOT_PFD, SLOT_ND, SLOT_ECAM] {
            let p = named(&c, &format!("cockpit/screen/{slot}/quad"));
            assert!(p.material.texture.is_none(), "{slot} must use its dynamic slot");
            let lo = p.mesh.vertices.iter().map(|v| v.uv[0]).fold(f32::INFINITY, f32::min);
            let hi = p.mesh.vertices.iter().map(|v| v.uv[0]).fold(f32::NEG_INFINITY, f32::max);
            assert!(lo.abs() < 1e-6 && (hi - 1.0).abs() < 1e-6, "{slot}: {lo}..{hi}");
        }
    }

    #[test]
    fn cockpit_follows_the_aircraft_body_transform() {
        let mut state = AircraftState::default();
        state.physics.quat = yaw_quat(std::f64::consts::FRAC_PI_2);
        state.physics.position_ned = [100.0, 200.0, -1000.0];
        let c = CockpitScene::with_position_offset(&state, [5.0, -5.0, 5.0]);
        let expected = aircraft_transform(&state, [5.0, -5.0, 5.0]);
        assert_eq!(c.transform(), expected);
        for p in c.parts() { assert_eq!(p.transform, expected); }
        // Local +x (forward) becomes scene +east at heading 90 deg.
        let nose_local = [4.35_f32, 0.0, -0.88];
        let world = expected.apply_position(nose_local);
        assert!((world[0] - (200.0 + 5.0 + 4.35) as f32).abs() < 1e-3, "{world:?}");
    }

    #[test]
    fn cockpit_scene_is_deterministic_and_uploadable_by_the_hook_path() {
        let state = AircraftState::default();
        let a = CockpitScene::new(&state).into_scene(&state);
        let b = CockpitScene::new(&state).into_scene(&state);
        assert_eq!(a, b);
        assert_eq!(a.draw_commands().len(), a.meshes().len());
        assert_eq!(a.stats().draw_calls, a.meshes().len());
        assert!(a.stats().light_count > 0, "emissive screen layers should be counted");
        let up = upload_scene(&a);
        assert_eq!(up, upload_scene(&b));
        assert!(up.vertices.iter().all(|v| v.is_finite()));
        assert_eq!(up.vertices.len() % crate::scene::upload::UPLOAD_VERTEX_FLOATS, 0);
        let mut next = 0u32;
        for r in &up.ranges {
            assert_eq!(r.first_index, next);
            assert!(r.index_count > 0, "{}", r.name);
            next += r.index_count;
        }
        assert_eq!(next as usize, up.indices.len());
        assert!(up.ranges.iter().any(|r| r.name == "cockpit/screen/pfd/quad"));
    }
}
