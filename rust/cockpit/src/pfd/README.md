# PFD display renderer (TEAM B / ROLE 1)

**Ownership:** `rust/cockpit/src/pfd/**`. Do not edit files outside this tree.

## What this module is

`render_pfd(&AircraftState)` (and `render_pfd_data(&InstrumentData)`) produce a
backend-neutral `DisplayList` of shapes and text, plus a `DisplayList::ascii()`
text fallback. The renderer reads nothing but
`instruments::compute_instruments(&AircraftState)` output; it never mutates
state and never performs I/O.

`display_list.rs` also lives here because it is an owned path. Its types
(`DisplayList`, `DisplayItem`, `Shape`, `TextItem`, `DisplayValue`, `Truth`,
`Screen`, `Color`) are deliberately display-agnostic and are shared by the ND
and ECAM modules. A backend only has to map normalised `[0,1]` coordinates and
the semantic `Color` roles onto its own drawing API.

## Fidelity and provenance

| Display element | Source state field (through instruments) | Status |
|---|---|---|
| IAS / EAS / TAS / Mach / GS | `physics.eas_m_s`, `physics.mach`, `physics.tas_m_s`, `nav.ground_speed_kt` | real; IAS uses documented subsonic correction |
| Attitude / G / AOA / beta | `physics.quat`, `g_load`, `alpha_rad`, `beta_rad` | real; quaternion fallback labelled when degenerate |
| Pressure / radio altitude, VSI | `physics.pressure_pa`, `position_ned`, `ground_elevation_m`, `velocity_ned` | real; pressure/radio fallback and clamp labelled |
| True heading / track | `nav.heading_true_deg`, `nav.track_deg` | real; **true**, not magnetic |
| FD bars | `autoflight.selected_*` + current indications | real state input, **approximate** guidance mapping (not Airbus FD laws) |
| FMA | `autoflight.engaged`, `flight_director_on`, `auto_thrust`, mode bytes | real values, labels follow `instruments::fma` convention (not certified) |

Static tick marks, box outlines and panel titles are presentation geometry,
not measurements. Every actual reading is registered as a `DisplayValue` with
a stable id, formatted text, numeric value (where applicable), the names of
its source state fields and a `Truth` label (`Real` or `Fallback { reason }`).
Fallback reasons are copied verbatim from the instruments notes.

## Texture backend

`PfdView::new().render(&InstrumentData) -> DisplayList` is the stable handle
required by `PHASE4_INTERFACES.md`; the free `render_pfd` / `render_pfd_data`
functions remain unchanged. `cockpit::raster::Rasterizer::render_pfd` maps the
same list to an RGBA8 texture, and `render_pfd_texture(&state) -> RgbaTexture`
is the stable one-shot equivalent (1024x1024, no size argument). Custom sizes
go through `render_screen_texture(&state, Screen::Pfd, w, h)`. The rasteriser
is a schematic 2D renderer with a bundled 5x7 font and a presentation colour
palette; see `src/raster/README.md`.

## Tests

`cargo test -p cockpit` runs the PFD suite in `tests.rs`: completeness of the
value set, one mutation per value with an assertion that the reading and its
drawn text both change, geometry-follows-state checks and explicit fallback
labelling checks.
