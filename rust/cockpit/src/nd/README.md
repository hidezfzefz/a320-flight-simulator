# ND display renderer (TEAM B / ROLE 1)

**Ownership:** `rust/cockpit/src/nd/**`. Do not edit files outside this tree.

## What this module is

`render_nd(&AircraftState)` / `render_nd_data(&InstrumentData)` return the same
backend-neutral `DisplayList` used by the PFD and ECAM, with an ASCII fallback
via `DisplayList::ascii()` (also exposed as `render_nd_ascii`). All readings
come from `instruments::compute_instruments`; no state field is read directly
by the drawing code.

## Fidelity and provenance

| Display element | Source state field (through instruments) | Status |
|---|---|---|
| Aircraft position | `nav.latitude_deg`, `nav.longitude_deg` | real numeric readout; **no map projection** is claimed |
| Heading / track / GS | `nav.heading_true_deg`, `nav.track_deg`, `nav.ground_speed_kt` | real; heading is true (no magnetic variation model) |
| Active waypoint / route length | `nav.active_waypoint`, `nav.route_len` | real text/count; waypoint labelled `FALLBACK` when the slot is empty |
| Wind direction / speed | `weather.wind_direction_deg`, `weather.wind_speed_kt` | real; drives the wind arrow geometry |
| OAT / visibility / QNH | `weather.temperature_c`, `visibility_m`, `qnh_pa` | real |

The heading ring is rotated by the real nav heading and the wind arrow uses
the real wind vector. The route leg is explicitly **schematic**: the state
contains no bearing, distance or waypoint coordinates, so the renderer does
not invent them. This limitation is also emitted as a note in the
`DisplayList`. Tick spacing, panel positions and arrow size are presentation
geometry only.

## Texture backend

`NdView::new().render(&InstrumentData) -> DisplayList` is the stable handle
required by `PHASE4_INTERFACES.md`; the free `render_nd` / `render_nd_data`
functions remain unchanged. `cockpit::raster::Rasterizer::render_nd` maps the
same list to an RGBA8 texture, and `render_nd_texture(&state) -> RgbaTexture`
is the stable one-shot equivalent (1024x1024, no size argument). Custom sizes
go through `render_screen_texture(&state, Screen::Nd, w, h)`. See
`src/raster/README.md` for fidelity limits.

## Tests

`cargo test -p cockpit` runs the ND suite: all advertised readings present and
drawn, one state mutation per reading with change assertions, waypoint
fallback labelling, and heading-dependent geometry.
