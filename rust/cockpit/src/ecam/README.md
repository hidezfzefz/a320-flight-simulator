# ECAM display renderer (TEAM B / ROLE 1)

**Ownership:** `rust/cockpit/src/ecam/**`. Do not edit files outside this tree.

## What this module is

`render_ecam(&AircraftState)` / `render_ecam_data(&InstrumentData)` return the
shared backend-neutral `DisplayList` plus the `DisplayList::ascii()` text
fallback (`render_ecam_ascii`). Every reading comes from the instruments
snapshot; this module implements no aircraft-system model.

## Fidelity and provenance

| Display element | Source state field (through instruments) | Status |
|---|---|---|
| N1 / N2 / EGT / fuel flow / thrust / running / fuel-on (1 & 2) | `engines[i].*` | real |
| Fuel tank quantities and pumps | `fuel.outer_left_kg`, `inner_left_kg`, `center_kg`, `inner_right_kg`, `outer_right_kg`, `total_kg`, `pumps_on` | real |
| Electrical buses and sources | `electrical.ac_bus_1_v`, `ac_bus_2_v`, `dc_bus_1_v`, `dc_bus_2_v`, `battery_v`, `battery_soc`, `apu_running`, `apu_gen_on`, `external_power`, `gen_1_on`, `gen_2_on` | real |
| Hydraulic pressures | `hydraulic.pressure_pa[0..2]` (converted to psi by instruments) | real |
| Gear / doors / locks / brakes / brake | `gear.position`, `doors_open`, `down_and_locked`, `brakes`, `parking_brake`, `status` | real |
| Alerts and master warning/caution | `warnings`, `failure_active`, engine/electrical/hydraulic/fuel/gear state | real state-derived strings; bit assignments follow the `instruments::alerts` convention, not certified A320 data |

Gauge bars, box outlines and threshold colours are presentation choices.
Alert rows are dynamic `DisplayValue`s whose ids are derived from the alert
id, so an alert has the same traceability as a numeric reading. No ECAM
reading currently needs a fallback: the instruments layer records caveats
about warning-bit conventions as notes, not as substituted values.

## Texture backend

`EcamView::new().render(&InstrumentData) -> DisplayList` is the stable handle
required by `PHASE4_INTERFACES.md`; the free `render_ecam` / `render_ecam_data`
functions remain unchanged. `cockpit::raster::Rasterizer::render_ecam` maps the
same list to an RGBA8 texture, and `render_ecam_texture(&state) -> RgbaTexture`
is the stable one-shot equivalent (1024x1024, no size argument). Custom sizes
go through `render_screen_texture(&state, Screen::Ecam, w, h)`. See
`src/raster/README.md` for fidelity limits.

## Tests

`cargo test -p cockpit` runs the ECAM suite: all fixed readings present and
drawn, one state mutation per reading with change assertions, alert
appearance/disappearance with source checks, and fallback-labelling checks.
