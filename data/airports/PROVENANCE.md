# Airport dataset provenance

## Sample dataset

| File | Airport | Classification |
|---|---|---|
| `ksfo.json` | KSFO — San Francisco International Airport, CA, USA | mixed, see table below |

**Licence:** [Unlicense / public-domain dedication](https://unlicense.org).
The source repository publishes its data under the Unlicense (full text:
<https://raw.githubusercontent.com/davidmegginson/ourairports-data/main/LICENSE>),
which permits unrestricted use, modification and redistribution. The dataset
is provided "AS IS", without warranty.

**Sources (retrieved 2026-11-22):**

- Airport record —
  <https://davidmegginson.github.io/ourairports-data/airports.csv>
  (OurAirports / davidmegginson daily data dump; mirror of
  <https://ourairports.com/data/>).
- Runway records —
  <https://davidmegginson.github.io/ourairports-data/runways.csv>
- Repository / licence —
  <https://github.com/davidmegginson/ourairports-data>
- Dataset documentation — <https://ourairports.com/data/>

### Exact source rows used

`airports.csv` (header: id, ident, type, name, latitude_deg, longitude_deg,
elevation_ft, ...):

```
3878,"KSFO","large_airport","San Francisco International Airport",37.619806,-122.374821,13,"NA","US","US-CA","San Francisco","yes","KSFO","SFO","KSFO","SFO",...
```

`runways.csv` (airport_ref 3878; fields through `he_displaced_threshold_ft`):

```
240772,3878,"KSFO",11870,200,"ASP",1,0,"10L",37.628742,-122.39341,5,118,,"28R",37.613538,-122.35716,13,298,300
240771,3878,"KSFO",11381,200,"ASP",1,0,"10R",37.626298,-122.393124,6,118,,"28L",37.61172,-122.358367,13,298,300
240770,3878,"KSFO",7650,200,"ASP",1,0,"1L",37.607898,-122.38295,10,28,645,"19R",37.626476,-122.37063,9,208,
240769,3878,"KSFO",8660,200,"ASP",1,0,"1R",37.606333,-122.381061,12,28,560,"19L",37.627346,-122.367124,10,208,
```

## Field-by-field classification

Per `docs/architecture/INTERFACES.md` §7: `verified` / `estimated` /
`placeholder`. "Verified" here means **transcribed from the named public
source and unit-converted exactly**; it does **not** mean survey-grade.
OurAirports is a community-maintained open dataset and may contain errors.

| Field | Classification | Notes |
|---|---|---|
| `icao`, `iata`, `name` | verified | From `airports.csv`. |
| `reference.latitude_deg`, `reference.longitude_deg` | verified | Airport reference point, 6 decimal degrees (~0.1 m). |
| `elevation_m` | verified | 13 ft × 0.3048 = 3.9624 m exactly. |
| `runways[].id`, `ends[].id` | verified | Published runway identifiers. |
| `ends[].latitude_deg`, `longitude_deg` | verified | Published threshold coordinates, 6 decimal degrees. |
| `ends[].elevation_m` | verified | Published threshold elevation, converted from whole feet exactly (e.g. 5 ft → 1.524 m). |
| `ends[].heading_true_deg` | verified | Published true heading, whole degrees; normalised to [0, 360). |
| `ends[].displaced_threshold_m` | verified | Converted from whole feet exactly (e.g. 300 ft → 91.44 m). |
| `runways[].length_m`, `width_m` | verified | Converted from whole feet exactly. |
| `runways[].surface`, `lighted`, `closed` | verified | "ASP" → asphalt; flags copied from source. |
| `taxiways[]` geometry and names | **estimated (derived)** | **Not published by OurAirports.** Hand-approximated centrelines connecting the published runway thresholds. Topology and widths are illustrative only. |
| `terrain.*` | **placeholder / estimated** | Procedural terrain knobs chosen for a visually reasonable local landscape. **Not real-world elevation data.** |
| `notes` | textual | Documents the above limitations inside the dataset itself. |

## Second airport — `egll.json` (EGLL / London Heathrow)

| File | Airport | Classification |
|---|---|---|
| `egll.json` | EGLL — London Heathrow Airport, England, UK | mixed, see table below |

**Licence:** same public-domain source as KSFO — [Unlicense](https://unlicense.org),
OurAirports contributors, provided "AS IS", without warranty.

**Sources (retrieved 2026-11-28):**

- <https://davidmegginson.github.io/ourairports-data/airports.csv>
- <https://davidmegginson.github.io/ourairports-data/runways.csv>
- Repository / licence — <https://github.com/davidmegginson/ourairports-data>

### Exact source rows used

`airports.csv` (header as above):

```
2434,"EGLL","large_airport","London Heathrow Airport",51.470748,-0.459909,83,"EU","GB","GB-ENG","London","yes","EGLL","LHR","EGLL",,"http://www.heathrow.com/","https://en.wikipedia.org/wiki/Heathrow_Airport","LON, Londres"
```

`runways.csv` (airport_ref 2434; fields through `he_displaced_threshold_ft`):

```
239399,2434,"EGLL",12799,164,"ASP",1,0,"09L",51.47749,-0.489439,79,90,1007,"27R",51.477681,-0.433227,78,270,
239398,2434,"EGLL",12001,164,"ASP",1,0,"09R",51.46478,-0.486808,75,90,1013,"27L",51.464957,-0.434048,77,270,
```

### Field-by-field classification (EGLL)

Same vocabulary and "verified = exact transcription + unit conversion, not
survey-grade" meaning as for KSFO above.

| Field | Classification | Notes |
|---|---|---|
| `icao`, `iata`, `name` | verified | From `airports.csv`. |
| `reference.latitude_deg`, `reference.longitude_deg` | verified | Published airport reference point. |
| `elevation_m` | verified | 83 ft × 0.3048 = 25.2984 m exactly. |
| `runways[].id`, `ends[].id` | verified | Published runway identifiers. |
| `ends[].latitude_deg`, `longitude_deg` | verified | Published threshold coordinates, 6 decimal degrees. |
| `ends[].elevation_m` | verified | Whole-foot values × 0.3048 exactly (79 → 24.0792, 78 → 23.7744, 75 → 22.86, 77 → 23.4696 m). |
| `ends[].heading_true_deg` | verified | Published true headings, 90 / 270 degrees. |
| `ends[].displaced_threshold_m` | verified | 1007 ft → 306.9336 m; 1013 ft → 308.7624 m; zero where blank. |
| `runways[].length_m`, `width_m` | verified | 12799 ft → 3901.1352 m; 12001 ft → 3657.9048 m; 164 ft → 49.9872 m. |
| `runways[].surface`, `lighted`, `closed` | verified | "ASP" → asphalt; flags copied from source. |
| `taxiways[]` geometry and names | **estimated (derived)** | **Not published by OurAirports.** Hand-approximated centrelines between/parallel to the published thresholds; illustrative only. |
| `terrain.*` | **placeholder / estimated** | Procedural knobs (flat platform + deterministic hills), **not real elevation data**. |
| `notes` | textual | Documents the above limitations inside the dataset itself. |

## Third airport — `lfpg.json` (LFPG / Paris Charles de Gaulle)

| File | Airport | Classification |
|---|---|---|
| `lfpg.json` | LFPG — Charles de Gaulle International Airport, France | mixed, see table below |

**Licence:** same public-domain OurAirports source as KSFO/EGLL —
[Unlicense](https://unlicense.org), provided "AS IS", without warranty.
**Sources retrieved 2026-11-30:** the same `airports.csv` and `runways.csv`
URLs listed above (OurAirports / davidmegginson daily data dump).

### Exact source rows used

`airports.csv`:

```
4185,"LFPG","large_airport","Charles de Gaulle International Airport",49.00896,2.554117,392,"EU","FR","FR-IDF","Paris (Roissy-en-France, Val-d'Oise)","yes","LFPG","CDG","LFPG",,"http://www.aeroportsdeparis.fr/","https://en.wikipedia.org/wiki/Charles_de_Gaulle_Airport","PAR, Aéroport Roissy-Charles de Gaulle, Roissy Airport"
```

`runways.csv` (airport_ref 4185; **four paved runway rows**, in source order):

```
235946,4185,"LFPG",13829,148,"ASP",1,0,"08L",48.99570083618164,2.5527400970458984,338,85,,"26R",48.99879837036133,2.610179901123047,318,265,1969
235945,4185,"LFPG",8858,197,"CON",1,0,"08R",48.99290084838867,2.565659999847412,336,85.1,,"26L",48.99489974975586,2.6024301052093506,316,265.1,
235948,4185,"LFPG",8858,197,"ASP",1,0,"09L",49.02470016479492,2.5248899459838867,378,85.3,,"27R",49.02669906616211,2.561690092086792,392,265.3,
235947,4185,"LFPG",13780,148,"ASP",1,0,"09R",49.020599365234375,2.5130600929260254,370,86,,"27L",49.02370071411133,2.5702900886535645,387,266,1969
```

**Explicit omission (honesty rule).** OurAirports also publishes a fifth row,
`608470,4185,"LFPG",1444,99,"GRASS",0,0,"08H",49.015769,2.558572,,85,,"26H",49.016089,2.564603,,265,`.
It is an unlit grass strip with **no published threshold elevations**, so an
exact verified transcription is impossible. It is deliberately not modelled
instead of inventing elevations; this is recorded in the dataset's `notes`.

### Field-by-field classification (LFPG)

Same vocabulary and "verified = exact transcription + unit conversion, not
survey-grade" meaning as above.

| Field | Classification | Notes |
|---|---|---|
| `icao`, `iata`, `name` | verified | From `airports.csv` (`LFPG`, `CDG`, full name as published). |
| `reference.latitude_deg`, `longitude_deg` | verified | Published airport reference point (49.00896, 2.554117). |
| `elevation_m` | verified | 392 ft × 0.3048 = 119.4816 m exactly. |
| `runways[].id`, `ends[].id` | verified | Published identifiers (`08L/26R`, `08R/26L`, `09L/27R`, `09R/27L`). |
| `ends[].latitude_deg`, `longitude_deg` | verified | Published threshold coordinates, full source precision retained. |
| `ends[].elevation_m` | verified | Whole-foot values × 0.3048 exactly (338 → 103.0224, 318 → 96.9264, 336 → 102.4128, 316 → 96.3168, 378 → 115.2144, 392 → 119.4816, 370 → 112.776, 387 → 117.9576 m). |
| `ends[].heading_true_deg` | verified | Published true headings: **85 / 85.1 / 85.3 / 86** and **265 / 265.1 / 265.3 / 266** degrees. These are not the rounded 80/90/260/270 values in the placeholder UI catalogue. |
| `ends[].displaced_threshold_m` | verified | 1969 ft → 600.1512 m on 26R and 27L; zero where blank. |
| `runways[].length_m`, `width_m` | verified | 13829 ft → 4215.0792 m; 8858 ft → 2699.9184 m (twice); 13780 ft → 4200.144 m. Widths 148 ft → 45.1104 m and 197 ft → 60.0456 m. |
| `runways[].surface`, `lighted`, `closed` | verified | ASP/CON surface codes and flags copied from source. |
| `taxiways[]` geometry and names | **estimated (derived)** | **Not published by OurAirports.** Four hand-approximated centrelines between/parallel to the published thresholds (flat-earth conversion of illustrative lat/lon). Not survey-grade. |
| `terrain.*` | **placeholder / estimated** | Procedural knobs (flat platform + deterministic hills), **not real elevation data**. |
| `notes` | textual | Documents the omission above and the approximations inside the dataset itself. |

## Fourth airport — `extra/ksea.json` (KSEA / Seattle–Tacoma)

| File | Airport | Classification |
|---|---|---|
| `extra/ksea.json` | KSEA — Seattle–Tacoma International Airport, USA | mixed, see table below |

**Licence:** same public-domain OurAirports source as the other airports —
[Unlicense](https://unlicense.org), provided "AS IS", without warranty.
**Sources retrieved 2026-11-30:** the same `airports.csv` and `runways.csv`
URLs listed above.

**Why this file is under `extra/`.** `rust/ui/src/airport.rs` (owned by another
agent) has no KSEA entry, and the Gate H/J auto-discovery tests require a UI
catalogue entry for every top-level `data/airports/<ICAO>.json`. To keep
`cargo test --workspace` green within D2's ownership, the dataset ships under
`data/airports/extra/` and is **embedded** in `rust/world` via
`world::ksea_dataset_json()`; `World::load_airport("KSEA")` resolves it through
that embedded fallback (or via `A320_WORLD_DATA_DIR=data/airports/extra`).
Integration need: the principal should add the UI catalogue entry and move the
two JSON files to `data/airports/` so the auto-discovery gates cover KSEA.

### Exact source rows used

`airports.csv`:

```
3875,"KSEA","large_airport","Seattle–Tacoma International Airport",47.447943,-122.310276,433,"NA","US","US-WA","Seattle","yes","KSEA","SEA","KSEA","SEA","https://www.portseattle.org/sea-tac","https://en.wikipedia.org/wiki/Seattle%E2%80%93Tacoma_International_Airport","Sea-Tac Airport, SeaTac Airport"
```

`runways.csv` (airport_ref 3875; **three paved runway rows**, in source order):

```
254330,3875,"KSEA",9426,150,"PEM",1,0,"16C",47.463799,-122.310997,430,180,,"34C",47.438,-122.310997,363,360,
242182,3875,"KSEA",11901,150,"PEM",1,0,"16L",47.463799,-122.307999,432,180,,"34R",47.431198,-122.307999,347,360,
242181,3875,"KSEA",8500,150,"PEM",1,0,"16R",47.463799,-122.318001,430,180,,"34L",47.440498,-122.318001,363,360,
```

**Explicit omission (honesty rule).** A fourth row,
`302282,3875,"KSEA",,,,1,1,"lower",,,,,,"high",,,,,`, is closed and publishes
no coordinates, elevations or headings. It is not modelled instead of
inventing geometry; this is recorded in the dataset's `notes`.

### Field-by-field classification (KSEA)

| Field | Classification | Notes |
|---|---|---|
| `icao`, `iata`, `name` | verified | From `airports.csv` (`KSEA`, `SEA`, name as published, en dash preserved). |
| `reference.latitude_deg`, `longitude_deg` | verified | Published reference point (47.447943, −122.310276). |
| `elevation_m` | verified | 433 ft × 0.3048 = 131.9784 m exactly. |
| `runways[].id`, `ends[].id` | verified | Published identifiers (`16C/34C`, `16L/34R`, `16R/34L`). |
| `ends[].latitude_deg`, `longitude_deg` | verified | Published threshold coordinates, full source precision retained. |
| `ends[].elevation_m` | verified | Whole-foot values × 0.3048 (430 → 131.064, 363 → 110.6424, 432 → 131.6736, 347 → 105.7656 m). |
| `ends[].heading_true_deg` | verified, normalised | Source publishes 180 / 360; 360 is wrapped to **0** by `world::geo::normalize_heading_deg` to satisfy INTERFACES.md §7 / the [0,360) model invariant. |
| `ends[].displaced_threshold_m` | verified | 0 m (source fields blank). |
| `runways[].length_m`, `width_m` | verified | 9426 ft → 2873.0448 m; 11901 ft → 3627.4248 m; 8500 ft → 2590.8 m; width 150 ft → 45.72 m. |
| `runways[].surface` | verified | `PEM` copied verbatim; `world::model::Surface::from_code` maps it to `Surface::Other("PEM")` (no invented ASP/CON label). |
| `runways[].lighted`, `closed` | verified | Flags copied from source. |
| `taxiways[]` geometry and names | **estimated (derived)** | **Not published by OurAirports.** Four hand-approximated centrelines between/parallel to the published thresholds; illustrative only. |
| `terrain.*` | **placeholder / estimated** | Procedural knobs, **not real elevation data**. |
| `notes` | textual | Documents the omitted closed record and approximations. |

## Shipped-airport catalogue — `catalogue.json` (D2)

| File | Purpose | Classification |
|---|---|---|
| `catalogue.json` | Authoritative catalogue of shipped airports: runway counts, end counts and exact published lengths | **verified** — every value transcribed from `ksfo.json` / `egll.json` / `lfpg.json` / `extra/ksea.json` (same Unlicense source rows), no independent numbers |

The catalogue is the reconciliation source for selection/UI catalogues, which
are hand-written display hints and not authoritative. It records EGLL as
**2 physical runways / 4 threshold ends**, with lengths `3901.1352 m`
(09L/27R) and `3657.9048 m` (09R/27L) — the exact unit-converted OurAirports
values, not the rounded `3902 m` / `3658 m` hints in the placeholder UI
catalogue. `world::AirportCatalogue::validate_against_embedded()` checks every
catalogue value against the base datasets and fails on any drift.

## Accuracy limits / Do NOT use for

Applies to both `ksfo.json` and `egll.json`:

- **Not survey-grade.** No official AIP, FAA/CAA airport diagram, LiDAR or DEM
  was used. Taxiway centrelines and terrain are explicitly approximations.
- Threshold elevations are rounded to whole feet by the source and differ from
  the field elevation by up to ~2.4 m at KSFO and ~2.44 m at EGLL; the
  simulator's terrain uses a perfectly flat platform at the field elevation
  inside each dataset's `platform_radius_m` (6 km at KSFO, 9 km at EGLL), so it
  absorbs that local gradient.
- Do not use these datasets for real navigation, flight planning, performance
  calculations or any safety-critical purpose.
