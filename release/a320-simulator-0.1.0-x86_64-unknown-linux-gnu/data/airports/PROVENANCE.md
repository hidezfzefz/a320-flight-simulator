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

## Shipped-airport catalogue — `catalogue.json` (D2)

| File | Purpose | Classification |
|---|---|---|
| `catalogue.json` | Authoritative catalogue of shipped airports: runway counts, end counts and exact published lengths | **verified** — every value transcribed from `ksfo.json` / `egll.json` (same Unlicense source rows), no independent numbers |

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
