# Provenance — `data/navigation/`

## Dataset: `sample_navigation_database.json`

| Item | Value |
|---|---|
| File | `sample_navigation_database.json` (`schema_version: 1`) |
| Classification | **demonstration-only** — `estimated`/`placeholder` classification applies to derived fields below; the source positions are public-domain but *not verified* by this project |
| Purpose | Unit tests and UI development only. **Never use for real navigation, flight planning or operational guidance.** |
| Source | OurAirports open database, `https://ourairports.com/data/` |
| Raw data | `https://raw.githubusercontent.com/davidmegginson/ourairports-data/main/{airports,runways,navaids}.csv` |
| Licence | **Public Domain**. The OurAirports "Terms of use" page states: "All data is released to the Public Domain, and comes with no guarantee of accuracy or fitness for use." (<https://ourairports.com/data/>) |
| Snapshot | Downloaded 2026-11-22 from the `main` branch; upstream files are updated nightly, so these values are a point-in-time copy. |
| Attribution | Credit to OurAirports and its contributors is appreciated but not required by the licence. |

### What was taken, and how it was transformed

* **Airports** — `LFPG` (Charles de Gaulle) and `LFPN` (Toussus-le-Noble):
  `ident`, `icao_code`, `name`, `latitude_deg`, `longitude_deg` copied verbatim
  from `airports.csv`. `elevation_m` is `elevation_ft × 0.3048`
  (exact unit conversion).
* **Runways** — the four paved LFPG runways and two LFPN runways from
  `runways.csv` whose threshold elevations were present in the source.
  `length_m`, `width_m`, `elevation_m` and `displaced_threshold_m` are exact
  foot-to-metre conversions of the source `_ft` values; `heading_true_deg`,
  coordinates, surface and end identifiers are copied verbatim. Runway rows
  with missing elevation values were deliberately excluded rather than
  guessed.
* **Waypoints** — five demonstration waypoints: the two airport reference
  points plus three navaid positions (`CGN`, `PGS`, `TSU`). These are copies
  of public-domain source coordinates, relabelled as waypoints for exercising
  route logic; they are **not** an official route or procedure.
* **Navaids** — six VOR/VOR-DME/NDB records copied from `navaids.csv` with
  `frequency_khz`, coordinates, `elevation_m`, `magnetic_variation_deg`,
  `has_dme` and `associated_airport` preserved (feet converted to metres).
  Navaid identifiers are not globally unique; the database API returns all
  matches for a given ident.

### Explicit gaps / approximations

* **No ILS data is included.** OurAirports' `navaids.csv` does not contain
  ILS/localizer records. The Rust data model and JSON schema can load
  `"type": "ILS"`, but no ILS record is supplied here because none could be
  taken from the cited public-domain source. No ILS frequencies, courses or
  thresholds have been fabricated.
* No official en-route fixes, SIDs, STARs, approaches, magnetic variation
  models or current NOTAMs are included.
* Coordinates are published airport/navaid reference positions, not surveyed
  runway threshold coordinates with a stated datum beyond the source's
  WGS84-style latitude/longitude; treat all derived distances as approximate.
* The loader interprets elevations/heights as heights above the WGS84
  ellipsoid. OurAirports does not publish a height datum per record, so this
  is an **assumption** of this simulator, not a verified property of the data.
* Heading values from `runways.csv` are true headings as labelled by the
  source; the navigation code works in true bearings only.

### Licensing note

The Rust code in `rust/navigation/` is MIT licensed by the workspace
(`Cargo.toml`). The dataset is separate: it consists of public-domain facts
copied from OurAirports, with unit conversions. It carries no additional
restrictions, but it also carries no accuracy guarantee.
