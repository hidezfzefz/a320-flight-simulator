//! Authoritative catalogue of the airports shipped with the simulator (D2).
//!
//! `data/airports/catalogue.json` is the reconciliation source for runway
//! counts and lengths: every value in it is transcribed from the matching
//! schema_version 1 base dataset in `data/airports/`. The older hand-written
//! selection catalogue in `rust/ui` is a placeholder display list and is *not*
//! authoritative; this module lets the principal check or replace those hints
//! without inventing airport data. Pure data — no rendering, no `AircraftState`.

use crate::json::{self, Json};

/// Embedded copy of `data/airports/catalogue.json` so the parser is
/// self-contained in tests and release binaries.
pub fn catalogue_json() -> &'static str {
    include_str!("../../../data/airports/catalogue.json")
}

/// One physical end of a catalogued runway. Ends are what selection UIs show,
/// so the published threshold id and true heading are carried alongside the
/// runway pair id.
#[derive(Clone, Debug, PartialEq)]
pub struct CatalogueRunwayEnd {
    pub id: String,
    pub heading_true_deg: f64,
}

/// One physical runway in the catalogue. `length_m` is the published full
/// runway length from the base dataset (not the flat-earth distance between
/// the two threshold coordinates).
#[derive(Clone, Debug, PartialEq)]
pub struct CatalogueRunway {
    pub id: String,
    pub length_m: f64,
    pub ends: [CatalogueRunwayEnd; 2],
}

/// One airport's reconciled catalogue entry.
#[derive(Clone, Debug, PartialEq)]
pub struct CatalogueEntry {
    pub icao: String,
    pub name: String,
    pub source_dataset: String,
    /// Number of physical runways (pairs of opposing ends).
    pub runway_count: usize,
    /// Number of threshold ends: `2 * runway_count` for the shipped datasets.
    pub runway_end_count: usize,
    pub runways: Vec<CatalogueRunway>,
    /// Free-text note recording any known discrepancy with display hints.
    pub reconciliation_note: Option<String>,
}

/// The parsed, validated airport catalogue.
#[derive(Clone, Debug, PartialEq)]
pub struct AirportCatalogue {
    pub id: String,
    pub description: String,
    pub licence: String,
    pub entries: Vec<CatalogueEntry>,
}

fn req<'a>(v: &'a Json, key: &str, ctx: &str) -> Result<&'a Json, String> {
    v.get(key).ok_or_else(|| format!("{ctx}: missing field '{key}'"))
}
fn req_str(v: &Json, key: &str, ctx: &str) -> Result<String, String> {
    req(v, key, ctx)?
        .as_str()
        .map(str::to_owned)
        .ok_or_else(|| format!("{ctx}: field '{key}' must be a string"))
}
fn req_f64(v: &Json, key: &str, ctx: &str) -> Result<f64, String> {
    let n = req(v, key, ctx)?
        .as_f64()
        .ok_or_else(|| format!("{ctx}: field '{key}' must be a number"))?;
    if !n.is_finite() {
        return Err(format!("{ctx}: field '{key}' is not finite"));
    }
    Ok(n)
}
fn req_usize(v: &Json, key: &str, ctx: &str) -> Result<usize, String> {
    let n = req_f64(v, key, ctx)?;
    if n < 1.0 || n.fract() != 0.0 || n > usize::MAX as f64 {
        return Err(format!("{ctx}: field '{key}' must be a positive integer"));
    }
    Ok(n as usize)
}
fn req_array<'a>(v: &'a Json, key: &str, ctx: &str) -> Result<&'a [Json], String> {
    req(v, key, ctx)?
        .as_array()
        .ok_or_else(|| format!("{ctx}: field '{key}' must be an array"))
}

fn parse_end(v: &Json, ctx: &str) -> Result<CatalogueRunwayEnd, String> {
    let heading = req_f64(v, "heading_true_deg", ctx)?;
    if !(0.0..360.0).contains(&heading) {
        return Err(format!("{ctx}: heading_true_deg out of range"));
    }
    Ok(CatalogueRunwayEnd {
        id: req_str(v, "id", ctx)?,
        heading_true_deg: heading,
    })
}

fn parse_runway(v: &Json, ctx: &str) -> Result<CatalogueRunway, String> {
    let length_m = req_f64(v, "length_m", ctx)?;
    if length_m <= 0.0 {
        return Err(format!("{ctx}: length_m must be positive"));
    }
    let ends = req_array(v, "ends", ctx)?;
    if ends.len() != 2 {
        return Err(format!("{ctx}: a runway must have exactly two ends"));
    }
    Ok(CatalogueRunway {
        id: req_str(v, "id", ctx)?,
        length_m,
        ends: [parse_end(&ends[0], &format!("{ctx}.ends[0]"))?,
               parse_end(&ends[1], &format!("{ctx}.ends[1]"))?],
    })
}

fn parse_entry(v: &Json, ctx: &str) -> Result<CatalogueEntry, String> {
    let icao = req_str(v, "icao", ctx)?;
    if icao.len() != 4 || !icao.chars().all(|c| c.is_ascii_alphanumeric()) {
        return Err(format!("{ctx}: icao must be four alphanumeric characters"));
    }
    let runway_count = req_usize(v, "runway_count", ctx)?;
    let runway_end_count = req_usize(v, "runway_end_count", ctx)?;
    let runways = req_array(v, "runways", ctx)?
        .iter()
        .enumerate()
        .map(|(i, r)| parse_runway(r, &format!("{ctx}.runways[{i}]")))
        .collect::<Result<Vec<_>, _>>()?;
    if runways.len() != runway_count {
        return Err(format!(
            "{ctx}: runway_count {runway_count} but {} runways listed",
            runways.len()
        ));
    }
    if runway_count * 2 != runway_end_count {
        return Err(format!(
            "{ctx}: runway_end_count {runway_end_count} disagrees with {runway_count} runways"
        ));
    }
    let mut end_ids = std::collections::HashSet::new();
    for r in &runways {
        if !end_ids.insert(r.id.to_ascii_uppercase()) {
            return Err(format!("{ctx}: duplicate runway id '{}'", r.id));
        }
        for end in &r.ends {
            if !end_ids.insert(end.id.to_ascii_uppercase()) {
                return Err(format!("{ctx}: duplicate runway/end id '{}'", end.id));
            }
        }
    }
    Ok(CatalogueEntry {
        icao,
        name: req_str(v, "name", ctx)?,
        source_dataset: req_str(v, "source_dataset", ctx)?,
        runway_count,
        runway_end_count,
        runways,
        reconciliation_note: req(v, "reconciliation_note", ctx)
            .ok()
            .and_then(Json::as_str)
            .map(str::to_owned),
    })
}

impl AirportCatalogue {
    /// Parse and validate a schema_version 1 catalogue document.
    pub fn from_json(text: &str) -> Result<Self, String> {
        let root = json::parse(text)?;
        let version = req_f64(&root, "schema_version", "root")?;
        if (version - 1.0).abs() > f64::EPSILON {
            return Err(format!("unsupported schema_version {version} (expected 1)"));
        }
        let v = req(&root, "catalogue", "root")?;
        let ctx = "catalogue";
        let entries = req_array(v, "entries", ctx)?
            .iter()
            .enumerate()
            .map(|(i, e)| parse_entry(e, &format!("{ctx}.entries[{i}]")))
            .collect::<Result<Vec<_>, _>>()?;
        let mut icaos = std::collections::HashSet::new();
        for entry in &entries {
            if !icaos.insert(entry.icao.to_ascii_uppercase()) {
                return Err(format!("duplicate catalogue ICAO '{}'", entry.icao));
            }
        }
        Ok(Self {
            id: req_str(v, "id", ctx)?,
            description: req_str(v, "description", ctx)?,
            licence: req_str(v, "licence", ctx)?,
            entries,
        })
    }

    /// Parse the embedded shipped catalogue.
    pub fn embedded() -> Result<Self, String> {
        Self::from_json(catalogue_json())
    }

    /// ICAO identifiers in dataset order.
    pub fn icaos(&self) -> Vec<&str> {
        self.entries.iter().map(|e| e.icao.as_str()).collect()
    }

    /// Case-insensitive lookup of one airport's catalogue entry.
    pub fn entry(&self, icao: &str) -> Option<&CatalogueEntry> {
        self.entries
            .iter()
            .find(|e| e.icao.eq_ignore_ascii_case(icao.trim()))
    }

    /// Published full length of a runway, in metres. Accepts either a runway
    /// pair id ("09L/27R") or a single threshold id ("09L"), case-insensitively.
    pub fn runway_length_m(&self, icao: &str, runway_or_end_id: &str) -> Option<f64> {
        let entry = self.entry(icao)?;
        entry.runways.iter()
            .find(|r| {
                r.id.eq_ignore_ascii_case(runway_or_end_id)
                    || r.ends.iter().any(|e| e.id.eq_ignore_ascii_case(runway_or_end_id))
            })
            .map(|r| r.length_m)
    }

    /// Check one entry against a parsed base airport dataset. Every catalogue
    /// value must agree exactly with the shipped dataset it names.
    pub fn validate_entry_against_dataset(
        &self,
        entry: &CatalogueEntry,
        dataset_json: &str,
    ) -> Result<(), String> {
        let airport = crate::parse_airport_document(dataset_json)
            .map_err(|e| format!("{}: base dataset invalid: {e:?}", entry.icao))?;
        if !airport.icao.eq_ignore_ascii_case(&entry.icao) {
            return Err(format!(
                "{}: catalogue ICAO disagrees with dataset {}", entry.icao, airport.icao
            ));
        }
        if airport.name != entry.name {
            return Err(format!(
                "{}: catalogue name '{}' disagrees with dataset '{}'",
                entry.icao, entry.name, airport.name
            ));
        }
        if airport.runways.len() != entry.runway_count {
            return Err(format!(
                "{}: catalogue runway_count {} but dataset has {}",
                entry.icao, entry.runway_count, airport.runways.len()
            ));
        }
        let dataset_ends: usize = airport.runways.iter().map(|r| r.ends().len()).sum();
        if dataset_ends != entry.runway_end_count {
            return Err(format!(
                "{}: catalogue runway_end_count {} but dataset has {}",
                entry.icao, entry.runway_end_count, dataset_ends
            ));
        }
        for (catalogue, source) in entry.runways.iter().zip(airport.runways.iter()) {
            if !catalogue.id.eq_ignore_ascii_case(&source.id) {
                return Err(format!(
                    "{}: catalogue runway '{}' disagrees with dataset '{}'",
                    entry.icao, catalogue.id, source.id
                ));
            }
            if (catalogue.length_m - source.length_m).abs() > 1e-9 {
                return Err(format!(
                    "{}/{}: catalogue length {} m disagrees with dataset {} m",
                    entry.icao, catalogue.id, catalogue.length_m, source.length_m
                ));
            }
            for (c_end, s_end) in catalogue.ends.iter().zip(source.ends().iter()) {
                if !c_end.id.eq_ignore_ascii_case(&s_end.id)
                    || (c_end.heading_true_deg - s_end.heading_true_deg).abs() > 1e-9
                {
                    return Err(format!(
                        "{}/{}: catalogue end {:?} disagrees with dataset '{}'/{:.1}",
                        entry.icao, catalogue.id, c_end, s_end.id, s_end.heading_true_deg
                    ));
                }
            }
        }
        Ok(())
    }

    /// Reconcile every entry against the embedded shipped dataset named by
    /// `source_dataset`. Unknown/non-embedded airports are reported as an error
    /// rather than silently skipped.
    pub fn validate_against_embedded(&self) -> Result<(), String> {
        for entry in &self.entries {
            let text = crate::embedded_airport_json(&entry.icao)?;
            self.validate_entry_against_dataset(entry, text)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn embedded_catalogue_parses_and_reconciles_with_all_datasets() {
        let c = AirportCatalogue::embedded().expect("embedded catalogue");
        assert_eq!(c.id, "shipped_airports_v1");
        assert_eq!(c.icaos(), vec!["KSFO", "EGLL", "LFPG", "KSEA"]);
        assert_eq!(c.entries.len(), 4);
        assert!(c.licence.contains("Unlicense"));
        assert_eq!(AirportCatalogue::from_json(catalogue_json()).unwrap(), c);
        assert_eq!(c.validate_against_embedded(), Ok(()));
    }

    #[test]
    fn egll_entry_matches_shipped_dataset_exactly() {
        let c = AirportCatalogue::embedded().unwrap();
        let e = c.entry("egll").expect("EGLL entry");
        assert_eq!(e.icao, "EGLL");
        assert_eq!(e.name, "London Heathrow Airport");
        assert_eq!(e.source_dataset, "data/airports/egll.json");
        // Two physical runways, four threshold ends (not four runways).
        assert_eq!(e.runway_count, 2);
        assert_eq!(e.runway_end_count, 4);
        assert_eq!(e.runways.len(), 2);
        let pairs: Vec<(&str, f64)> = e.runways.iter()
            .map(|r| (r.id.as_str(), r.length_m))
            .collect();
        assert_eq!(pairs, vec![("09L/27R", 3901.1352), ("09R/27L", 3657.9048)]);
        let ends: Vec<(&str, f64)> = e.runways.iter()
            .flat_map(|r| r.ends.iter().map(|x| (x.id.as_str(), x.heading_true_deg)))
            .collect();
        assert_eq!(ends, vec![
            ("09L", 90.0), ("27R", 270.0), ("09R", 90.0), ("27L", 270.0)
        ]);
        assert_eq!(c.runway_length_m("EGLL", "09L"), Some(3901.1352));
        assert_eq!(c.runway_length_m("egll", "27R"), Some(3901.1352));
        assert_eq!(c.runway_length_m("EGLL", "09R/27L"), Some(3657.9048));
        assert_eq!(c.runway_length_m("EGLL", "99L"), None);
        assert!(e.reconciliation_note.as_deref().unwrap_or("").contains("3901.1352"));
    }

    #[test]
    fn ksfo_entry_matches_shipped_dataset_exactly() {
        let c = AirportCatalogue::embedded().unwrap();
        let e = c.entry("KSFO").expect("KSFO entry");
        assert_eq!(e.runway_count, 4);
        assert_eq!(e.runway_end_count, 8);
        let lengths: Vec<f64> = e.runways.iter().map(|r| r.length_m).collect();
        assert_eq!(lengths, vec![3617.976, 3468.9288, 2331.72, 2639.568]);
    }

    #[test]
    fn lfpg_entry_matches_shipped_dataset_exactly() {
        let c = AirportCatalogue::embedded().unwrap();
        let e = c.entry("lfpg").expect("LFPG entry");
        assert_eq!(e.icao, "LFPG");
        assert_eq!(e.name, "Charles de Gaulle International Airport");
        assert_eq!(e.source_dataset, "data/airports/lfpg.json");
        assert_eq!(e.runway_count, 4);
        assert_eq!(e.runway_end_count, 8);
        let lengths: Vec<f64> = e.runways.iter().map(|r| r.length_m).collect();
        assert_eq!(lengths, vec![4215.0792, 2699.9184, 2699.9184, 4200.144]);
        assert_eq!(c.runway_length_m("LFPG", "08L"), Some(4215.0792));
        assert_eq!(c.runway_length_m("LFPG", "27L"), Some(4200.144));
        assert!(e.reconciliation_note.as_deref().unwrap_or("").contains("265-266"));
    }

    #[test]
    fn ksea_entry_matches_shipped_dataset_exactly() {
        let c = AirportCatalogue::embedded().unwrap();
        let e = c.entry("KSEA").expect("KSEA entry");
        assert_eq!(e.icao, "KSEA");
        assert_eq!(e.name, "Seattle–Tacoma International Airport");
        assert_eq!(e.source_dataset, "data/airports/extra/ksea.json");
        assert_eq!(e.runway_count, 3);
        assert_eq!(e.runway_end_count, 6);
        let lengths: Vec<f64> = e.runways.iter().map(|r| r.length_m).collect();
        assert_eq!(lengths, vec![2873.0448, 3627.4248, 2590.8]);
        assert_eq!(c.runway_length_m("KSEA", "16C"), Some(2873.0448));
        assert_eq!(c.runway_length_m("KSEA", "34L"), Some(2590.8));
        assert!(e.reconciliation_note.as_deref().unwrap_or("").contains("UI catalogue"));
    }

    #[test]
    fn catalogued_lengths_are_exactly_the_dataset_lengths() {
        // Guard against a future "helpful" rounding of the published values
        // (the UI placeholder hints round EGLL to 3902 m / 3658 m).
        let c = AirportCatalogue::embedded().unwrap();
        for entry in &c.entries {
            let text = crate::embedded_airport_json(&entry.icao).unwrap();
            let airport = crate::parse_airport_document(text).unwrap();
            for (c_runway, source) in entry.runways.iter().zip(airport.runways.iter()) {
                assert_eq!(c_runway.length_m.to_bits(), source.length_m.to_bits());
            }
        }
    }

    #[test]
    fn malformed_documents_are_rejected() {
        let base = catalogue_json();
        assert!(AirportCatalogue::from_json("{}").is_err());
        assert!(AirportCatalogue::from_json("not json").is_err());
        assert!(AirportCatalogue::from_json(
            &base.replace("\"schema_version\": 1", "\"schema_version\": 2")
        ).is_err());
        assert!(AirportCatalogue::from_json(
            &base.replace("\"runway_count\": 2", "\"runway_count\": 3")
        ).is_err());
        assert!(AirportCatalogue::from_json(
            &base.replace("\"heading_true_deg\": 270.0", "\"heading_true_deg\": 999.0")
        ).is_err());
        // A catalogue entry whose lengths disagree with the dataset must fail
        // reconciliation even though the document itself is well formed.
        let drifted = AirportCatalogue::from_json(
            &base.replace("\"length_m\": 3901.1352", "\"length_m\": 3902.0")
        ).expect("well-formed document");
        assert!(drifted.validate_against_embedded().is_err());
    }
}
