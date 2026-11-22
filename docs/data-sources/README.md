# Data sources — A320-200 (CFM56-5B4)

This directory holds the provenance and estimation record for the JSON datasets in
`data/aircraft/a320/`.

| File | Purpose |
|---|---|
| `PROVENANCE.md` | Source register (id, title, URL, licence, access date, use, confidence) and the no-proprietary-material statement |
| `PERFORMANCE.md` | Why each estimate exists, its uncertainty range, and which figures must not be called verified |
| `README.md` | This file — how to add sources and keep the records valid |

The datasets themselves:

- `data/aircraft/a320/aircraft.json`
- `data/aircraft/a320/engine_cfm56_5b.json`
- `data/aircraft/a320/starting_configurations.json`

All are `schema_version: 1`. Every numeric entry must be an object:

```json
{
  "value": 122.6,
  "unit": "m2",
  "confidence": "verified" | "estimated" | "placeholder",
  "source": "SRC_AIRBUS_SPEC_SHEET",
  "note": "optional explanation of scope, variant or uncertainty"
}
```

## Adding a new source

1. **Check the licence first.** Acceptable: public regulatory publications (EASA/FAA/UK CAA/
   ANAC/ICAO), open-access research (CC BY), openly licensed datasets (e.g. OpenAP, LGPL-3.0),
   public manufacturer brochures used for factual figures only. Never use AMM/FCOM/AFM/PEP or
   airline-owned documents. If a public document carries a confidentiality notice, record it as
   *cross-check only* and do not take values from it.
2. **Pick a stable id** of the form `SRC_<PUBLISHER>_<SHORT_NAME>`, e.g. `SRC_FAA_TCDS_E37NE`.
   Do not renumber or rename existing ids — downstream JSON references them.
3. **Add one row** to the table in `PROVENANCE.md`: id, exact title, full URL, licence/status,
   access date (UTC `YYYY-MM-DD`), what was used, and confidence. If it was only consulted for
   cross-check, write `cross-check only` in the *Used for* column.
4. **Update the JSON value(s)** that the source supports. Set `confidence: "verified"` only when
   the source actually states that figure for the **A320-200 / CFM56-5B4** configuration (or an
   explicitly named sub-variant). For a different variant, use `estimated` and explain in `note`.
5. **Update `PERFORMANCE.md`**: add the figure to the relevant table, record the uncertainty
   range, and add it to the "must NOT be presented as verified" list if it remains an estimate.
6. **Validate** the JSON and verify all source ids resolve:

   ```sh
   python3 -m json.tool data/aircraft/a320/aircraft.json > /dev/null
   python3 -m json.tool data/aircraft/a320/engine_cfm56_5b.json > /dev/null
   python3 -m json.tool data/aircraft/a320/starting_configurations.json > /dev/null
   ```

   Optionally check that every `"source"` string in the JSON appears as an id in
   `PROVENANCE.md`.

## Keeping provenance valid

- **One source id, one row.** Never reference an id that is not in `PROVENANCE.md`.
- **Never upgrade confidence without a source.** If a number came from the frozen C++ seed, it
  stays `estimated` or `placeholder` until a public source is found and registered.
- **Record the variant.** An A321, A319, A320neo or IAE V2500 figure is not automatically an
  A320-200 CFM56-5B figure.
- **Record the configuration.** Wingspan 34.10 m (wingtip fences) and 35.80 m (sharklets) are
  both correct for different aircraft; MTOW varies by weight variant.
- **Do not edit frozen files.** `cpp/include/a320_ffi.h`, `rust/sim-types/**`, `rust/ffi/**`,
  `rust/app/**`, `Cargo.toml` and `cpp/CMakeLists.txt` belong to AGENT 01. If this dataset
  disagrees with a frozen default (see `track_m` in `PERFORMANCE.md` §5), report it; do not
  "fix" the header.
- **Keep the honesty rule visible.** Anything an end user sees (UI tooltip, telemetry field,
  log line) must inherit the `confidence` label from the JSON; never strip it.

## Known discrepancy to resolve with AGENT 01

`track_m` is 7.59 m in `aircraft.json` (public spec sheets) but 4.7 m in the frozen
`config_defaults()`. The runtime override path is the intended resolution; until it is used,
ground-geomet behaviour may not match the published dataset. `wheelbase_m` (12.64 vs 12.6) is a
harmless rounding difference.
