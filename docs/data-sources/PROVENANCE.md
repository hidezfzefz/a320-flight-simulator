# Data Provenance — A320-200 (CFM56-5B4)

**Compiled:** 2026-11-22 · **Scope:** `data/aircraft/a320/**` · **Schema version:** 1

Every numeric value in the three JSON files is an object of the form
`{"value": ..., "unit": ..., "confidence": "verified"|"estimated"|"placeholder", "source": "<id>"}`.
`verified` means the figure appears in a citable public source listed below; it does **not**
mean the figure is approved for an individual airframe or for operational use. `estimated`
means an engineering approximation; `placeholder` means a model-internal reference with no
published counterpart. See [PERFORMANCE.md](PERFORMANCE.md) for the reasoning and uncertainties.

## Explicit statement on proprietary material

**No proprietary, confidential or operator-restricted Airbus documentation was used.** In
particular, no Airbus *Aircraft Maintenance Manual (AMM)*, *Airplane Flight Manual (AFM)*,
*Flight Crew Operating Manual (FCOM)*, *Performance Engineering Program (PEP)* tables, customer
customisation data, or airline-owned documents were accessed, copied or relied upon. Only
freely published material was consulted: public regulatory Type Certificate Data Sheets,
public Airbus brochures and airport-planning postings, public specification sheets, open-access
research, openly licensed open-source flight-simulation data, and general-reference encyclopaedia
pages. Where a public Airbus document carries a copyright/confidentiality notice, it is listed
below **for cross-check only and is not the source of any value in the JSON files**; no
substantial text from it was reproduced. The simulator's own frozen seed estimates are recorded
as `SRC_SEED` and are labelled `estimated`/`placeholder`.

## Source register

| ID | Title | URL | Licence / status | Access date | Used for | Confidence |
|---|---|---|---|---|---|---|
| `SRC_AIRLINERS_NET` | Airbus A320 — Airliners.net aircraft data | https://www.airliners.net/aircraft-data/airbus-a320/23 | © Airliners.net; public reference page, factual figures only | 2026-11-22 | MTOW 77,000 kg option, OEW 42,175 kg (CFM56), span 34.09 m, wing area 122.6 m², CFM56-5B4 = 120 kN | verified |
| `SRC_AIRLINES_INFORM` | Airbus A320 commercial aircraft — specifications | https://www.airlines-inform.com/commercial-aircraft/airbus-a320.html | © airlines-inform; public spec page, factual figures only | 2026-11-22 | OEW 42,100 kg (value used), wing area 122.4 m², MZFW range | verified |
| `SRC_AIRBUS_SPEC_SHEET` | Aircraft Family — A320 Specifications (Airbus-derived specification sheet, 2007) | https://www.aviation-broker.com/fileadmin/user_upload/flugzeuge/airliner/airbus_a320/Aircraft_Family_A320_Specifications.pdf | © Airbus / hosted copy; public specification sheet, factual figures only | 2026-11-22 | Wing area 122.6 m², geometric span 34.10 m, wheelbase 12.64 m, wheel track 7.59 m, typical OEW 42.4 t, MTOW options | verified |
| `SRC_AIRBUS_FACTS` | Airbus A320 Family — Facts and Figures (public brochure) | https://mediaassets.airbus.com/pm_38_940_940407-y313u8m7uk.pdf | © Airbus; public marketing brochure | 2026-11-22 | Cross-check of MTOW (78 t published) and span configuration dependence (35.80 m sharklet) | cross-check only |
| `SRC_AIRBUS_AC` | A320 Aircraft Characteristics — Airport and Maintenance Planning | https://www.aircraft.airbus.com/sites/g/files/jlcbta126/files/2025-07/AC_A320_20250715.pdf | © Airbus; publicly posted airport-planning document, some revisions carry a confidentiality notice | 2026-11-22 | Cross-check of weight variants incl. 77,000 kg MTOW (WV007) and gear footprint; **not a value source** | cross-check only |
| `SRC_WIKI_A320` | Airbus A320 family — Wikipedia | https://en.wikipedia.org/wiki/Airbus_A320_family | CC BY-SA 4.0 | 2026-11-22 | Span 34.10 m / 35.8 m sharklet, wing area 122.4 m², OEW 42.6 t, cruise Mach 0.78 | verified / cross-check |
| `SRC_WIKI_CFM56` | CFM International CFM56 — Wikipedia | https://en.wikipedia.org/wiki/CFM_International_CFM56 | CC BY-SA 4.0 | 2026-11-22 | CFM56-5B4 27,000 lbf / 120 kN, takeoff TSFC 9.25–10.02 g/(kN·s), cruise TSFC 15.4 g/(kN·s) | verified |
| `SRC_EASA_TCDS_ENGINE` | EASA TCDS E.003 — CFM56-5B and CFM56-5C series engines, Issue 06 | https://www.easa.europa.eu/en/downloads/7797/en | © EASA; public regulatory document, all rights reserved, factual values only | 2026-11-22 | EGT takeoff 950 °C, max continuous 915 °C, start 725 °C, thrust ratings | verified |
| `SRC_UK_CAA_TCDS` | UK CAA TCDS UK.TC.E.00105 — CFM56-5B/-5C engines | https://www.caa.co.uk/Documents/Download/3939/984aa08e-5352-4da9-824b-309ec7cec37d/3542 | "OFFICIAL — Public", cleared for unrestricted distribution | 2026-11-22 | EGT table incl. in-flight start 850 °C, /P limits 940/905 °C | verified |
| `SRC_ANAC_TCDS` | ANAC Type Certificate Data Sheet EM-9604-03 — CFM56-5 series | https://sistemas.anac.gov.br/Certificacao/Produtos/Espec/EM-9604-03i.pdf | Brazilian ANAC public TCDS | 2026-11-22 | N1 max 5,200 rpm (104%), N2 max 15,183 rpm (105%), min in-flight idle N2 58.8% / 8,500 rpm, min oil pressure 13 psid | verified |
| `SRC_TUM_THESIS` | Integration of turbofan engines into preliminary design (TU München, 2015) | https://mediatum.ub.tum.de/doc/1283437/1283437.pdf | University repository; author copyright, factual table value only | 2026-11-22 | CFM56-5B4 cruise SFC 15.438 g/(kN·s) | verified |
| `SRC_OPENAP` | OpenAP aircraft data — `openap/data/aircraft/a320.yml` | https://raw.githubusercontent.com/TUDelft-CNS-ATM/openap/master/openap/data/aircraft/a320.yml | LGPL-3.0 (LICENSE confirmed at repo root) | 2026-11-22 | MAC 4.1935 m, Oswald factor 0.799, drag polar cd0 0.018 / k 0.039, OEW 42,600 kg, fuel coefficient | verified |
| `SRC_OPENAP_PAPER` | OpenAP: An Open-Source Aircraft Performance Model (MDPI Aerospace, 2020) | https://www.mdpi.com/2226-4310/7/8/104 | Open access (MDPI, CC BY 4.0) | 2026-11-22 | Drag-polar / Oswald-factor methodology, A320 applicability | methodology |
| `SRC_NITA_SCHOLZ` | Estimating the Oswald Factor from Basic Aircraft Geometrical Parameters (Nita & Scholz, 2012) | https://www.fzt.haw-hamburg.de/pers/Scholz/OPerA/OPerA_PUB_DLRK_12-09-10.pdf | Conference paper; author copyright, single tabulated value | 2026-11-22 | Independent A320 Oswald factor e = 0.783 | cross-check |
| `SRC_OPENVSP` | A320 computational aerodynamics using OpenVSP (Zaretto, 2018) | http://zaretto.com/content/a320-computational-aerodynamics-using-openvsp | Open project article | 2026-11-22 | Independent clean ClMax ~1.60 (geometry-study dependent) | cross-check only |
| `SRC_AIRCRAFT_COMMERCE` | CFM56-5A/5B series specifications & Owner's/Operator's Guide (Aircraft Commerce, 2007) | https://www.aircraft-commerce.com/wp-content/uploads/aircraft-commerce-docs/Aircraft%20guides/CFM56-5A-5B/ISSUE%2050-CFM56-5A-5B%20SPECS.pdf | Commercial publication, public PDF | 2026-11-22 | -5B variant thrust ratings and EGT red lines | cross-check only |
| `SRC_FLIGHTGEAR_A320` | legoboyvdlp/A320-family (open-source FlightGear A320) | https://github.com/legoboyvdlp/A320-family | GPL-2.0 | 2026-11-22 | Confirmation that A320-214 = CFM56 variant; no numeric values used | cross-check only |
| `SRC_SEED` | `cpp/include/a320_ffi.h` + `config_defaults()` in `cpp/flight_dynamics/src/flight_model.cpp` | (project-internal frozen contract, not edited) | Project source | 2026-11-22 | Frozen seed estimates for cd0, CL/stall values, spool time, gear height, track | estimated / placeholder |
| `SRC_DERIVED` | Engineering derivation from cited sources | See PERFORMANCE.md | Internal | 2026-11-22 | cl_alpha, TSFC × thrust fuel flows, cruise thrust | estimated |
| `SRC_ESTIMATE` | Internal engineering estimate | See PERFORMANCE.md | Internal | 2026-11-22 | Ground-idle N1 (not in TCDS) | estimated |
| `SRC_PRESET` | Authored simulator presets | `data/aircraft/a320/starting_configurations.json` | Internal | 2026-11-22 | Cold-and-dark, powered, ready-for-takeoff and in-flight operating points | estimated (verified where annotated) |

## Source-selection rules applied

1. Prefer regulator-published data (EASA, UK CAA, ANAC TCDS) for certified limits.
2. Prefer openly licensed datasets (OpenAP, LGPL-3.0) for aerodynamic coefficients.
3. Use public brochures/specification sheets for geometry and mass, and record when the
   published figure is configuration-dependent.
4. Where no public source exists, retain the frozen seed value and label it `estimated` or
   `placeholder` — never `verified`.
5. Do not treat a value from a different aircraft variant (e.g. A320neo, A321, IAE V2500) as
   verified for the A320-200 CFM56-5B4.
