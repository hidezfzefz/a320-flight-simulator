# Performance data — estimates, derivations and limits of validity

Companion to [PROVENANCE.md](PROVENANCE.md). This file explains **why** each number in
`data/aircraft/a320/*.json` has its confidence label, gives uncertainty ranges where they can
be defended, and lists the figures that must never be shown to a user as "verified A320 data".

> This is a hobby/research simulation dataset. Nothing here is approved for flight planning,
> training, or operational use. Certified values for a specific airframe live only in that
> operator's approved manuals.

## 1. Geometry and masses — `aircraft.json`

| Field | Value | Confidence | Basis and uncertainty |
|---|---|---|---|
| `mass_empty_kg` | 42,100 kg | verified | Public sources agree on ≈42.1–42.6 t OEW. Spread ±500 kg reflects cabin/layout and engine variant. 42,100 kg matches the airlines-inform spec and the frozen default; Airbus-derived spec sheets quote ≈42.4 t. |
| `mass_max_takeoff_kg` | 77,000 kg | verified | A high-weight A320-200 option (public spec sheets and Airliners.net). Standard is 73,500 kg; other options 75,500 kg and 78,000 kg. **Not a single universal A320 MTOW** — always state the weight variant. |
| `wing_area_m2` | 122.6 m² | verified | Airbus-derived spec sheet. Wikipedia quotes 122.4 m², OpenAP 124 m². ±1.5% reference-area ambiguity. |
| `wing_span_m` | 34.1 m | verified | Geometric span with wingtip fences. Sharklet aircraft are 35.80 m — a different configuration. Do not mix. |
| `mac_m` | 4.19 m | verified | OpenAP publishes 4.1935 m. Geometric estimates from root/tip chords give 4.2–4.4 m. ±5% uncertainty. |
| `wheelbase_m` | 12.64 m | verified | Public spec sheets list 12.64 m; frozen C++ default is rounded to 12.6 m. |
| `track_m` | 7.59 m | verified | Public spec sheets list 7.59 m main-gear track. The earlier C++ seed value of 4.7 m was corrected to 7.59 m by AGENT 04. |
| `gear_height_m` | 2.45 m | **placeholder** | "Gear compression reference" in the frozen header; no published equivalent. A model tuning constant, not a measured A320 dimension. |

## 2. Certified engine limits — `engine_cfm56_5b.json`

All values below come from public Type Certificate Data Sheets (EASA E.003, UK CAA
UK.TC.E.00105, ANAC EM-9604-03).

| Field | Value | Confidence | Notes |
|---|---|---|---|
| `n1_max_percent` / `n1_rated_rpm` | 104% / 5,000 rpm | verified | 5,200 rpm is the certified 104% limit; 100% is derived by division. |
| `n2_max_percent` / `n2_rated_rpm` | 105% / ≈14,460 rpm | verified | 15,183 rpm is the certified 105% limit; 100% is derived. |
| `n2_min_idle_percent` | 58.8% | verified | Non-adjustable ECU in-flight idle floor (8,500 rpm). Ground idle is higher and is **not** certified. |
| `egt_takeoff_max_c` | 950 °C | verified | Indicated, non-P variants (incl. -5B4), 5 min. /P and /3 variants: 940 °C indicated. Actual EGT may be 10 °C lower. |
| `egt_max_continuous_c` | 915 °C | verified | Indicated, non-P; /P variants 905 °C. |
| `egt_start_max_c` | 725 °C | verified | Ground start, all -5B variants. |
| `egt_inflight_start_max_c` | 850 °C | verified | Applies to /P, /2P, /3 variants; not to early non-P engines. |
| `oil_pressure_min_psi` | 13 psid | verified | Momentary below-minimum allowed only in negative-g for ≤10 s. |
| `thrust_takeoff_sl_n` | 120,000 N | verified | CFM56-5B4 rating 27,000 lbf static SL, ISA. The -5B family ranges 96–147 kN — do not apply this value to A321/A319 variants. |
| `tsfc_takeoff_g_per_kn_s` | 9.7 | verified | Published range 9.25–10.02; use the range for uncertainty (±4%). |
| `tsfc_cruise_g_per_kn_s` | 15.4 | verified | 15.438 from TU München; Wikipedia gives 15.4 for -5B4. ±2% for operating-point dependence. |

## 3. Derived / estimated values and their uncertainty

### `cl_alpha` = 4.9 rad⁻¹ — **estimated** (`SRC_DERIVED`)

Finite-wing correction to the thin-airfoil slope:

```
a = a0 / (1 + a0 / (pi * e * AR)),  a0 ≈ 2*pi /rad,  e ≈ 0.80,  AR ≈ 9.5–10.3
```

gives 4.9–5.1 rad⁻¹. The frozen seed 4.9 is retained. **Uncertainty:** ±10%; compressibility
and Reynolds effects are not modelled. Not an Airbus figure.

### `cd0` = 0.022 — **estimated** (`SRC_SEED`)

OpenAP's open-source drag polar uses `cd0 = 0.018` for its A320 clean model and `k = 0.039`.
The seed value 0.022 is within the plausible band 0.018–0.024. Real `cd0` varies with Reynolds
number, Mach number and configuration. **Do not present either value as an Airbus-published
number.** If matching OpenAP cruise performance matters more than matching the frozen seed,
override `cd0` at runtime to 0.018 and adjust `oswald_efficiency`/induced drag consistently.

### `oswald_efficiency` = 0.80 — **verified** (`SRC_OPENAP`)

OpenAP `e = 0.799`; independent literature gives 0.783 for the A320. This is a
*type-representative* efficiency factor from open models, not an airframe-specific measurement.
**Uncertainty:** ±0.04.

### `cl_max_clean` = 1.35 — **estimated** (`SRC_SEED`)

Open-source OpenVSP geometry study quotes `ClMax ≈ 1.60`; published values depend strongly on
wing reference area, Reynolds number and high-lift definition. Plausible band **1.3–1.6**.
Do not treat either number as verified; this is the single most uncertain aerodynamic input.

### `cl_max_landing` = 2.10 — **estimated** (`SRC_SEED`)

Full-flap/slat, gear-down maximum lift coefficient. No public A320 source found. Typical
transport-aircraft band **2.0–2.4**. Not verified.

### `stall_alpha_deg` = 15.0° — **estimated** (`SRC_SEED`)

Consistent with `cl_max_clean / cl_alpha ≈ 15–16°` before adding the zero-lift angle offset.
Real clean stall onset depends on `cg`, contamination and pitch rate. Band **14–17°**. Not verified.

### `engine_spool_time_s` / `spool_time_constant_s` = 1.2 s — **estimated** (`SRC_SEED`)

First-order response time constants used by the integrator. CFM56 FADEC acceleration schedules
are not publicly published. Band **0.8–2.0 s** depending on N1 vs N2 and operating point. A
single time constant is a deliberate simplification of a two-spool system. Not verified.

### `fuel_flow_takeoff_kg_s` = 1.16 kg/s — **estimated** (`SRC_DERIVED`)

`9.7 g/(kN·s) × 120 kN = 1.164 kg/s` per engine. TSFC is verified; the multiplication is our
derivation at a single operating point. Band **1.1–1.2 kg/s**. Not a measured A320 value.

### `fuel_flow_cruise_kg_s` = 0.29 kg/s — **estimated** (`SRC_DERIVED`)

`15.4 g/(kN·s) × ~18.5 kN` required cruise thrust. OpenAP's `FuelFlow.enroute(60000, 250,
30000)` example returns ≈0.785 kg/s **for both engines** (≈0.39 kg/s each), so the defensible
band is **0.29–0.40 kg/s per engine**. The thrust estimate itself depends on `cd0`, `e` and
cruise mass. Not verified.

### `n1_ground_idle_percent` = 20% — **estimated** (`SRC_ESTIMATE`)

Ground idle is not in the TCDS. Typical CFM56-5B ground idle N1 ≈20–25% depending on bleed and
electrical extraction. Band **18–25%**. Not verified.

## 4. Starting configurations — `starting_configurations.json`

All four presets are **authored engineering states**, not recorded A320 flights. They are
chosen to be internally consistent with `aircraft.json` and `engine_cfm56_5b.json`.

- `cold_and_dark`: zero everything; EGT set to ISA sea-level ambient 15 °C. Engines not running,
  no buses powered, parking brake set.
- `powered`: same mechanical state but battery + APU + main buses energised; engines still off.
- `ready_for_takeoff`: engines at idle (N1 20% estimated, N2 at certified 58.8% floor), 65 t
  representative mass, gear down, parking brake released. Idle EGT/thrust/fuel flow are estimates.
- `in_flight`: 10,000 m, 230 m/s (≈Mach 0.78, consistent with published A320 cruise Mach),
  clean, gear up, 62 t. N1/N2/EGT/thrust are estimated cruise values; **NED altitude is
  negative z** because the FFI uses z-down.

Every value whose source is `SRC_PRESET` is estimated. Only the N2 idle floor in that file is
marked verified because it reproduces a certified TCDS limit.

## 5. Figures that must NOT be presented as verified

The following must be labelled as estimates, approximations or placeholders in any UI,
telemetry export, log or documentation derived from this dataset:

1. `cd0` (either 0.022 or OpenAP's 0.018) — estimate / open-model value.
2. `cl_alpha`, `cl_max_clean`, `cl_max_landing`, `stall_alpha_deg` — estimates.
3. `engine_spool_time_s` and `spool_time_constant_s` — estimates; not a certified FADEC schedule.
4. `gear_height_m` — **placeholder**, model-internal reference only.
5. All fuel flows (`fuel_flow_takeoff_kg_s`, `fuel_flow_cruise_kg_s`, preset values) — derived
   estimates, even though the TSFC inputs are verified.
6. All preset engine operating points except the 58.8% N2 floor.
7. `mass_empty_kg` and `mass_max_takeoff_kg` are verified *as representative published figures*,
   but **must not** be described as "the" empty weight or MTOW of every A320-200. State the
   weight variant and configuration.
8. `wing_span_m` = 34.1 m applies to wingtip-fence aircraft only; sharklets give 35.8 m.
9. `track_m` = 7.59 m originally conflicted with the C++ seed (4.7 m). AGENT 04 corrected the
   C++ default to 7.59 m; dataset and runtime defaults now agree (verified via
   `a320_config_default()`).
10. EGT figures are **indicated** limits for specific sub-variants; showing a single "A320
    redline" without naming the variant is misleading.

## 6. Deliberate gaps (no acceptable public source found)

- Certified spool-up / spool-down time constants for CFM56-5B.
- Full lift and drag polars as a function of flap/slat/spoiler setting (proprietary).
- Airframe-specific OEW/CG envelope for a given serial number.
- Ground-idle N1/N2/EGT schedule and idle thrust.
- In-flight start envelope beyond the single 850 °C EGT limit.
- Detailed FADEC transient fuel-flow behaviour (light-off, acceleration, deceleration).

These gaps are filled with the transparent approximations documented above; none is presented
as a verified A320 figure.
