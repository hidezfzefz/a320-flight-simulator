# Electrical subsystem (Agent 09)

Rust crate `electrical`, owned path `rust/electrical/**`.

Implements a deterministic, dependency-correct A320-like electrical network.
It writes **only** `state.electrical` and reads `state.engines[i].running` plus
`Environment::dt`. All other systems may read the bus voltages published in
`AircraftState::electrical` or call the public accessors `is_powered()` and
`apu_bleed_available()`.

## What is modelled

### Sources
- **Battery (aggregate of the two Ni-Cd batteries).** SOC in `[0, 1]`,
  open-circuit voltage from 20 V (empty) to 28 V (full), internal-resistance
  sag. Discharges under load, charges when an AC source is present. Battery
  voltage and SOC are published as `battery_v` / `battery_soc`.
- **External power (GPU).** `set_external_power(bool)` closes the contactor;
  when available it feeds both AC buses (and therefore both DC buses through
  the TRUs) and charges the battery.
- **APU.** `set_apu_master(bool)` arms it; `set_apu_start(true)` is a momentary
  start request. During the first 12 s the starter draws high battery current
  (220 A, then 40 A). At t = 45 s from the start command the APU generator is
  available (`apu_running`, `apu_gen_on`) and both AC buses are live. Bleed air
  is announced available 5 s later via `apu_bleed_available()`. An EGT *proxy*
  (15 °C → 550 °C → 420 °C running) is exposed through `apu_egt_c()`.
- **Engine IDGs.** `set_gen(i, bool)` arms generator `i`, but it only delivers
  while `state.engines[i].running` is true and no `gen1`/`gen2` failure is set.

### Distribution
- AC BUS 1 / AC BUS 2 at 115 V nominal. Normally fed by GEN 1 / GEN 2.
  External power or the APU generator can feed the whole AC network.
- `set_bus_tie(bool)` closes the bus tie, allowing the live side to backfeed
  the dead side when one generator fails.
- TRU 1 / TRU 2 convert AC BUS 1 / 2 to 28 V DC BUS 1 / 2. The same bus-tie
  control cross-feeds the DC side.
- Battery backs up the DC buses through diode drops. AC ESS is backed by a
  static-inverter approximation; DC ESS prefers DC BUS 1.
- **Load shedding:** when no AC source exists and battery voltage drops below
  23.5 V, non-essential DC BUS 2 is shed (set to 0 V), reducing the discharge
  current. Hysteresis (24.5 V) prevents chatter. Essential buses remain live.

### Failures
`set_failure(kind, bool)` accepts (case-insensitive):
`gen1`/`idg1`, `gen2`/`idg2`, `apu_gen`, `ext_pwr`/`external_power`/`gpu`,
`battery`, `battery_low`/`low_battery`, `apu`, `tru1`, `tru2`, `bus_tie`,
`ac_bus_1`, `ac_bus_2`, `dc_bus_1`, `dc_bus_2`, `ess_bus`. Unknown names are
ignored. `set_battery_soc(f64)` is a diagnostic setter for testing low-voltage
behaviour; it affects only the subsystem's internal energy state.

## Dependency chains
- Cold and dark: charged battery energises DC BUS 1/2, DC ESS and AC ESS
  (inverter) — `is_powered()` is true while the AC main buses read 0 V.
- APU start consumes battery charge; starting is not permitted with a dead
  battery.
- Losing both IDGs leaves battery-backed essential DC (and shed non-essential
  DC) — the aircraft does not go fully dark while the battery lasts.
- Engine generators produce nothing until the corresponding engine is running;
  other systems read `gen_1_on` / `gen_2_on` and the AC bus voltages.

## Fidelity notes and explicit approximations

1. **Estimated, not verified numbers.** All voltages, capacities, currents and
   timings are plausible training-sim values, **not** Airbus-certified data.
   Source: public-domain knowledge of transport-category electrical architecture
   and engineering judgement; classification: *estimated*.
2. **No AC frequency, phase or three-phase modelling.** AC buses are single
   scalar RMS voltages; 400 Hz is implied but not simulated.
3. **Simplified source priority.** EXT PWR has priority over APU GEN, which has
   priority over the IDGs. The real A320 uses per-bus contactor logic and
   automatic bus-tie closing; here cross-feed is driven by the `bus_tie`
   control (mirrored to the DC side).
4. **Aggregated battery.** The two batteries, their contactors and the battery
   charge limiter are modelled as one energy bucket with a linear OCV/SOC curve.
   Ni-Cd voltage behaviour, temperature effects and cell imbalance are ignored.
5. **Linearised loads.** Loads are fixed currents; there is no impedance
   network, no TRU thermal limiting, no current limiting or transient
   protection. Voltage sags only through the lumped battery resistance.
6. **APU model.** Starter load, spool time, EGT and bleed delay are simple
   first-order/smoothstep proxies. There is no RPM state, fuel burn or
   flame-out modelling.
7. **Distribution simplifications.** AC/DC ESS buses, the static inverter, TRUs
   and the DC bus tie are all lumped; neither AC ESS nor DC ESS appears in the
   shared `ElectricalState` (no fields exist), so they are exposed only via
   accessors.
8. **Failures.** Failures are ideal opens; no fault propagation, arcs or
   cascading trips are modelled. `battery_low` clamps battery voltage to near
   empty rather than integrating a real depletion.
9. **Determinism.** Explicit Euler integration on `env.dt` only. No wall clock,
   RNG, global state or I/O. Invalid/non-positive `dt` is treated as zero.
10. **Not modelled:** AC/DC gust locks, GENERATOR FAULT logic, ESS TRU,
    minibus/dc lifetime, external-power plug detection, electrical synoptic
    pages, and any interaction with fuel or hydraulic pumps (those systems
    read our published bus voltages themselves).

## Tests

`cargo test -p electrical` covers: battery-only power, battery discharge,
external power takeover and charging, APU generator availability after spool
plus bleed delay, engine gens gated by engine running, bus-tie restoration
after one gen fails, essential power after losing both gens, load shedding on
low battery voltage, failure application, deterministic repeat, and invalid
`dt` handling.
