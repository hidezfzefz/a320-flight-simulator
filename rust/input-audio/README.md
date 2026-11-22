# input-audio

Input mapping and sound-event plumbing for the A320 simulator. Owned by AGENT 18.

**Fidelity statement: this crate contains no real input device access and no
audio playback.** It is an event/mapping/mixer architecture plus a recording
null backend. There are **no audio files, no sound samples, no decoder and no
OS audio device** anywhere in this crate. `NullAudio` records `SoundEvent`s in
memory so tests and headless runs can verify the event flow; it produces no
sound. Any claim that audio playback works in this crate would be false.

## What is implemented

- `Action` / `InputSource` / `Binding`: extensible, serialisable mapping model.
- `InputMapper`: deterministic mapping of caller-supplied raw axes, buttons and
  keys into an abstract `ControlState`; supports deadzone, inversion, scale,
  calibration curves, edge-triggered discrete actions and hold-to-move keys.
- `ControlState`: sidestick pitch/roll, rudder, two throttles, two brakes and
  discrete flags (gear/flaps requests, parking brake, AP, view, pause, engine
  start/stop, reset). One-shot flags are cleared with `clear_edges()`.
- Audio event pipeline: `SoundEvent`, `AudioMixer`, `AudioEventQueue`,
  `AudioSystem` (state-transition → event generation) and `NullAudio` (records
  events for tests).
- `InputAudio`: subsystem facade implementing `sim_types::Subsystem`; reads
  `AircraftState` but never writes it.
- `#![forbid(unsafe_code)]`, `std`-only, no new dependencies, no global mutable
  state, no randomness, no wall-clock reads.

## Default keyboard layout

| Action | Key |
|---|---|
| Pitch up / down | `W` / `S` |
| Roll left / right | `A` / `D` |
| Rudder left / right | `Q` / `E` |
| Throttle 1 up / down | `T` / `G` |
| Throttle 2 up / down | `Y` / `H` |
| Brake | `B` |
| Parking brake (toggle) | `P` |
| Gear up / down | `U` / `J` |
| Flaps up / down | `I` / `K` |
| Autopilot toggle | `M` |
| Next view | `V` |
| Pause (toggle) | `Space` |
| Engine start / stop | `C` / `X` |
| Reset | `R` |

`InputMapper::joystick_layout()` adds optional joystick axes/buttons. Axis
indices in the flat slice passed to `apply_raw` are: `[0]` mouse X, `[1]` mouse
Y, `[2 + i]` joystick axis `i` (`MOUSE_AXIS_COUNT = 2`). Apply
`AxisCalibration::apply` in the caller before passing raw device values, or use
`InputMapper::apply_throttle_axis` for a direct unipolar throttle axis.

### Approximations (explicit)

- Keyboard axes are **digital**: a held key gives full deflection (±1) and
  release recentres to 0. The A320 sidestick is spring-loaded and analogue;
  this is a usability approximation, not a model of sidestick force feedback.
- Throttle keys are rate-based (`THROTTLE_RATE_PER_S = 0.6` of full travel per
  second). `apply_raw` assumes a nominal 60 Hz call rate (`NOMINAL_DT`);
  `apply_raw_with_dt` accepts the real dt when known.
- `deadzone(v, w)` rescales the surviving range to [-1, 1]. `exponential(v, c)`
  is `(1-c)*v + c*v^3`, monotonic for `c` in [0, 1]. `calibrate_throttle` uses
  a linear/quadratic blend; all curves are shaped for controllability, not
  taken from A320 flight-test data.
- `AudioSystem` event thresholds (stall ~16° AoA, overspeed ~360 kt, wind
  40 kt) are **placeholder UI cues**, not certified alert logic or aircraft
  limitations. Warning/caution events are placeholders until the real warning
  system defines bit meanings.

## JSON mapping format

Schema version 1, per `docs/architecture/INTERFACES.md` §7:

```json
{
  "schema_version": 1,
  "bindings": [
    { "source": "key:w", "action": "pitch_up", "scale": 1.0,
      "invert": false, "deadzone": 0.0 },
    { "source": "joystick_axis:0", "action": "roll_right",
      "scale": 1.0, "invert": false, "deadzone": 0.05 }
  ]
}
```

`InputMapper::from_json_str` / `load_from_json_str` parse this;
`InputMapper::to_json_str` serialises it losslessly. Source spellings are
`key:<char>` (`key:space`, `key:tab` for whitespace), `mouse_axis:<n>`,
`joystick_axis:<n>` and `button:<n>`. The embedded JSON reader is a minimal
`std`-only subset (objects, arrays, strings with escapes, numbers, booleans,
null) — not a general JSON library.

## Planned real backend (not implemented)

No audio dependency is added here. A future optional Cargo feature (e.g.
`audio-rodio` or `audio-cpal`) can provide a type implementing `AudioMixer`
that owns a device/output stream and maps `SoundEvent`s to samples or sample
files. It would be plugged in with `InputAudio::with_mixer` or
`AudioSystem::replace_mixer`; the event types and trait need no changes. Real
sample assets and their provenance would live in `assets/` with a companion
`PROVENANCE.md`, per the architecture contract. OS input (keyboard/mouse/
joystick polling) likewise belongs to a future platform layer that supplies
the raw arrays to `apply_raw`.

## Tests

`cargo test -p input-audio` covers default key bindings, discrete edges,
throttle keys, deadzone, exponential monotonicity, throttle/axis calibration,
`NullAudio` recording, queue draining, state-to-event generation, JSON round
trip and rejection of invalid documents, and byte-for-byte deterministic
replay of an input sequence.
