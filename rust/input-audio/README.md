# input-audio

Input mapping, real-device input integration and sound-event plumbing for the
A320 simulator. Owned by TEAM C / ROLE 1 (previously AGENT 18).

## Fidelity statement (read this first)

This crate has **two distinct halves**:

1. **Real input plumbing (new).** `keyboard.rs`, `mouse.rs`, `joystick.rs`,
   `config.rs` and `device_input` contain working winit/gilrs adapters, device
   discovery, polling, calibration and saved JSON configuration. They convert
   OS events into `cockpit::CockpitAction` values. **No winit window is created
   by this crate** — the application owns the event loop and forwards
   `WindowEvent`s to `InputHub::handle_winit_event`.
2. **Deterministic mapping + audio (existing core, new optional backend).**
   `InputMapper` maps raw axes/buttons/keys to `ControlState`. By default audio
   has **no playback**: no sound files, samples or decoder, and `NullAudio`
   records `SoundEvent`s in memory. With the `audio` feature, `CpalMixer` opens
   a real cpal 0.16 output stream and `synth::Synth` synthesises engine tone,
   wind, warning/caution and click cues analytically — still no samples,
   decoder or rodio. These are recognisable cockpit-style cues, **not**
   recorded or certified A320 sounds.

`InputHub` never writes `AircraftState` or physics state. Its only output is
`Vec<CockpitAction>`, plus read-only input-side latches (flap detent,
speedbrake, camera, pause) exposed for diagnostics. The mandatory path is:

```
winit/gilrs events -> VirtualKey/MouseEvent/JoystickEvent
  -> InputHub -> InputMapper -> ControlState -> CockpitAction
  -> CockpitControls -> owning subsystem setter -> FBW -> C++ physics
```

An external test (`tests/public_api.rs::input_hub_actions_flow_into_cockpit_controls`)
verifies that `Cockpit::apply_action` updates `CockpitControls` and leaves
`AircraftState` unchanged.

## What is implemented

- `config::InputConfig`: schema-versioned JSON with global sensitivity,
  per-axis deadzone/reversal/sensitivity/calibration (asymmetric min/center/max,
  curve, unipolar throttle), multiple enabled devices and source→action
  bindings. `from_json_str`/`to_json_str`/`load`/`save`; invalid documents are
  rejected atomically.
- `keyboard::KeyboardState`: deterministic hold/press/release tracking from
  hardware-independent `KeyboardEvent`s; winit `KeyEvent` → `VirtualKey`
  conversion prefers physical key positions (WASD stays WASD on AZERTY).
- `mouse::MouseState`: relative motion, wheel and button state; winit cursor,
  button and scroll conversions. Relative motion is consumed and recentred
  once per poll (spring-centred sidestick behaviour).
- `joystick::JoystickManager`, `GilrsJoystick`, `SimulatedJoystick`: gilrs
  gamepad discovery/polling behind the portable `JoystickPoll` trait. Multiple
  devices are flattened in deterministic order. No hardware is required for
  tests.
- `device_input::InputHub`: the stable C1 entry point. Public API:
  `new()`, `with_config()`, `with_gilrs()`, `poll() -> Vec<CockpitAction>`,
  `poll_with_dt(dt)`, `load_config(path)`, `save_config(path)`,
  `load_config_str`, `config_json`, `set_config`, `feed_keyboard`,
  `feed_mouse`, `feed_joystick`, `handle_winit_window_event`,
  `handle_winit_event`, `set_joystick_source`, `connected_gamepads`,
  `is_paused`, `camera_id`, `flap_detent`, `speedbrake_extension`, `reset`.
  Also re-exported as `input_audio::InputHub`.
- Existing `InputMapper`, `ControlState`, audio pipeline and `InputAudio`
  facade are unchanged and still pass their original tests.
- **C1 state-driven facade:** `InputAudio::update_audio_from_state(&AircraftState)`
  (also `AudioSystem::update_from_state`) refreshes continuous voices once per
  frame from read-only aircraft data. With default `NullAudio` it is a no-op;
  with the `audio` feature a `CpalMixer` forwards through the new
  `AudioMixer::update_from_state` default method to
  `CpalHandle::update_from_state` (per-engine running/N1 and airborne wind).
  No new dependency and no change to the `audio` feature gating. The facade can
  wrap an existing `AudioSystem` with `InputAudio::with_audio_system()`.
  `CpalHandle` also has `detached()` for headless testing and
  `CpalMixer::control_handle()`.
- `synth::Synth`: deterministic, asset-free mono synthesis (std only, always
  compiled). `play`/`stop` implement engine/wind continuous voices and
  engine-start, warning, caution, gear, click, stall and overspeed one-shots;
  `update_from_state` reads engine N1/running and airborne wind speed.
  `CpalHandle` is a cloneable read/write control side for the live stream.
- `cpal_audio` (feature `audio`): `CpalMixer` opens cpal's default (or named)
  output device, matches the device's sample format, and copies `Synth` frames
  into the callback. `AudioSystem::with_cpal()` returns `(AudioSystem, handle)`.
  The callback uses `try_lock`: a busy control thread yields silence, never a
  device stall. `NullAudio` stays the default and is unchanged.
- `tests/calibration_regression.rs` guards save/load of deadzone, asymmetric
  min/center/max, reversal, curve and unipolar throttle calibration: the saved
  JSON must replay to identical `CockpitAction`s.

## Default layout

Keyboard: pitch `W`/`S`, roll `A`/`D`, rudder `Q`/`E`, throttles `T`/`G` and
`Y`/`H`, brake `B`, parking brake `P`, gear `U`/`J`, flaps `I`/`K`,
speedbrakes `O`/`L`, camera next/prev `V`/`N`, AP `M`, pause `Space`,
engine start/stop `C`/`X`, reset `R`.

Mouse X/Y act as a spring-centred roll/pitch stick; mouse buttons occupy flat
button indices 0..3. Joystick axes 0/1/2 are pitch/roll/rudder, axis 3 is
speedbrake, axes 4/5 are absolute throttles; joystick buttons start at flat
index 4 (brake, gear up/down, parking brake, camera next/prev, flaps up/down).

JSON sources use `key:<char>` (`key:space`), `mouse_axis:n`,
`joystick_axis:n`, `button:n`. Opposing analogue bindings set `invert: true`
on the negative side so their signed contributions add instead of cancelling.

## Approximations (explicit)

- Keyboard controls are **digital**: a held key is full deflection. The A320
  sidestick is analogue and spring-loaded; this is a usability approximation.
- Mouse input is **relative and recentred per poll**, not an absolute stick
  position; movement is scaled by per-axis sensitivity.
- Throttle keys remain rate-based (`THROTTLE_RATE_PER_S = 0.6`/s). Joystick
  axes 4/5 are absolute unipolar throttles with `[0,1]` calibration.
- Deadzone rescales the surviving range to `[-1,1]`; `exponential` blends a
  linear and cubic response. Curves are for controllability, not flight-test
  data.
- `engine_start`, `engine_stop` and `reset` remain on the legacy `ControlState`
  only (there are no `CockpitAction` variants for them); the application may
  read them from `InputHub::control_state()` if needed. Pause is exposed via
  `InputHub::is_paused()` for the same reason.
- gilrs device IDs are mapped to configured joystick devices by connection
  ordinal (first joystick device → first gamepad). Replug/reorder changes the
  mapping; persist per-device UUIDs in a future revision for stability.
- winit `KeyEvent` has a private `platform_specific` field in 0.30, so tests
  exercise the winit→`VirtualKey` conversion helpers directly rather than
  constructing a `KeyEvent`; the `WindowEvent` adapter is compiled and wired.

## JSON configuration example

```json
{
  "schema_version": 2,
  "sensitivity": 1.0,
  "devices": [
    { "id": "sim:keyboard", "kind": "keyboard", "enabled": true, "axis_count": 0, "button_count": 0 },
    { "id": "sim:mouse", "kind": "mouse", "enabled": true, "axis_count": 2, "button_count": 4 },
    { "id": "sim:joystick", "kind": "joystick", "enabled": true, "axis_count": 8, "button_count": 16 }
  ],
  "axes": [
    { "source": "joystick_axis:0", "deadzone": 0.05, "reverse": false,
      "sensitivity": 1.0, "min": -1.0, "center": 0.0, "max": 1.0,
      "curve": 0.0, "unipolar": false }
  ],
  "bindings": [
    { "source": "key:w", "action": "pitch_up", "scale": 1.0, "invert": false, "deadzone": 0.0 }
  ]
}
```

## Dependencies added

`cockpit` (path), `serde` + `serde_json` (saved config), `winit 0.30.13`
(keyboard/mouse) and `gilrs 0.11.2` (gamepad discovery/polling) are always
present. `cpal 0.16.0` is **optional**, enabled only by `--features audio`;
default builds neither compile nor link it. All versions were already present
in the local Cargo cache; no rodio and no audio samples are used.

## Hardware verification

- **Simulated:** all event sequences in unit tests and `tests/public_api.rs`
  (keyboard, mouse, joystick, calibration, deadzone, reversal, JSON round trip,
  deterministic replay, full path into `CockpitControls`).
- **Real hardware:** gilrs context creation and device discovery were executed
  on this host (`cargo test -p input-audio --test public_api -- --ignored
  --nocapture`); **0 gamepads were found**, so no physical joystick, keyboard
  or mouse was exercised. No winit window was opened by this crate. Integration
  with a real window/event loop remains with the principal.
- **Audio hardware (this host):** the ignored probe
  `cargo test -p input-audio --features audio --test cpal_audio -- --ignored
  --nocapture` discovered cpal outputs `["default", "pulse"]`, opened `default`
  at 44 100 Hz / 2 channels; its callback rendered from ~5.5e5 to ~6.0e5
  samples in two runs and the engine/wind voices reached full level. That
  verifies a real cpal stream and callback ran here; it does **not** prove
  physical speakers produced audible sound (the device is a software/Pulse
  target, and ALSA logged enumeration warnings plus underrun recoveries).
  Other hosts must re-run the probe; the default build never opens a device.

## Tests

- `cargo test -p input-audio` — default, dependency-free build: synthesis unit
  tests, calibration save/load regressions, public-API tests (1 ignored
  gamepad probe).
- `cargo test -p input-audio --features audio` — additionally compiles the
  cpal backend; adds hardware-free `CpalHandle::detached()` tests and a facade
  → handle integration test, plus an ignored hardware probe.
- Facade coverage: `tests/public_api.rs` asserts the default `NullAudio`
  no-op and that the facade delegates to the active mixer (custom counting
  mixer); `tests/cpal_audio.rs` asserts the cpal handle path without a device.
- `cargo build --workspace` / `cargo test --workspace` stay green with default
  features; `cargo build --workspace --features input-audio/audio` checks the
  real backend across the workspace.

Covers deterministic mapping, deadzone/reversal/calibration save-load replay,
JSON round trip and file I/O, simulated key/mouse/joystick sequences, the
`CockpitAction` → `CockpitControls` hand-off, and sample-level synthesis for
every `SoundEvent`.
