# ground_physics (AGENT 08)

Landing-gear contact detection, strut compression, tyre friction, braking and
nosewheel steering for the A320 simulator. Contract:
`docs/architecture/INTERFACES.md`; frozen declarations in
`cpp/include/a320_internal.hpp`.

## What is modelled

`apply_ground_contact(A320PhysicsState&, const A320Config&, double dt)` is
called by the integrator before aerodynamic force integration. It:

1. Detects contact per gear (nose + left/right mains) using the body-to-NED
   rotation of each gear attachment point and the runway elevation. In NED
   (z positive DOWN) the resting CG is at `ground_elevation_m - gear_height +
   static_sag` (i.e. ABOVE the runway plane), not below it.
2. Models spring sag plus damper-induced compression under sink rate and
   constrains penetration to the maximum strut stroke. Vertical dynamics
   pre-cancel the gravity increment the integrator applies later in the step,
   so a parked aircraft stays at a fixed height; genuine landing impacts
   (sink rate above 0.5 m/s) get extra damper absorption.
3. Converts strut reaction loads into `gear_compression[4]` (metres — the
   frozen ABI unit; load itself has no output field).
4. Applies rolling resistance, brake friction (brake commands arrive already
   anti-skid-modulated from Rust), spoiler drag and differential-brake yaw.
5. Applies an on-ground roll spring-damper while any main gear is in contact:
   bank angle is driven toward zero and roll rate is damped via `pqr[0]`.
   This prevents an unopposed steady crosswind/dihedral rolling moment from
   integrating bank without bound during the takeoff roll. Pitch (`pqr[1]`)
   and steering (`pqr[2]`) are untouched, so rotation still works.
6. Commands nosewheel steering as a yaw-rate target on `pqr[2]`, which the
   integrator then integrates into the attitude quaternion.
6. Produces wheel speeds for the nose and main wheels, including wheel slip
   under braking; wheels spin down when airborne.
7. Clears/fixes any non-finite state and guards all outputs, so the function
   stays finite and stable at 1/120 s.

Roll restraint uses a kinematic gain of 4 s^-1 on bank and 0.8 on roll rate,
with a 1 rad/s rate cap; aerodynamics still contributes its own roll moment
after this call. Bank targets zero, i.e. zero runway cross-slope.

## Refinement for the physical landing sequence (TEAM D / ROLE 1)

Two changes were required for a flare to work physically:

1. **Attitude-aware contact detection.** The original gate tested only the CG
   height against the *level* rest height. During a nose-up flare the main
   wheels touch while the CG is still roughly a metre higher, so the old gate
   reported "airborne" and the aircraft penetrated the runway before contact
   registered. Contact is now decided from the **lowest rotated gear
   attachment point** (`gp[i]`); the CG penetration remains the spring load
   reference. At level attitude the numbers are unchanged, so the native
   `test_ground_contact` expectations and the parked/takeoff tests still hold.
   A small contact hysteresis (0.20 m) prevents chatter during pitch changes
   after touchdown but is small enough that a takeoff rotation still releases
   contact.
2. **Friction acts on horizontal NED velocity.** Scaling body-axis forward
   speed injected a false vertical component whenever the nose was pitched
   up (body +x has an upward NED component), making a rolling aircraft climb
   off the runway during rollout. Tyre/brake deceleration is now applied to
   the horizontal NED components, with body velocity derived afterwards for
   steering authority and wheel-speed telemetry.

## Fidelity and explicit approximations

Every constant is an **engineering estimate**, not verified A320 data:

- Gear geometry (nose ahead of CG, mains behind, ±track/2), static strut sag
  (0.12 m), stroke (0.35 m), contact tolerance (0.10 m), radii (0.35/0.55 m).
- Strut stiffness `k = mass * 110 s^-2` and damping ratio 0.70; static sag is
  `g / 110 ~= 0.089 m`. Impact absorption is capped at 8 g and rebound at
  1.5 m/s for stability.
- Tyre friction: constant 0.02 rolling coefficient, 0.40 dry-runway braking
  coefficient, 0.04 g spoiler drag. No runway-condition/wet/contaminated
  modelling, no load-dependent mu, no tyre force saturation curve.
- Wheel slip under braking is a fixed 35 % at full brake pedal; the actual
  anti-skid controller lives in the Rust `hydraulics` crate.
- Steering uses a simple kinematic bicycle model with a 0.30 s yaw-rate lag,
  limited to ±0.70 rad and ±1.0 rad/s. Steering authority is not
  speed-scheduled beyond the clamp.
- Roll restraint is a kinematic constraint on `pqr[0]`, not a force balance
  against a computed tyre side force. It is active only while a main gear is
  in contact; after liftoff, in-flight roll control belongs to FBW/pilot
  ailerons and is outside this module. Runway cross-slope is assumed zero.
- A gravity feed-forward (`g * dt`) is subtracted from vertical velocity to
  offset the gravity increment applied later by the integrator; spring force
  is used for load/compression reporting and impact absorption, not as a
  continuous constraint force. This is a stability approximation, not a full
  constrained-dynamics solve.
- The integrator owns attitude and body velocity: because it captures the
  quaternion before this call and recomputes `uvw` afterwards, steering is
  applied through `pqr[2]` rather than by rewriting `s.quat` here.
- `accel_body` and `g_load` written here are approximate and are overwritten
  by the integrator later in the same step.

## Landing-quality verification (D1 refinement)

The D1 flare refinement did **not** change this module: touchdown remains a
physical result of the rotated gear attachment points crossing the runway
plane, and rollout remains a result of rolling/braking friction applied to the
horizontal NED velocity. No touchdown position, vertical velocity or attitude
is prescribed in C++. The coupled 3x3 approach-speed/crosswind matrix in
`rust/hydraulics/tests/landing_sequence.rs` exercises this module through the
frozen FFI; all nine cases produced a physical main-gear contact, a stop on
the runway, and centreline deviation below 10 m. Anti-skid continues to be
computed in Rust from the wheel speeds written here; only the commanded
pedal arrives in `brake[2]`.

The D1 CLI-scenario investigation (140 s KSFO approach with the production
`ApproachController`) found no defect in this module: the low-thrust arrival is
an initial-condition/engine-relight effect, and contact, braking and rollout
here remain physical for both the aligned range and the rotated KSFO runway
frame. No ground-model constants were changed.

## Tests

Verification is through the workspace build (`cargo build --workspace`,
which compiles this module via the CMake static library), the Rust
`hydraulics` unit tests that exercise the coupled brake/anti-skid path, and
the integration tests `rust/hydraulics/tests/parked_ground.rs` (parked,
unpowered aircraft stays within 0.1 m and 0.5 m/s over 10 s at dt=1/120)
and `rust/hydraulics/tests/crosswind_roll.rs` (8 kt crosswind: parked bank
within +/-2 deg over 60 s; scripted takeoff roll bank stays bounded through
liftoff). Both drive the real C++ `a320_step` through `a320-ffi`.
See the final agent report for what actually ran and passed.
