//! Deterministic fixed-step driver with an accumulator, pause and time scale.
//!
//! `FixedStepper` deliberately contains **no clock read**: the caller supplies
//! `real_dt` (typically a display frame delta or a replayed wall-clock delta).
//! It converts that to simulation time via the selected time scale, accumulates
//! it, and invokes `step` exactly once per whole `dt` of simulation time.

use sim_types::SimError;

/// Default physics step: 120 Hz (`1/120 s`).
pub const DEFAULT_DT: f64 = 1.0 / 120.0;

/// Largest `dt` accepted by the C++ API (INTERFACES.md §4).
pub const MAX_DT: f64 = 0.1;

/// Supported discrete time scales.
///
/// Values are exact binary fractions/integers so multiplying a `real_dt` by a
/// scale is a deterministic operation with no rounding surprises beyond the
/// usual IEEE-754 product.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum TimeScale {
    /// 0.25x — quarter speed.
    Quarter,
    /// 0.5x — half speed.
    Half,
    /// 1.0x — real time (default).
    One,
    /// 2.0x — double speed.
    Double,
    /// 4.0x — quadruple speed.
    Quadruple,
}

impl TimeScale {
    /// The exact multiplier for this scale.
    pub fn as_f64(self) -> f64 {
        match self {
            TimeScale::Quarter => 0.25,
            TimeScale::Half => 0.5,
            TimeScale::One => 1.0,
            TimeScale::Double => 2.0,
            TimeScale::Quadruple => 4.0,
        }
    }

    /// Convert a numeric scale, accepting only the four supported values.
    pub fn from_f64(v: f64) -> Option<Self> {
        match v {
            x if x == 0.25 => Some(TimeScale::Quarter),
            x if x == 0.5 => Some(TimeScale::Half),
            x if x == 1.0 => Some(TimeScale::One),
            x if x == 2.0 => Some(TimeScale::Double),
            x if x == 4.0 => Some(TimeScale::Quadruple),
            _ => None,
        }
    }

    /// All supported scale values, in ascending order (useful for UI menus).
    pub const ALL: [TimeScale; 5] = [
        TimeScale::Quarter,
        TimeScale::Half,
        TimeScale::One,
        TimeScale::Double,
        TimeScale::Quadruple,
    ];
}

impl Default for TimeScale {
    fn default() -> Self {
        TimeScale::One
    }
}

/// Number of entries in [`TimeScale::ALL`].
pub const MAX_TIME_SCALES: usize = TimeScale::ALL.len();

/// General-purpose fixed-step accumulator.
///
/// # Example
///
/// ```
/// use sim_core::stepper::{FixedStepper, TimeScale};
///
/// let mut stepper = FixedStepper::new();
/// let mut steps = 0;
/// // 1 second of real time at 1x -> 120 steps (one per 1/120 s).
/// let ran = stepper.advance(1.0, &mut || { steps += 1; Ok(()) }).unwrap();
/// assert!((ran as i64 - 120).abs() <= 1); // tolerant of f64 accumulation drift
/// assert_eq!(steps, ran);
///
/// stepper.set_time_scale(TimeScale::Half).unwrap();
/// assert_eq!(stepper.advance(0.1, &mut || Ok(())).unwrap(), 6);
/// ```
#[derive(Clone, Debug)]
pub struct FixedStepper {
    dt: f64,
    accumulator: f64,
    paused: bool,
    time_scale: TimeScale,
    steps_taken: u64,
    max_steps_per_advance: usize,
}

impl Default for FixedStepper {
    fn default() -> Self {
        Self::new()
    }
}

impl FixedStepper {
    /// Create a stepper with the default `1/120 s` step and 1x time scale.
    pub fn new() -> Self {
        Self {
            dt: DEFAULT_DT,
            accumulator: 0.0,
            paused: false,
            time_scale: TimeScale::One,
            steps_taken: 0,
            max_steps_per_advance: 240,
        }
    }

    /// Create a stepper with an explicit step size.
    ///
    /// `dt` must be finite and in `(0, 0.1]`, matching the C++ ABI contract.
    pub fn with_dt(dt: f64) -> Result<Self, SimError> {
        Self::validate_dt(dt)?;
        let mut s = Self::new();
        s.dt = dt;
        Ok(s)
    }

    fn validate_dt(dt: f64) -> Result<(), SimError> {
        if !dt.is_finite() || dt <= 0.0 || dt > MAX_DT {
            Err(SimError::InvalidConfiguration(format!(
                "dt must be finite and in (0, {}], got {}",
                MAX_DT, dt
            )))
        } else {
            Ok(())
        }
    }

    /// Fixed simulation step in seconds.
    pub fn dt(&self) -> f64 {
        self.dt
    }

    /// Fraction of a step currently held in the accumulator.
    pub fn accumulator(&self) -> f64 {
        self.accumulator
    }

    /// Number of fixed steps executed since construction or [`Self::reset`].
    pub fn step_count(&self) -> u64 {
        self.steps_taken
    }

    /// Simulation time implied by the executed step count: `step_count * dt`.
    ///
    /// This is computed from the step count (never from a wall clock), so it is
    /// exactly reproducible.
    pub fn sim_time_s(&self) -> f64 {
        self.steps_taken as f64 * self.dt
    }

    /// Whether stepping is currently paused.
    pub fn is_paused(&self) -> bool {
        self.paused
    }

    /// Pause or resume. While paused, `advance` consumes no input time.
    pub fn set_paused(&mut self, paused: bool) {
        self.paused = paused;
    }

    /// Convenience alias for `set_paused(true)`.
    pub fn pause(&mut self) {
        self.set_paused(true);
    }

    /// Convenience alias for `set_paused(false)`.
    pub fn resume(&mut self) {
        self.set_paused(false);
    }

    /// Toggle the paused flag, returning the new value.
    pub fn toggle_pause(&mut self) -> bool {
        self.paused = !self.paused;
        self.paused
    }

    /// Active time scale.
    pub fn time_scale(&self) -> TimeScale {
        self.time_scale
    }

    /// Set the time scale (one of 0.25/0.5/1/2/4).
    pub fn set_time_scale(&mut self, scale: TimeScale) -> Result<(), SimError> {
        self.time_scale = scale;
        Ok(())
    }

    /// Set the time scale from a number, rejecting unsupported values.
    pub fn set_time_scale_f64(&mut self, scale: f64) -> Result<(), SimError> {
        match TimeScale::from_f64(scale) {
            Some(s) => {
                self.time_scale = s;
                Ok(())
            }
            None => Err(SimError::InvalidConfiguration(format!(
                "unsupported time scale {} (expected 0.25, 0.5, 1, 2 or 4)",
                scale
            ))),
        }
    }

    /// Maximum fixed steps run in a single `advance` call (default 240).
    ///
    /// This is a spiral-of-death guard. When a call is truncated, the remaining
    /// fractional step is bounded to one call's worth of time; see the note in
    /// [`Self::advance`].
    pub fn max_steps_per_advance(&self) -> usize {
        self.max_steps_per_advance
    }

    /// Set the per-call step cap. Zero means "unbounded" (use with care).
    pub fn set_max_steps_per_advance(&mut self, cap: usize) {
        self.max_steps_per_advance = cap;
    }

    /// Reset the accumulator and step counter. Configuration is preserved.
    pub fn reset(&mut self) {
        self.accumulator = 0.0;
        self.steps_taken = 0;
    }

    /// Advance by `real_dt` seconds of real time.
    ///
    /// The closure `step` is invoked once per fixed step, in order. If it
    /// returns `Err`, `advance` propagates that error immediately; the failed
    /// step is not counted and its `dt` remains in the accumulator.
    ///
    /// Returns the number of fixed steps executed.
    ///
    /// # Determinism notes
    ///
    /// * `real_dt` is multiplied by the time scale first, then added to the
    ///   accumulator; whole steps are subtracted one at a time. For identical
    ///   input sequences this is bit-for-bit reproducible.
    /// * Paused callers return `Ok(0)` without changing the accumulator — the
    ///   supplied real time is intentionally discarded.
    /// * If the step cap is hit, the residual accumulator is clamped to
    ///   `cap * dt` to bound memory and catch-up work. This is deterministic
    ///   but means extremely long stalls drop simulation time; set a larger
    ///   cap (or zero) if that is undesirable.
    pub fn advance<F>(&mut self, real_dt: f64, step: &mut F) -> Result<usize, SimError>
    where
        F: FnMut() -> Result<(), SimError>,
    {
        if !real_dt.is_finite() || real_dt < 0.0 {
            return Err(SimError::InvalidConfiguration(format!(
                "real_dt must be finite and >= 0, got {}",
                real_dt
            )));
        }
        if self.paused || real_dt == 0.0 {
            return Ok(0);
        }

        self.accumulator += real_dt * self.time_scale.as_f64();

        let cap = self.max_steps_per_advance;
        let mut executed = 0usize;
        while self.accumulator >= self.dt && (cap == 0 || executed < cap) {
            step()?;
            self.accumulator -= self.dt;
            self.steps_taken += 1;
            executed += 1;
        }

        // Remove tiny negative drift from repeated subtraction (and bound a
        // capped backlog). Both operations are deterministic.
        if self.accumulator < 0.0 {
            self.accumulator = 0.0;
        }
        if cap != 0 && executed >= cap {
            let bound = cap as f64 * self.dt;
            if self.accumulator > bound {
                self.accumulator = bound;
            }
        }

        Ok(executed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feed(stepper: &mut FixedStepper, deltas: &[f64]) -> Vec<usize> {
        let mut counts = Vec::new();
        for &d in deltas {
            counts.push(stepper.advance(d, &mut || Ok(())).unwrap());
        }
        counts
    }

    #[test]
    fn accumulator_is_deterministic_for_identical_input_sequences() {
        let deltas = [
            1.0 / 60.0,
            1.0 / 60.0,
            1.0 / 30.0,
            1.0 / 144.0,
            0.013,
            1.0 / 240.0,
            0.5,
        ];
        let mut a = FixedStepper::new();
        let mut b = FixedStepper::new();
        let ca = feed(&mut a, &deltas);
        let cb = feed(&mut b, &deltas);
        assert_eq!(ca, cb, "per-call step counts must be identical");
        assert_eq!(a.step_count(), b.step_count());
        assert_eq!(a.accumulator().to_bits(), b.accumulator().to_bits());
        // Total supplied time -> expected step count (tolerance for f64 drift).
        let total: f64 = deltas.iter().sum();
        let expected = total / DEFAULT_DT;
        assert!(
            (a.step_count() as f64 - expected).abs() <= 1.0,
            "got {} steps, expected about {}",
            a.step_count(),
            expected
        );
    }

    #[test]
    fn one_second_at_one_x_runs_one_hundred_twenty_steps() {
        let mut s = FixedStepper::new();
        let n = s.advance(1.0, &mut || Ok(())).unwrap();
        assert!((n as i64 - 120).abs() <= 1, "got {} steps", n);
        assert!((s.sim_time_s() - 1.0).abs() < 0.01);
    }

    #[test]
    fn many_small_frame_deltas_produce_the_same_total() {
        let mut s = FixedStepper::new();
        let mut total = 0usize;
        for _ in 0..240 {
            total += s.advance(1.0 / 240.0, &mut || Ok(())).unwrap();
        }
        assert!((total as i64 - 120).abs() <= 1, "got {} steps", total);
    }

    #[test]
    fn pause_consumes_no_time_and_resume_does() {
        let mut s = FixedStepper::new();
        s.pause();
        assert!(s.is_paused());
        assert_eq!(s.advance(10.0, &mut || Ok(())).unwrap(), 0);
        assert_eq!(s.step_count(), 0);
        assert_eq!(s.accumulator(), 0.0);
        s.resume();
        assert!(!s.is_paused());
        assert_eq!(s.advance(1.0 / 120.0, &mut || Ok(())).unwrap(), 1);
    }

    #[test]
    fn time_scale_changes_step_count() {
        // Disable the spiral-of-death cap so 4x can run 480 steps in one call.
        let mut q = FixedStepper::new();
        q.set_max_steps_per_advance(0);
        q.set_time_scale(TimeScale::Quarter).unwrap();
        let nq = q.advance(1.0, &mut || Ok(())).unwrap();
        assert!((nq as i64 - 30).abs() <= 1);

        let mut d = FixedStepper::new();
        d.set_max_steps_per_advance(0);
        d.set_time_scale(TimeScale::Double).unwrap();
        let nd = d.advance(1.0, &mut || Ok(())).unwrap();
        assert!((nd as i64 - 240).abs() <= 1);

        let mut x4 = FixedStepper::new();
        x4.set_max_steps_per_advance(0);
        x4.set_time_scale_f64(4.0).unwrap();
        let nx4 = x4.advance(1.0, &mut || Ok(())).unwrap();
        assert!((nx4 as i64 - 480).abs() <= 1);
        assert_eq!(x4.time_scale(), TimeScale::Quadruple);
    }

    #[test]
    fn unsupported_scales_and_bad_dts_are_rejected() {
        let mut s = FixedStepper::new();
        assert!(s.set_time_scale_f64(0.75).is_err());
        assert!(s.set_time_scale_f64(f64::NAN).is_err());
        assert!(FixedStepper::with_dt(0.0).is_err());
        assert!(FixedStepper::with_dt(-1.0).is_err());
        assert!(FixedStepper::with_dt(0.2).is_err());
        assert!(FixedStepper::with_dt(f64::NAN).is_err());
        assert!(s.advance(-0.1, &mut || Ok(())).is_err());
        assert!(s.advance(f64::INFINITY, &mut || Ok(())).is_err());
    }

    #[test]
    fn step_error_is_propagated() {
        let mut s = FixedStepper::new();
        let result = s.advance(1.0, &mut || Err(SimError::NumericalFailure("boom".into())));
        assert_eq!(result, Err(SimError::NumericalFailure("boom".into())));
        assert_eq!(s.step_count(), 0);
        assert_eq!(s.accumulator(), 1.0); // failed step was not consumed
    }
}
