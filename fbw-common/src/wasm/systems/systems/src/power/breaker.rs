//! Modelled circuit breakers (plan §3.4, CB scope A).
//!
//! Full trip machinery — thermal inverse-time (I²t heating/cooling) plus an
//! independent instantaneous magnetic threshold, a `Closed | Tripped` latch,
//! and `Automatic | Manual` reset semantics — bound only to branches with
//! discrete modeled currents (plan §3.4.2).
//!
//! The component is pure physics: it has no knowledge of the power graph,
//! gates or the compiled program. The runtime calls [`CircuitBreaker::update`]
//! once per tick with the branch current sampled at the breaker's
//! [`crate::power::plan::ConsumptionStep::SampleBreaker`] position and mirrors
//! [`CircuitBreaker::is_closed`] into the breaker's gate bit — a trip opens
//! the edge on the next program pass.
//!
//! # Thermal model
//!
//! A single dimensionless damage state integrates the overload history:
//!
//! * while `i = current / rating > 1`, damage accumulates at the rate
//!   `1 / T(i)` per second, where `T(i)` is the inverse-time trip allowance
//!   interpolated log-log through the anchor points in
//!   [`INVERSE_TIME_ANCHORS`]; from cold at constant overload, the breaker
//!   therefore trips after exactly `T(i)`;
//! * while `i <= 1`, damage decays exponentially with time constant
//!   [`COOLING_TIME_CONSTANT`], floored at zero. Damage evolution is
//!   independent of the contact position: the caller passes the measured
//!   branch current, so an open (tripped) breaker cools;
//! * `damage >= 1` trips the closed latch (inverse-time thermal trip);
//! * `i >= 10` trips within the same tick **regardless of accumulated
//!   damage** (independent instantaneous magnetic trip).
//!
//! Damage is clamped at [`MAX_DAMAGE`] so a tripped breaker whose branch is
//! still (erroneously) fed cannot integrate unbounded heat, and it is *not*
//! cleared when the contacts close again: residual heat after a (re)close
//! shortens the next trip, just like a real bimetal element.
//!
//! # Reset semantics
//!
//! * [`BreakerResetMode::Automatic`]: the open latch releases once the damage
//!   has cooled below [`RECLOSE_DAMAGE`] *and* the branch current is back
//!   within rating. The band between the trip point (1.0) and the reclose
//!   point (0.5) is hysteresis: while the fault persists, every reclose must
//!   first cool a whole band, so the breaker cannot chatter.
//! * [`BreakerResetMode::Manual`]: latched open until a rising edge of
//!   [`CircuitBreaker::note_reset_command`]; a held-high command does not
//!   auto-repeat.
//!
//! [`CircuitBreaker::pull_manually`] drives the same latch open in both
//! modes. In Automatic mode a manually pulled breaker therefore recloses on
//! its own once the branch is within rating — automatic devices have no reset
//! click, and the reset command is ignored in that mode.

use std::time::Duration;

use uom::si::{electric_current::ampere, f64::*};

/// Normalized damage at which a closed breaker trips.
const TRIP_DAMAGE: f64 = 1.0;

/// Normalized damage below which an automatic breaker recloses. Strictly
/// below [`TRIP_DAMAGE`]; the band between them is the anti-chatter
/// hysteresis.
const RECLOSE_DAMAGE: f64 = 0.5;

/// Upper damage clamp. Only reachable when current keeps flowing through a
/// breaker that is (or is about to be) open; keeps the cooling time before an
/// automatic reclose bounded.
const MAX_DAMAGE: f64 = 1.5;

/// Damage values at or below this are floored to exactly zero (fully cooled).
const COOLED_DAMAGE_FLOOR: f64 = 1e-9;

/// Time constant in seconds of the exponential damage decay while
/// `i <= 1`. Chosen as a modeling choice: a loaded-then-cooling thermal
/// element in this aircraft's branches returns to cold within a few minutes.
const COOLING_TIME_CONSTANT: f64 = 60.0;

/// Overload multiple at which the independent instantaneous (magnetic) trip
/// fires within one tick, regardless of accumulated thermal damage. Typical
/// of thermal-magnetic aircraft CBs (MIL-B-158 family: magnetic trip at
/// roughly 10–20× rating; we take the low end).
const MAGNETIC_TRIP_MULTIPLIER: f64 = 10.0;

/// Floor for the extrapolated inverse-time allowance, in seconds. Keeps the
/// damage integration finite for absurd overload multiples below the magnetic
/// threshold; far below any tick delta, so it never changes observable
/// behavior (the magnetic threshold fires first).
const MIN_TRIP_ALLOWANCE: f64 = 1e-3;

/// Inverse-time trip-curve anchors `(overload multiple of rating, trip time
/// from cold in seconds)` — modeling choices typical of aircraft thermal-magnetic
/// CB curves (MIL-B-158 / SAE AS2351 family), covering the requirements of
/// plan §3.4.1:
///
/// | `i = I / I_r` | trip time | requirement (§3.4) |
/// |---------------|-----------|--------------------|
/// | 1.05          | 7 200 s   | ~105 %: no trip within any testable horizon |
/// | 1.35          |   300 s   | 135 %: trips within minutes |
/// | 2.00          |    30 s   | 200 %: trips within tens of seconds |
/// | 3.00          |     3 s   | 300 %: trips within a few seconds |
///
/// Between anchors the trip time is interpolated log-log (a straight line in
/// double-log space); outside the anchor range the neighbouring segment's
/// slope is extrapolated. Both keep the allowance strictly decreasing with
/// overload. For `i >= 10` the independent magnetic threshold fires before
/// the extrapolated curve matters.
const INVERSE_TIME_ANCHORS: [(f64, f64); 4] =
    [(1.05, 7_200.0), (1.35, 300.0), (2.00, 30.0), (3.00, 3.0)];

/// How a tripped modelled breaker closes again (plan §3.4.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BreakerResetMode {
    /// Closes by itself once the thermal model has cooled below the reclose
    /// hysteresis point and the branch current is within rating.
    Automatic,
    /// Stays latched open until a rising-edge reset command
    /// ([`CircuitBreaker::note_reset_command`]).
    Manual,
}

/// A modelled circuit breaker: thermal inverse-time plus instantaneous
/// magnetic trip machinery behind a single closed/tripped latch.
///
/// Deterministic and allocation-free: plain `f64` damage integration driven
/// by [`CircuitBreaker::update`], with the discrete input events
/// [`CircuitBreaker::pull_manually`] and
/// [`CircuitBreaker::note_reset_command`].
#[derive(Debug)]
pub struct CircuitBreaker {
    rating: ElectricCurrent,
    mode: BreakerResetMode,
    /// Integrated overload history on the normalized
    /// [`Cooled`](COOLED_DAMAGE_FLOOR)..[`MAX_DAMAGE`] scale;
    /// [`TRIP_DAMAGE`] is the trip point.
    damage: f64,
    /// The single latch: `false` = closed, `true` = open (thermal, magnetic or
    /// manual — the latch does not record which).
    tripped: bool,
    /// Last observed reset-command level, so that `note_reset_command` acts on
    /// the rising edge only (no auto-repeat while held).
    reset_pressed: bool,
}

impl CircuitBreaker {
    /// Creates a breaker with the given rating and reset mode. Modelled
    /// breakers start closed (installed, not tripped) and cold.
    pub fn new(rating: ElectricCurrent, mode: BreakerResetMode) -> Self {
        Self {
            rating,
            mode,
            damage: 0.0,
            tripped: false,
            reset_pressed: false,
        }
    }

    /// Advances the thermal model for one tick with the measured branch current
    /// (0 while the breaker is open), then applies the trip and automatic
    /// reclose rules. `delta` is the tick delta.
    pub fn update(&mut self, current: ElectricCurrent, delta: Duration) {
        let ratio = self.overload_ratio(current);
        self.advance_thermal_state(ratio, delta);

        if !self.tripped {
            if ratio >= MAGNETIC_TRIP_MULTIPLIER || self.damage >= TRIP_DAMAGE {
                self.tripped = true;
            }
        } else if self.mode == BreakerResetMode::Automatic
            && self.damage <= RECLOSE_DAMAGE
            && ratio <= 1.0
        {
            self.tripped = false;
        }
    }

    /// Whether the contacts conduct (`closed = !tripped`).
    #[inline]
    pub fn is_closed(&self) -> bool {
        !self.tripped
    }

    /// Whether the latch is open — from a thermal trip, the magnetic trip or a
    /// manual pull.
    #[inline]
    pub fn is_tripped(&self) -> bool {
        self.tripped
    }

    /// Manual pull (click on the 3D CB): opens the latch immediately,
    /// regardless of the reset mode.
    pub fn pull_manually(&mut self) {
        self.tripped = true;
    }

    /// Reports the level of the manual reset input (3D CB reset click routed
    /// as a WASM input event, plan §3.4.3).
    ///
    /// Only the **rising edge** (pressed high after low) acts: it closes a
    /// tripped breaker in [`BreakerResetMode::Manual`] mode and is ignored in
    /// [`BreakerResetMode::Automatic`] mode. A held-high level does not
    /// auto-repeat; residual thermal damage is retained across the close.
    pub fn note_reset_command(&mut self, pressed: bool) {
        let rising_edge = pressed && !self.reset_pressed;
        self.reset_pressed = pressed;

        if rising_edge && self.mode == BreakerResetMode::Manual {
            self.tripped = false;
        }
    }

    /// The breaker's rated current.
    #[inline]
    pub fn rating(&self) -> ElectricCurrent {
        self.rating
    }

    /// Normalized branch current `i = I / I_r`. A zero-rated breaker is a
    /// modeling error; any positive current through one is treated as an
    /// infinite overload.
    fn overload_ratio(&self, current: ElectricCurrent) -> f64 {
        let rating = self.rating.get::<ampere>();
        let current = current.get::<ampere>();
        if rating > 0.0 {
            current / rating
        } else if current > 0.0 {
            f64::INFINITY
        } else {
            0.0
        }
    }

    /// Integrates heating (overload, along the inverse-time curve) or cooling
    /// (at or below rating, exponential) over `delta`.
    fn advance_thermal_state(&mut self, ratio: f64, delta: Duration) {
        let delta_seconds = delta.as_secs_f64();
        if ratio > 1.0 {
            let allowance = inverse_time_allowance(ratio);
            self.damage = (self.damage + delta_seconds / allowance).min(MAX_DAMAGE);
        } else {
            let decayed = self.damage * (-delta_seconds / COOLING_TIME_CONSTANT).exp();
            self.damage = if decayed <= COOLED_DAMAGE_FLOOR {
                0.0
            } else {
                decayed
            };
        }
    }
}

/// Trip allowance in seconds at `ratio` on the line through `from` and `to`
/// in double-log space (also used to extrapolate outside the anchor range).
fn segment_allowance(from: (f64, f64), to: (f64, f64), ratio: f64) -> f64 {
    let slope = (to.1 / from.1).ln() / (to.0 / from.0).ln();
    from.1 * (ratio / from.0).powf(slope)
}

/// Inverse-time trip allowance in seconds for an overload `ratio > 1`.
fn inverse_time_allowance(ratio: f64) -> f64 {
    let anchors = INVERSE_TIME_ANCHORS;
    let (from, to) = if ratio <= anchors[0].0 {
        (anchors[0], anchors[1])
    } else {
        match anchors.windows(2).find(|window| ratio <= window[1].0) {
            Some(window) => (window[0], window[1]),
            None => {
                let last = anchors.len() - 1;
                (anchors[last - 1], anchors[last])
            }
        }
    };
    segment_allowance(from, to, ratio).max(MIN_TRIP_ALLOWANCE)
}

#[cfg(test)]
mod tests {
    use super::*;

    const RATING_AMPS: f64 = 10.0;
    const TICK: Duration = Duration::from_millis(40);
    /// Ticks per second at [`TICK`].
    const TICKS_PER_SECOND: usize = 25;

    fn amps(current: f64) -> ElectricCurrent {
        ElectricCurrent::new::<ampere>(current)
    }

    fn breaker(mode: BreakerResetMode) -> CircuitBreaker {
        CircuitBreaker::new(amps(RATING_AMPS), mode)
    }

    fn feed(breaker: &mut CircuitBreaker, current: ElectricCurrent, ticks: usize) {
        for _ in 0..ticks {
            breaker.update(current, TICK);
        }
    }

    /// Feeds `current` until the breaker opens; returns the tick (1-based) on
    /// which it tripped.
    fn ticks_until_tripped(
        breaker: &mut CircuitBreaker,
        current: ElectricCurrent,
        max_ticks: usize,
    ) -> usize {
        for tick in 1..=max_ticks {
            breaker.update(current, TICK);
            if breaker.is_tripped() {
                return tick;
            }
        }
        panic!("breaker did not trip within {max_ticks} ticks");
    }

    fn trip_seconds(ticks: usize) -> f64 {
        ticks as f64 * TICK.as_secs_f64()
    }

    #[test]
    fn starts_closed_with_declared_rating() {
        let subject = breaker(BreakerResetMode::Automatic);

        assert!(subject.is_closed());
        assert!(!subject.is_tripped());
        assert_eq!(subject.rating(), amps(RATING_AMPS));
    }

    #[test]
    fn stays_closed_indefinitely_below_rating() {
        let mut subject = breaker(BreakerResetMode::Automatic);

        // Half load for 10 simulated hours.
        feed(&mut subject, amps(5.0), 10 * 60 * 60 * TICKS_PER_SECOND);
        assert!(subject.is_closed());
        assert_eq!(subject.damage, 0.0);

        // Exactly at rating the model cools rather than heats: still no trip
        // after a million ticks.
        feed(&mut subject, amps(RATING_AMPS), 1_000_000);
        assert!(subject.is_closed());
        assert_eq!(subject.damage, 0.0);
    }

    #[test]
    fn does_not_trip_at_105_percent_within_testable_horizon() {
        let mut subject = breaker(BreakerResetMode::Manual);

        // Curve anchor: 1.05 → 7 200 s from cold. A one hour horizon must leave
        // it closed with about half the damage accumulated (proving it heats,
        // just very slowly).
        feed(
            &mut subject,
            amps(RATING_AMPS * 1.05),
            60 * 60 * TICKS_PER_SECOND,
        );

        assert!(subject.is_closed());
        assert!(
            subject.damage > 0.4 && subject.damage < 0.6,
            "damage {}",
            subject.damage
        );
    }

    #[test]
    fn trips_at_135_percent_within_minutes() {
        let mut subject = breaker(BreakerResetMode::Manual);

        let ticks = ticks_until_tripped(&mut subject, amps(13.5), 60 * 60 * TICKS_PER_SECOND);

        // Curve anchor: 1.35 → 300 s from cold ("within minutes").
        assert!(
            (trip_seconds(ticks) - 300.0).abs() <= 1.0,
            "tripped at {} s",
            trip_seconds(ticks)
        );
        assert!(subject.is_tripped());
    }

    #[test]
    fn trip_time_decreases_with_overload() {
        let mut subject_135 = breaker(BreakerResetMode::Manual);
        let mut subject_200 = breaker(BreakerResetMode::Manual);
        let mut subject_300 = breaker(BreakerResetMode::Manual);

        let t135 = ticks_until_tripped(&mut subject_135, amps(13.5), 60 * 60 * TICKS_PER_SECOND);
        let t200 = ticks_until_tripped(&mut subject_200, amps(20.0), 60 * 60 * TICKS_PER_SECOND);
        let t300 = ticks_until_tripped(&mut subject_300, amps(30.0), 60 * 60 * TICKS_PER_SECOND);

        // Documented anchor windows: 200 % within tens of seconds, 300 % within
        // a few seconds.
        assert!(
            trip_seconds(t200) > 10.0 && trip_seconds(t200) < 60.0,
            "200 % tripped at {} s",
            trip_seconds(t200)
        );
        assert!(
            trip_seconds(t300) < 10.0,
            "300 % tripped at {} s",
            trip_seconds(t300)
        );

        // Strict monotonicity of the inverse-time curve.
        assert!(t300 < t200 && t200 < t135);
    }

    #[test]
    fn magnetic_threshold_trips_within_one_tick_regardless_of_damage() {
        let mut subject = breaker(BreakerResetMode::Manual);

        // One 1 ms tick at 10x: the extrapolated thermal allowance (~3.2 ms)
        // accumulates only ~0.31 damage, yet the independent magnetic latch
        // opens on the very first tick.
        subject.update(amps(100.0), Duration::from_millis(1));

        assert!(subject.is_tripped());
        assert!(subject.damage < TRIP_DAMAGE);
    }

    #[test]
    fn just_below_magnetic_threshold_does_not_trip_instantaneously() {
        let mut subject = breaker(BreakerResetMode::Manual);

        // 9.99x for a single 1 ms tick: below the magnetic threshold, and the
        // thermal damage (~0.31) is nowhere near the trip point.
        subject.update(amps(RATING_AMPS * 9.99), Duration::from_millis(1));

        assert!(subject.is_closed());
    }

    #[test]
    fn cooling_reduces_damage() {
        let mut subject = breaker(BreakerResetMode::Automatic);

        // 200 % for 15 s → about 0.5 damage (anchor 2.0 → 30 s).
        feed(
            &mut subject,
            amps(20.0),
            (15.0 / TICK.as_secs_f64()) as usize,
        );
        let heated = subject.damage;
        assert!((heated - 0.5).abs() <= 0.01, "damage {heated}");

        // No current for one cooling time constant (60 s) → damage ≈ 0.5·e⁻¹.
        feed(
            &mut subject,
            amps(0.0),
            (60.0 / TICK.as_secs_f64()) as usize,
        );
        assert!(subject.damage < heated);
        let expected = heated * (-1.0f64).exp();
        assert!(
            (subject.damage - expected).abs() <= 0.01,
            "damage {}",
            subject.damage
        );

        // Long cooling floors the damage at exactly zero.
        feed(&mut subject, amps(0.0), 30 * 60 * TICKS_PER_SECOND);
        assert_eq!(subject.damage, 0.0);
    }

    #[test]
    fn automatic_reclose_after_cooldown_and_within_rating() {
        let mut subject = breaker(BreakerResetMode::Automatic);

        ticks_until_tripped(&mut subject, amps(20.0), 60 * TICKS_PER_SECOND);

        // Still hot 20 s later (damage ≈ e^(-1/3) ≈ 0.72 > 0.5): open.
        feed(&mut subject, amps(0.0), 20 * TICKS_PER_SECOND);
        assert!(
            subject.is_tripped(),
            "reclosed before cooling below hysteresis"
        );

        // Cooled below the reclose point while within rating (60 s total,
        // damage ≈ e⁻¹ ≈ 0.37 < 0.5): closes.
        feed(&mut subject, amps(0.0), 40 * TICKS_PER_SECOND);
        assert!(subject.is_closed());
        assert!(subject.damage <= RECLOSE_DAMAGE);
    }

    #[test]
    fn automatic_does_not_reclose_while_branch_still_overloads() {
        let mut subject = breaker(BreakerResetMode::Automatic);

        ticks_until_tripped(&mut subject, amps(20.0), 60 * TICKS_PER_SECOND);

        // The fault stays on the branch (sampled current above rating): damage
        // stays pinned, the hysteresis band can never be crossed.
        feed(&mut subject, amps(20.0), 10 * 60 * TICKS_PER_SECOND);
        assert!(subject.is_tripped());
    }

    #[test]
    fn manual_stays_latched_open_after_trip() {
        let mut subject = breaker(BreakerResetMode::Manual);

        ticks_until_tripped(&mut subject, amps(20.0), 60 * TICKS_PER_SECOND);

        // 25 simulated minutes fully cooled — no automatic reclose.
        feed(&mut subject, amps(0.0), 25 * 60 * TICKS_PER_SECOND);
        assert!(subject.is_tripped());
        assert_eq!(
            subject.damage, 0.0,
            "element cooled fully yet stayed latched"
        );
    }

    #[test]
    fn manual_reset_closes_a_tripped_breaker() {
        let mut subject = breaker(BreakerResetMode::Manual);
        subject.pull_manually();
        assert!(subject.is_tripped());

        subject.note_reset_command(false); // button at rest
        subject.note_reset_command(true); // rising edge

        assert!(subject.is_closed());
    }

    #[test]
    fn reset_command_is_ignored_in_automatic_mode() {
        let mut subject = breaker(BreakerResetMode::Automatic);

        subject.pull_manually();
        subject.note_reset_command(true);

        assert!(
            subject.is_tripped(),
            "reset must not close an automatic-mode breaker"
        );
    }

    #[test]
    fn pull_manually_opens_in_both_modes() {
        for mode in [BreakerResetMode::Automatic, BreakerResetMode::Manual] {
            let mut subject = breaker(mode);
            assert!(subject.is_closed());

            subject.pull_manually();

            assert!(!subject.is_closed());
            assert!(subject.is_tripped());
        }
    }

    #[test]
    fn reset_command_is_rising_edge_only() {
        let mut subject = breaker(BreakerResetMode::Manual);
        subject.pull_manually();

        subject.note_reset_command(true);
        assert!(subject.is_closed());

        // Held high: a subsequent open must not reclose without a new edge.
        subject.pull_manually();
        for _ in 0..10 {
            subject.note_reset_command(true);
        }
        assert!(subject.is_tripped(), "held-high reset must not reclose");

        // A fresh press after release does close.
        subject.note_reset_command(false);
        subject.note_reset_command(true);
        assert!(subject.is_closed());
    }

    #[test]
    fn identical_input_sequences_produce_identical_trip_ticks() {
        let max_ticks = 60 * 60 * TICKS_PER_SECOND;

        let mut first = breaker(BreakerResetMode::Manual);
        let mut second = breaker(BreakerResetMode::Manual);
        let trip_1 = ticks_until_tripped(&mut first, amps(13.5), max_ticks);
        let trip_2 = ticks_until_tripped(&mut second, amps(13.5), max_ticks);
        assert_eq!(trip_1, trip_2);

        // Also with a mixed sequence (overload punctuated by cooler ticks).
        let mut third = breaker(BreakerResetMode::Automatic);
        let mut fourth = breaker(BreakerResetMode::Automatic);
        for tick in 1..=max_ticks {
            let current = if tick % 5 == 0 {
                amps(11.0)
            } else {
                amps(13.5)
            };
            third.update(current, TICK);
            fourth.update(current, TICK);
            assert_eq!(third.is_tripped(), fourth.is_tripped(), "tick {tick}");
            assert_eq!(third.damage, fourth.damage, "tick {tick}");
            if third.is_tripped() {
                break;
            }
        }
        assert!(third.is_tripped());
    }
}
