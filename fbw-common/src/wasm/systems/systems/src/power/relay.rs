//! Relay timing semantics for the power DSL (plan §3.3.4).
//!
//! Three timing modes — `Instant`, `OnDelay { d }`, `OffDelay { d }` — with
//! timers advanced by the tick delta at the relay's program position (the
//! [`crate::power::plan::Step::Coil`] step). Delays are declared in the spec;
//! more complex behavior (latching, source priority, …) lives in controllers.
//!
//! Semantics (see [`RelayState::update`]):
//!
//! * `Instant` mirrors the coil.
//! * `OnDelay` closes only after the coil has been **continuously** energized
//!   for the delay, and opens immediately when the coil drops out; the timer
//!   resets on de-energization.
//! * `OffDelay` opens only after the coil has been **continuously**
//!   de-energized for the delay, and closes immediately when the coil is
//!   picked up; the timer resets on energization.
//! * A zero delay behaves exactly like `Instant`.
//! * Boundary: the contact moves on the tick where the accumulated timer
//!   first satisfies `timer >= delay`. Timers are `Duration`s (integer
//!   nanoseconds), so equal ticks accumulate exactly: a 3 s delay with 100 ms
//!   ticks closes on the 30th tick.

use std::time::Duration;

/// Timing behaviour of a relay contact set driven by a coil predicate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RelayTiming {
    /// Contacts follow the coil with no delay.
    Instant,
    /// Contacts close only after the coil has been continuously energized for
    /// `delay`; they open immediately when the coil drops out.
    OnDelay { delay: Duration },
    /// Contacts open only after the coil has been continuously de-energized
    /// for `delay`; they close immediately when the coil picks up.
    OffDelay { delay: Duration },
}

/// Runtime state of a relay: its timing mode, the running delay timer and
/// the current contact position.
#[derive(Debug)]
pub struct RelayState {
    timing: RelayTiming,
    timer: Duration,
    closed: bool,
}

impl RelayState {
    /// Creates an open relay with the given timing and a zeroed timer. Use
    /// [`RelayState::set_closed`] for relays that start closed.
    pub fn new(timing: RelayTiming) -> Self {
        Self {
            timing,
            timer: Duration::ZERO,
            closed: false,
        }
    }

    /// Evaluates one tick: feeds in the coil energized-ness and the tick
    /// delta, advancing the delay timer at the relay's program position.
    ///
    /// Returns the new closed state (identical to [`RelayState::is_closed`]
    /// afterwards).
    pub fn update(&mut self, coil_energized: bool, delta: Duration) -> bool {
        match self.timing {
            RelayTiming::Instant => self.closed = coil_energized,
            RelayTiming::OnDelay { delay } => {
                if coil_energized {
                    if self.closed {
                        self.timer = Duration::ZERO;
                    } else {
                        self.timer += delta;
                        if self.timer >= delay {
                            self.closed = true;
                            self.timer = Duration::ZERO;
                        }
                    }
                } else {
                    // Drop-out opens immediately and abandons any partial count.
                    self.closed = false;
                    self.timer = Duration::ZERO;
                }
            }
            RelayTiming::OffDelay { delay } => {
                if coil_energized {
                    // Pick-up closes immediately and abandons any partial count.
                    self.closed = true;
                    self.timer = Duration::ZERO;
                } else if self.closed {
                    self.timer += delta;
                    if self.timer >= delay {
                        self.closed = false;
                        self.timer = Duration::ZERO;
                    }
                }
            }
        }
        self.closed
    }

    /// The current contact position.
    #[inline]
    pub fn is_closed(&self) -> bool {
        self.closed
    }

    /// Forces the contact position (initial state for a relay that is closed
    /// at startup, or test setup), clearing any running delay timer.
    pub fn set_closed(&mut self, closed: bool) {
        self.closed = closed;
        self.timer = Duration::ZERO;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TICK: Duration = Duration::from_millis(100);
    const DELAY: Duration = Duration::from_secs(3);

    #[test]
    fn instant_mirrors_the_coil() {
        let mut relay = RelayState::new(RelayTiming::Instant);

        assert!(!relay.is_closed());
        assert!(relay.update(true, TICK));
        assert!(relay.update(true, TICK));
        assert!(!relay.update(false, TICK));
        assert!(relay.update(true, TICK));
    }

    #[test]
    fn on_delay_closes_exactly_when_timer_reaches_delay() {
        let mut relay = RelayState::new(RelayTiming::OnDelay { delay: DELAY });

        // 3 s delay with 100 ms ticks: closed on the 30th tick, not before.
        for tick in 1..30 {
            assert!(!relay.update(true, TICK), "closed early at tick {tick}");
        }
        assert!(relay.update(true, TICK), "did not close on tick 30");
        assert!(relay.is_closed());

        // Stays closed while the coil holds.
        assert!(relay.update(true, TICK));
    }

    #[test]
    fn on_delay_opens_immediately_on_drop_out() {
        let mut relay = RelayState::new(RelayTiming::OnDelay { delay: DELAY });
        relay.update(true, DELAY); // one big tick closes it
        assert!(relay.is_closed());

        assert!(!relay.update(false, Duration::from_nanos(1)));
    }

    #[test]
    fn on_delay_timer_resets_on_early_drop_out() {
        let mut relay = RelayState::new(RelayTiming::OnDelay { delay: DELAY });

        for _ in 0..29 {
            relay.update(true, TICK); // 2.9 s accumulated
        }
        relay.update(false, TICK); // drop-out resets the timer

        for _ in 0..29 {
            assert!(
                !relay.update(true, TICK),
                "closed without a full delay after reset"
            );
        }
        assert!(
            relay.update(true, TICK),
            "needs the full 3 s again after reset"
        );
    }

    #[test]
    fn off_delay_opens_exactly_when_timer_reaches_delay() {
        let mut relay = RelayState::new(RelayTiming::OffDelay { delay: DELAY });
        relay.set_closed(true);

        assert!(relay.update(true, TICK), "energized coil keeps it closed");

        // 3 s de-energized with 100 ms ticks: opens on the 30th tick, not before.
        for tick in 1..30 {
            assert!(relay.update(false, TICK), "opened early at tick {tick}");
        }
        assert!(!relay.update(false, TICK), "did not open on tick 30");
        assert!(!relay.is_closed());
    }

    #[test]
    fn off_delay_closes_immediately_on_pick_up() {
        let mut relay = RelayState::new(RelayTiming::OffDelay { delay: DELAY });
        relay.set_closed(true);

        for _ in 0..29 {
            assert!(relay.update(false, TICK)); // still closed, timer counting
        }

        assert!(relay.update(true, Duration::from_nanos(1)));
    }

    #[test]
    fn off_delay_timer_resets_on_pick_up() {
        let mut relay = RelayState::new(RelayTiming::OffDelay { delay: DELAY });
        relay.set_closed(true);

        for _ in 0..29 {
            assert!(relay.update(false, TICK)); // 2.9 s de-energized, still closed
        }
        relay.update(true, TICK); // pick-up resets the timer

        for _ in 0..29 {
            assert!(
                relay.update(false, TICK),
                "opened without a full delay after reset"
            );
        }
        assert!(
            !relay.update(false, TICK),
            "needs the full 3 s again after reset"
        );
    }

    #[test]
    fn zero_delay_behaves_like_instant() {
        let mut instant = RelayState::new(RelayTiming::Instant);
        let mut on_delay = RelayState::new(RelayTiming::OnDelay {
            delay: Duration::ZERO,
        });
        let mut off_delay = RelayState::new(RelayTiming::OffDelay {
            delay: Duration::ZERO,
        });

        for coil in [true, true, false, true, false, false, true] {
            assert_eq!(
                instant.update(coil, TICK),
                on_delay.update(coil, TICK),
                "on-delay at coil {coil}"
            );
            assert_eq!(
                instant.update(coil, TICK),
                off_delay.update(coil, TICK),
                "off-delay at coil {coil}"
            );
        }
    }

    #[test]
    fn set_closed_sets_the_initial_state() {
        let mut relay = RelayState::new(RelayTiming::OnDelay { delay: DELAY });
        assert!(!relay.is_closed());

        relay.set_closed(true);
        assert!(relay.is_closed(), "state must hold before the first update");

        // A closed-start relay in OnDelay mode still drops out immediately when
        // the coil is not energized.
        assert!(!relay.update(false, TICK));
    }

    #[test]
    fn set_closed_resets_the_timer() {
        let mut relay = RelayState::new(RelayTiming::OnDelay { delay: DELAY });

        for _ in 0..29 {
            relay.update(true, TICK); // 2.9 s counted
        }
        relay.set_closed(true); // external force-close clears the stale count
        relay.set_closed(false);

        // Counts the full delay from scratch.
        for _ in 0..29 {
            assert!(!relay.update(true, TICK));
        }
        assert!(relay.update(true, TICK));
    }

    #[test]
    fn update_returns_the_new_contact_state() {
        let mut relay = RelayState::new(RelayTiming::OffDelay { delay: DELAY });

        assert_eq!(relay.update(false, TICK), relay.is_closed());
        relay.update(true, TICK);
        for tick in 0..40 {
            assert_eq!(relay.update(false, TICK), relay.is_closed(), "tick {tick}");
        }
    }
}
