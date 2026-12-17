//! Unit tests for [`RelayState`], the per-device relay state machine driving
//! [`RelayLogic`] variants.
//!
//! `RelayState::update` needs a real [`UpdateContext`], so every test drives a
//! tiny [`Aircraft`] through a [`SimulationTestBed`] with controlled per-tick
//! deltas (`run_with_delta`), toggling the relay's guard/reset inputs between
//! ticks and reading the output the update returned.

use std::time::Duration;

use crate::electrical::Electricity;
use crate::powernet::expr::Expr;
use crate::powernet::relay::{RelayLogic, RelayState};
use crate::simulation::test::{SimulationTestBed, TestBed};
use crate::simulation::{Aircraft, SimulationElement, UpdateContext};

/// A minimal aircraft which advances a single [`RelayState`] once per
/// simulation tick, feeding it the current `guard`/`reset` inputs and storing
/// the output returned by [`RelayState::update`].
struct RelayTestAircraft {
    logic: RelayLogic,
    relay: RelayState,
    guard: bool,
    reset: bool,
    output: bool,
}

impl RelayTestAircraft {
    fn new(logic: RelayLogic, starting_closed: bool) -> Self {
        let relay = RelayState::new(&logic, starting_closed);
        let output = relay.output();
        Self {
            logic,
            relay,
            guard: false,
            reset: false,
            output,
        }
    }
}

impl Aircraft for RelayTestAircraft {
    fn update_before_power_distribution(&mut self, context: &UpdateContext, _: &mut Electricity) {
        self.output = self
            .relay
            .update(context, &self.logic, self.guard, self.reset);
    }
}

impl SimulationElement for RelayTestAircraft {}

fn relay_bed(logic: RelayLogic, starting_closed: bool) -> SimulationTestBed<RelayTestAircraft> {
    SimulationTestBed::new(move |_| RelayTestAircraft::new(logic, starting_closed))
}

fn latched_logic() -> RelayLogic {
    // The reset expression is evaluated by the network owner and handed to
    // `RelayState::update` as the `reset` input; the state machine itself
    // never evaluates it, so any expression works for these tests.
    RelayLogic::LatchedTrue {
        reset: Expr::always(true),
    }
}

fn set_guard(bed: &mut SimulationTestBed<RelayTestAircraft>, guard: bool) {
    bed.command(move |aircraft| aircraft.guard = guard);
}

fn set_guard_and_reset(bed: &mut SimulationTestBed<RelayTestAircraft>, guard: bool, reset: bool) {
    bed.command(move |aircraft| {
        aircraft.guard = guard;
        aircraft.reset = reset;
    });
}

fn is_closed(bed: &SimulationTestBed<RelayTestAircraft>) -> bool {
    bed.query(|aircraft| aircraft.output)
}

#[cfg(test)]
mod instant {
    use super::*;

    #[test]
    fn tracks_guard_exactly() {
        let mut bed = relay_bed(RelayLogic::Instant, false);
        assert!(!is_closed(&bed), "starts open");

        set_guard(&mut bed, true);
        bed.run_with_delta(Duration::from_millis(1));
        assert!(is_closed(&bed), "closes on the first tick the guard holds");

        bed.run_with_delta(Duration::from_secs(1));
        assert!(is_closed(&bed), "stays closed while the guard holds");
        assert_eq!(
            bed.query(|aircraft| aircraft.output),
            bed.query(|aircraft| aircraft.relay.output()),
            "returned output and relay state agree"
        );

        set_guard(&mut bed, false);
        bed.run_with_delta(Duration::from_millis(1));
        assert!(!is_closed(&bed), "opens as soon as the guard drops");
    }

    #[test]
    fn starting_closed_gives_closed_output_before_first_update() {
        let bed = relay_bed(RelayLogic::Instant, true);
        assert!(is_closed(&bed));
    }

    #[test]
    fn starting_closed_opens_on_first_update_when_guard_false() {
        let mut bed = relay_bed(RelayLogic::Instant, true);
        bed.run_with_delta(Duration::from_millis(1));
        assert!(!is_closed(&bed));
    }

    #[test]
    fn ignores_reset_input() {
        let mut bed = relay_bed(RelayLogic::Instant, false);
        set_guard_and_reset(&mut bed, true, true);
        bed.run_with_delta(Duration::from_millis(1));
        assert!(is_closed(&bed), "reset must not open an instant relay");
    }
}

#[cfg(test)]
mod delayed_true {
    use super::*;

    #[test]
    fn closes_only_after_guard_has_held_for_the_delay() {
        let mut bed = relay_bed(RelayLogic::DelayedTrue(Duration::from_secs(3)), false);

        set_guard(&mut bed, true);
        bed.run_with_delta(Duration::from_secs(1));
        assert!(!is_closed(&bed), "1s of 3s");
        bed.run_with_delta(Duration::from_secs(1));
        assert!(!is_closed(&bed), "2s of 3s");
        bed.run_with_delta(Duration::from_secs(1));
        assert!(
            is_closed(&bed),
            "closes once the guard held for the full delay"
        );
        bed.run_with_delta(Duration::from_secs(1));
        assert!(is_closed(&bed), "stays closed while the guard holds");
    }

    #[test]
    fn closes_when_accumulated_time_reaches_delay_across_small_ticks() {
        let mut bed = relay_bed(RelayLogic::DelayedTrue(Duration::from_millis(1_000)), false);

        set_guard(&mut bed, true);
        bed.run_with_delta(Duration::from_millis(500));
        assert!(!is_closed(&bed), "500ms of 1000ms");
        bed.run_with_delta(Duration::from_millis(500));
        assert!(is_closed(&bed), "exactly 1000ms closes the relay");
    }

    #[test]
    fn opens_immediately_when_guard_drops() {
        let mut bed = relay_bed(RelayLogic::DelayedTrue(Duration::from_secs(3)), false);

        set_guard(&mut bed, true);
        bed.run_iterations_with_delta(3, Duration::from_secs(1));
        assert!(is_closed(&bed));

        set_guard(&mut bed, false);
        bed.run_with_delta(Duration::from_millis(10));
        assert!(!is_closed(&bed), "the false result is not delayed");
    }

    #[test]
    fn resets_accumulation_when_guard_drops_mid_delay() {
        let mut bed = relay_bed(RelayLogic::DelayedTrue(Duration::from_secs(3)), false);

        set_guard(&mut bed, true);
        bed.run_with_delta(Duration::from_secs(1));
        bed.run_with_delta(Duration::from_secs(1));
        assert!(!is_closed(&bed));

        set_guard(&mut bed, false);
        bed.run_with_delta(Duration::from_secs(1));
        assert!(!is_closed(&bed));

        set_guard(&mut bed, true);
        bed.run_with_delta(Duration::from_secs(1));
        assert!(!is_closed(&bed), "pre-interruption time must not count");
        bed.run_with_delta(Duration::from_secs(1));
        assert!(!is_closed(&bed));
        bed.run_with_delta(Duration::from_secs(1));
        assert!(
            is_closed(&bed),
            "3 continuous seconds after the re-raise close it"
        );
    }

    #[test]
    fn starting_closed_gives_closed_output_before_first_update() {
        let bed = relay_bed(RelayLogic::DelayedTrue(Duration::from_secs(3)), true);
        assert!(is_closed(&bed));
    }

    #[test]
    fn starting_closed_opens_immediately_when_guard_false() {
        let mut bed = relay_bed(RelayLogic::DelayedTrue(Duration::from_secs(3)), true);
        bed.run_with_delta(Duration::from_millis(10));
        assert!(!is_closed(&bed), "opens without waiting for the delay");
    }

    #[test]
    fn starting_closed_stays_closed_while_guard_holds() {
        let mut bed = relay_bed(RelayLogic::DelayedTrue(Duration::from_secs(3)), true);
        set_guard(&mut bed, true);
        bed.run_with_delta(Duration::from_millis(10));
        assert!(is_closed(&bed));
    }
}

#[cfg(test)]
mod delayed_false {
    use super::*;

    #[test]
    fn closes_immediately_when_guard_holds() {
        let mut bed = relay_bed(RelayLogic::DelayedFalse(Duration::from_secs(3)), false);
        assert!(!is_closed(&bed), "starts open");

        set_guard(&mut bed, true);
        bed.run_with_delta(Duration::from_millis(1));
        assert!(is_closed(&bed), "the true result is not delayed");
    }

    #[test]
    fn opens_only_after_guard_has_been_false_for_the_delay() {
        let mut bed = relay_bed(RelayLogic::DelayedFalse(Duration::from_secs(3)), false);

        set_guard(&mut bed, true);
        bed.run_with_delta(Duration::from_secs(1));
        assert!(is_closed(&bed));

        set_guard(&mut bed, false);
        bed.run_with_delta(Duration::from_secs(1));
        assert!(is_closed(&bed), "1s of 3s");
        bed.run_with_delta(Duration::from_secs(1));
        assert!(is_closed(&bed), "2s of 3s");
        bed.run_with_delta(Duration::from_secs(1));
        assert!(
            !is_closed(&bed),
            "opens once the guard was false for the full delay"
        );
    }

    #[test]
    fn resets_accumulation_when_guard_pulses_true() {
        let mut bed = relay_bed(RelayLogic::DelayedFalse(Duration::from_secs(3)), false);

        set_guard(&mut bed, true);
        bed.run_iterations_with_delta(2, Duration::from_secs(1));
        assert!(is_closed(&bed));

        set_guard(&mut bed, false);
        bed.run_iterations_with_delta(2, Duration::from_secs(1));
        assert!(is_closed(&bed), "2s of 3s");

        set_guard(&mut bed, true);
        bed.run_with_delta(Duration::from_secs(1));
        assert!(is_closed(&bed));

        set_guard(&mut bed, false);
        bed.run_with_delta(Duration::from_secs(1));
        assert!(is_closed(&bed), "pre-pulse time must not count");
        bed.run_with_delta(Duration::from_secs(1));
        assert!(is_closed(&bed));
        bed.run_with_delta(Duration::from_secs(1));
        assert!(!is_closed(&bed));
    }

    #[test]
    fn starting_closed_gives_closed_output_before_first_update() {
        let bed = relay_bed(RelayLogic::DelayedFalse(Duration::from_secs(3)), true);
        assert!(is_closed(&bed));
    }

    #[test]
    fn starting_open_gives_open_output_before_first_update() {
        let bed = relay_bed(RelayLogic::DelayedFalse(Duration::from_secs(3)), false);
        assert!(!is_closed(&bed));
    }

    #[test]
    fn starting_closed_still_counts_down_guard_false_time() {
        let mut bed = relay_bed(RelayLogic::DelayedFalse(Duration::from_secs(2)), true);

        bed.run_with_delta(Duration::from_secs(1));
        assert!(is_closed(&bed), "1s of 2s");
        bed.run_with_delta(Duration::from_secs(1));
        assert!(
            !is_closed(&bed),
            "opens once guard was false for the full delay"
        );
    }
}

#[cfg(test)]
mod latched_true {
    use super::*;

    #[test]
    fn closes_on_guard_and_stays_closed_after_guard_drops() {
        let mut bed = relay_bed(latched_logic(), false);

        set_guard(&mut bed, true);
        bed.run_with_delta(Duration::from_millis(10));
        assert!(is_closed(&bed));

        set_guard(&mut bed, false);
        bed.run_with_delta(Duration::from_millis(10));
        assert!(is_closed(&bed), "stays closed after the guard drops");
        bed.run_with_delta(Duration::from_secs(30));
        assert!(is_closed(&bed), "latches until reset");
    }

    #[test]
    fn opens_on_reset_and_stays_open() {
        let mut bed = relay_bed(latched_logic(), false);

        set_guard(&mut bed, true);
        bed.run_with_delta(Duration::from_millis(10));
        assert!(is_closed(&bed));

        set_guard_and_reset(&mut bed, false, true);
        bed.run_with_delta(Duration::from_millis(10));
        assert!(!is_closed(&bed), "reset opens the relay");

        set_guard_and_reset(&mut bed, false, false);
        bed.run_with_delta(Duration::from_millis(10));
        assert!(!is_closed(&bed), "stays open once reset");
    }

    #[test]
    fn reset_takes_precedence_over_guard_in_the_same_tick() {
        let mut bed = relay_bed(latched_logic(), false);

        set_guard_and_reset(&mut bed, true, true);
        bed.run_with_delta(Duration::from_millis(10));
        assert!(
            !is_closed(&bed),
            "reset wins over the guard in the same update"
        );

        set_guard_and_reset(&mut bed, true, false);
        bed.run_with_delta(Duration::from_millis(10));
        assert!(
            is_closed(&bed),
            "closes on the next tick once the reset clears"
        );
    }

    #[test]
    fn starting_closed_latches_without_any_guard() {
        let mut bed = relay_bed(latched_logic(), true);
        assert!(
            is_closed(&bed),
            "starting_closed gives closed output before first update"
        );

        bed.run_with_delta(Duration::from_millis(10));
        assert!(is_closed(&bed), "stays closed even with the guard false");
    }

    #[test]
    fn starting_closed_opens_on_reset() {
        let mut bed = relay_bed(latched_logic(), true);

        set_guard_and_reset(&mut bed, false, true);
        bed.run_with_delta(Duration::from_millis(10));
        assert!(!is_closed(&bed));
    }
}
