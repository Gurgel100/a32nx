//! Relay types for switching devices in a [`PowerNet`].
//!
//! A [`RelayLogic`] describes *how* a switching device reacts to its guard
//! expression over time; [`RelayState`] is the per-device runtime state machine
//! which advances it every wiring pass.

use std::time::Duration;

use crate::{
    powernet::expr::Expr,
    shared::{DelayedFalseLogicGate, DelayedTrueLogicGate},
    simulation::UpdateContext,
};

/// How a contactor translates the truth of its guard expression into a closed
/// or open state over time.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RelayLogic {
    /// Closes while the guard holds and opens as soon as it does not.
    Instant,
    /// Closes only after the guard has held continuously for `delay`; opens
    /// immediately when the guard becomes false. Models, for instance, the
    /// A320 AC ESS feed transferring to the opposite side three seconds after
    /// a bus lost power.
    DelayedTrue(Duration),
    /// Closes immediately when the guard holds, but only opens after the guard
    /// has been false continuously for `delay`.
    DelayedFalse(Duration),
    /// Closes when the guard holds and stays closed until the `reset`
    /// expression holds.
    LatchedTrue { reset: Expr },
}

/// The runtime state machine of a [`RelayLogic`].
pub struct RelayState {
    inner: RelayStateInner,
    output: bool,
}

enum RelayStateInner {
    Instant,
    DelayedTrue(DelayedTrueLogicGate),
    DelayedFalse(DelayedFalseLogicGate),
    LatchedTrue,
}

impl RelayState {
    /// Creates the state machine for the given relay logic, in its initial
    /// closed/open state.
    pub fn new(logic: &RelayLogic, starting_closed: bool) -> RelayState {
        let inner = match logic {
            RelayLogic::Instant => RelayStateInner::Instant,
            RelayLogic::DelayedTrue(delay) => RelayStateInner::DelayedTrue(
                DelayedTrueLogicGate::new(*delay).starting_as(starting_closed),
            ),
            RelayLogic::DelayedFalse(delay) => RelayStateInner::DelayedFalse(
                DelayedFalseLogicGate::new(*delay).starting_as(starting_closed),
            ),
            RelayLogic::LatchedTrue { .. } => RelayStateInner::LatchedTrue,
        };

        let output = match &inner {
            RelayStateInner::Instant | RelayStateInner::LatchedTrue => starting_closed,
            RelayStateInner::DelayedTrue(gate) => gate.output(),
            RelayStateInner::DelayedFalse(gate) => gate.output(),
        };

        RelayState { inner, output }
    }

    /// Advances the relay with this tick's guard (and reset) result, returning
    /// whether the relay is closed after the update.
    pub fn update(
        &mut self,
        context: &UpdateContext,
        logic: &RelayLogic,
        guard: bool,
        reset: bool,
    ) -> bool {
        self.output = match &mut self.inner {
            RelayStateInner::Instant => guard,
            RelayStateInner::DelayedTrue(gate) => {
                gate.update(context, guard);
                gate.output()
            }
            RelayStateInner::DelayedFalse(gate) => {
                gate.update(context, guard);
                gate.output()
            }
            RelayStateInner::LatchedTrue => match logic {
                RelayLogic::LatchedTrue { .. } => {
                    if reset {
                        false
                    } else if guard {
                        true
                    } else {
                        self.output
                    }
                }
                _ => self.output,
            },
        };

        self.output
    }

    /// Whether the relay currently holds its contactor closed.
    pub fn output(&self) -> bool {
        self.output
    }
}
