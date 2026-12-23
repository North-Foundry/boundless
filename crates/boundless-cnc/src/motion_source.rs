//! Contract for producing cyclic motion commands.

mod axis_ownership;
mod composite;

use crate::{Execution, Feedback, Setpoint};
pub use axis_ownership::{AxisOwnership, AxisOwnershipError};
pub use composite::Composite;
use std::time::Duration;

/**
 * Inputs for one cycle of motion evaluation.
 */
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CycleContext<'a> {
    /**
     * Configured sampling period, independent of scheduler jitter.
     */
    pub period: Duration,
    /**
     * Latest valid feedback for the full machine in configured axis order.
     */
    pub feedback: &'a [Feedback],
    /**
     * Process inputs acquired with this feedback. A missing or stale
     * snapshot has no populated channels. Exchange numbers start at one.
     */
    pub inputs: &'a crate::ProcessInputs,
    /**
     * Current execution lifecycle state.
     */
    pub state: Execution,
}

/**
 * Result of evaluating a motion source for one cycle.
 */
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MotionOutput<'a> {
    /**
     * Full batch in feedback order. Slots outside the source's ownership
     * retain their stationary references and convey no command authority.
     */
    Command(&'a [Setpoint]),
    /**
     * No command is available yet. The caller may retry on a later cycle.
     */
    Pending,
    /**
     * Command generation has finished. Feedback may still be settling.
     */
    Completed,
    /**
     * Evaluation failed with a static fault code.
     */
    Fault(&'static str),
}

/**
 * Supplies setpoints for the next exchange.
 */
pub trait MotionSource {
    /**
     * Declare the machine slots this source may command. Query once at
     * setup, before cyclic evaluation. Ownership must remain stable for the
     * configured machine regardless of the current target or lifecycle.
     *
     * By default reserve the entire batch.
     * A source that holds other slots stationary can declare a subset.
     * Disjoint declarations alone cannot establish kinematic independence.
     */
    fn axis_ownership(&self, axis_count: usize) -> Result<AxisOwnership, AxisOwnershipError> {
        AxisOwnership::all(axis_count)
    }

    /**
     * Evaluate one cycle using the supplied feedback and lifecycle state.
     *
     * Implementations must do bounded, nonblocking work without heap activity
     * or locks. Commands must contain finite values, one setpoint per machine
     * axis in feedback order. Consume the borrowed commands before evaluating
     * the source again. The caller determines when feedback settles.
     */
    fn evaluate(&mut self, context: CycleContext<'_>) -> MotionOutput<'_>;
}

#[cfg(test)]
mod tests;
