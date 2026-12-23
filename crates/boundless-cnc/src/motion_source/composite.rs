//! Merge two independent sources into one machine-ordered setpoint batch.

use super::{AxisOwnership, AxisOwnershipError, CycleContext, MotionOutput, MotionSource};
use crate::{Error, Execution, Setpoint, machine::MAX_AXES};

mod execution;
mod persistent;

/**
 * Two statically dispatched sources with fixed, exclusive machine slots.
 *
 * Each tick evaluates unfinished children once, first then second, with
 * identical inputs. A command updates only its owner's slots. Pending
 * retains a stationary reference. Pending after a position change or a
 * nonzero velocity faults the pair. A zero crossing alone cannot authorize
 * a hold. A child must only wait when its own dynamics permit holding.
 *
 * Completion authorizes holding the last position at zero velocity. A
 * changed terminal velocity is published once even if neither child has
 * a new command. Otherwise, without a command the result is pending until
 * both children have completed. Completed children are never polled again.
 *
 * Direct evaluation faults are terminal. An evaluated child may already
 * have advanced, so a failed tick cannot be retried. No command is published on failure. The
 * caller remains responsible for stopping the drives and for settling.
 * The internal execution lifecycle instead coordinates the children's
 * own braking and feedback policies. Use one mode per instance.
 */
pub struct Composite<A, B> {
    first: A,
    second: B,
    assignments: [AxisOwnership; 2],
    ownership: AxisOwnership,
    commands: [Setpoint; MAX_AXES],
    completed: [bool; 2],
    moving: [bool; 2],
    fault: Option<&'static str>,
    state: Execution,
    settling: usize,
}

impl<A: MotionSource, B: MotionSource> Composite<A, B> {
    /**
     * Bind both sources to the machine order of the stationary references.
     *
     * The setup-only check must confirm the same machine and coordinate
     * order, independent control of both groups and compatibility with
     * all held slots. Reject unknown coupling, unsupported transformations
     * and observation-only kinematics. Slot indices alone cannot prove this.
     *
     * # Errors
     *
     * Returns [`Error::Configuration`] for invalid declarations, conflicting
     * slots, nonfinite or moving references, or a failed mechanical check.
     */
    pub fn new(
        first: A,
        second: B,
        stationary: &[Setpoint],
        mechanically_independent: impl FnOnce(AxisOwnership, AxisOwnership) -> bool,
    ) -> Result<Self, Error> {
        let count = stationary.len();
        let assignments = [
            first
                .axis_ownership(count)
                .map_err(|_| Error::Configuration)?,
            second
                .axis_ownership(count)
                .map_err(|_| Error::Configuration)?,
        ];
        let ownership =
            AxisOwnership::disjoint_union(count, assignments).map_err(|_| Error::Configuration)?;
        if stationary
            .iter()
            .any(|point| !point.position.is_finite() || point.velocity != 0.)
            || !mechanically_independent(assignments[0], assignments[1])
        {
            return Err(Error::Configuration);
        }
        let mut commands = [Setpoint::default(); MAX_AXES];
        commands[..count].copy_from_slice(stationary);
        Ok(Self {
            first,
            second,
            assignments,
            ownership,
            commands,
            completed: [false; 2],
            moving: [false; 2],
            fault: None,
            state: Execution::Empty,
            settling: 0,
        })
    }
}

impl<A: MotionSource, B: MotionSource> MotionSource for Composite<A, B> {
    /**
     * Return the union, excluding machine slots held only by the composite.
     */
    fn axis_ownership(&self, axis_count: usize) -> Result<AxisOwnership, AxisOwnershipError> {
        if self.ownership.axis_count() != axis_count {
            return Err(AxisOwnershipError::AxisCountMismatch);
        }
        Ok(self.ownership)
    }

    /**
     * Collect both outcomes before validating or changing the published batch.
     * An explicit child fault takes precedence, first child first on a tie.
     */
    fn evaluate(&mut self, context: CycleContext<'_>) -> MotionOutput<'_> {
        if let Some(code) = self.fault {
            return MotionOutput::Fault(code);
        }
        let count = self.ownership.axis_count();
        if context.feedback.len() != count {
            self.fault = Some("AXIS_COUNT");
            return MotionOutput::Fault("AXIS_COUNT");
        }
        if context.period.is_zero() {
            self.fault = Some("CYCLE_PERIOD");
            return MotionOutput::Fault("CYCLE_PERIOD");
        }
        let outputs = [
            if self.completed[0] {
                MotionOutput::Completed
            } else {
                self.first.evaluate(context)
            },
            if self.completed[1] {
                MotionOutput::Completed
            } else {
                self.second.evaluate(context)
            },
        ];
        if let Err(code) = validate(outputs, self.moving, count) {
            self.fault = Some(code);
            return MotionOutput::Fault(code);
        }
        let commands = &mut self.commands[..count];

        let mut publish = false;
        for (index, output) in outputs.into_iter().enumerate() {
            let axes = self.assignments[index].indices();
            match output {
                MotionOutput::Command(batch) => {
                    self.moving[index] = false;
                    for axis in axes {
                        self.moving[index] |= batch[axis].velocity != 0.
                            || batch[axis].position != commands[axis].position;
                        commands[axis] = batch[axis];
                    }
                    publish = true;
                }
                MotionOutput::Completed if !self.completed[index] => {
                    for axis in axes {
                        publish |= commands[axis].velocity != 0.;
                        commands[axis].velocity = 0.;
                    }
                    self.completed[index] = true;
                }
                _ => {}
            }
        }
        if publish {
            MotionOutput::Command(commands)
        } else if self.completed == [true, true] {
            MotionOutput::Completed
        } else {
            MotionOutput::Pending
        }
    }
}

/**
 * Check finite setpoint fields before committing a child's owned slots.
 */
fn valid_setpoint(point: Setpoint) -> bool {
    point.position.is_finite() && point.velocity.is_finite()
}

/**
 * Reject the entire tick on a child fault, a malformed full batch or
 * a missing command for a moving slot.
 */
fn validate(
    outputs: [MotionOutput<'_>; 2],
    moving: [bool; 2],
    count: usize,
) -> Result<(), &'static str> {
    for output in outputs {
        if let MotionOutput::Fault(code) = output {
            return Err(code);
        }
    }
    for (output, was_moving) in outputs.into_iter().zip(moving) {
        match output {
            MotionOutput::Command(batch) => {
                if batch.len() != count {
                    return Err("AXIS_COUNT");
                }
                if batch.iter().any(|point| !valid_setpoint(*point)) {
                    return Err("INVALID_SETPOINT");
                }
            }
            MotionOutput::Pending if was_moving => {
                return Err("PENDING_WHILE_MOVING");
            }
            _ => {}
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod planned;
