//! Setup-time binding and dispatch to the existing execution owners.

use super::*;
use crate::cycle::{
    path_clock::Clock,
    reactive::{FinitePath, sequence::ReactiveTraversalSequence},
};
use crate::{controller::traversals, producer::Stream};
use boundless_sdk::{Path, PathElement, TraversalPath};

pub(super) enum Source {
    Instruction(instruction::Instruction),
    Planned(Box<(Clock, Option<Stream>)>),
    Reactive(Box<FinitePath>),
    Traversal(Box<ReactiveTraversalSequence<'static>>, usize),
}

impl Source {
    /**
     * Advance a private setup reference, never the live exchange image.
     * Traversals finish at their entry position, even after retries.
     */
    pub(super) fn bind(
        operation: MotionOperation,
        axes: &[Axis],
        machine: Limits,
        reference: &mut Sample,
    ) -> Result<Self, Error> {
        Ok(match operation {
            MotionOperation::Planned(_) => return Err(Error::Configuration),
            MotionOperation::Reactive {
                path,
                limits,
                channel,
                max_advance_velocity,
                max_retract_velocity,
            } => {
                traversals::validate(&limits, machine)?;
                let end = endpoint(&path, limits.axis_space().dimension())?;
                let path = traversals::bind(path, &limits, machine, axes, reference)?;
                path.project_end(&end, reference)?;
                Self::Reactive(Box::new(path.finite(
                    channel,
                    max_advance_velocity,
                    max_retract_velocity,
                )?))
            }
            MotionOperation::Traversal { sequence, limits } => {
                let count = sequence.items.len();
                let source = traversals::prepare(
                    sequence,
                    limits,
                    machine,
                    axes,
                    reference,
                    |_| true,
                    None,
                )?;
                Self::Traversal(Box::new(source), count)
            }
        })
    }

    /**
     * Return the concrete execution's lifecycle and fault without polling HAL.
     */
    pub(super) fn status(&self) -> (Execution, Option<&'static str>) {
        match self {
            Self::Instruction(i) => i.status(),
            Self::Planned(pair) => pair.0.status(),
            Self::Reactive(path) => path.status(),
            Self::Traversal(sequence, _) => sequence.status(),
        }
    }

    /**
     * Classify the active child for non-cyclic observers.
     */
    pub(super) fn kind(&self) -> OperationKind {
        match self {
            Self::Instruction(_) => OperationKind::Instruction,
            Self::Planned(_) => OperationKind::Planned,
            Self::Reactive(_) => OperationKind::Reactive,
            Self::Traversal(..) => OperationKind::Traversal,
        }
    }

    /**
     * Translate the unit start into a move of the already prepared stream.
     * The clock retains it through completion, stop and fault.
     */
    pub(super) fn apply(&mut self, action: Action<()>, sample: &Sample) {
        match self {
            Self::Instruction(i) => i.apply(action),
            Self::Planned(pair) => match action {
                Action::Start(()) => {
                    if let Some(stream) = pair.1.take() {
                        pair.0.start_prepared(stream, sample);
                    }
                }
                Action::Pause => pair.0.apply(Action::Pause, sample),
                Action::Resume => pair.0.apply(Action::Resume, sample),
                Action::Stop => pair.0.apply(Action::Stop, sample),
            },
            Self::Reactive(path) => path.apply(action, sample),
            Self::Traversal(sequence, _) => sequence.apply(action, sample),
        }
    }

    /**
     * Preserve the child's command commit and braking policy.
     */
    pub(super) fn prepare(&mut self, sample: &mut Sample, count: usize, period: Duration) {
        match self {
            Self::Instruction(_) => {}
            Self::Planned(pair) => pair.0.prepare(sample, count, period),
            Self::Reactive(path) => path.prepare(sample, count, period),
            Self::Traversal(sequence, _) => sequence.prepare(sample, count, period),
        }
    }

    /**
     * Publish at most two changed traversal items per exchange.
     */
    pub(super) fn settle(
        &mut self,
        sample: &Sample,
        count: usize,
        seconds: f64,
        publisher: &mut Publisher,
    ) {
        match self {
            Self::Instruction(i) => i.prepare(),
            Self::Planned(pair) => pair.0.settle(sample, count, seconds),
            Self::Reactive(path) => path.settle(sample, count, seconds),
            Self::Traversal(sequence, _) => {
                sequence.settle_observed(sample, count, seconds, Some(publisher))
            }
        }
    }
}

impl MotionSource for Source {
    /**
     * Check the actual mapping established by each source.
     */
    fn axis_ownership(&self, count: usize) -> Result<AxisOwnership, AxisOwnershipError> {
        match self {
            Self::Instruction(_) => AxisOwnership::all(count),
            Self::Planned(pair) => pair.0.axis_ownership(count),
            Self::Reactive(path) => path.axis_ownership(count),
            Self::Traversal(sequence, _) => sequence.axis_ownership(count),
        }
    }

    /**
     * Evaluate the selected tracker without advancing the operation index.
     */
    fn evaluate(&mut self, context: CycleContext<'_>) -> MotionOutput<'_> {
        match self {
            Self::Instruction(_) => MotionOutput::Pending,
            Self::Planned(pair) => pair.0.evaluate(context),
            Self::Reactive(path) => path.evaluate(context),
            Self::Traversal(sequence, _) => sequence.evaluate(context),
        }
    }
}

/**
 * Sample the last geometry exactly once during setup, before ownership of
 * the geometry moves into the tracker. No extra storage survives setup.
 */
fn endpoint(path: &TraversalPath, dimensions: usize) -> Result<Vec<f64>, Error> {
    let last: &dyn Path = match path {
        TraversalPath::Line(line) => line,
        TraversalPath::Polyline(lines) => lines.last().ok_or(Error::Configuration)?,
        TraversalPath::Arc(arc) => arc,
        TraversalPath::Mixed(elements) => match elements.last().ok_or(Error::Configuration)? {
            PathElement::Line(line) => line,
            PathElement::Arc(arc) => arc,
        },
    };
    let mut end = vec![0.; dimensions];
    last.sample(1., &mut end)
        .map_err(|_| Error::Configuration)?;
    Ok(end)
}
