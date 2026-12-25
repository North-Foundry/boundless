//! Bind SDK geometry against a complete stationary machine reference.

use crate::{
    Axis, AxisOwnership, Error, Limits,
    cycle::{
        Sample,
        reactive::{ReactivePath, observation::Publisher, sequence::ReactiveTraversalSequence},
    },
};
use boundless_sdk::{AxisKinematicLimits, TraversalPath, TraversalSequence};

/**
 * Certify the drive bounds once for all paths sharing this axis space.
 */
pub(crate) fn validate(limits: &AxisKinematicLimits, machine: Limits) -> Result<(), Error> {
    if limits.as_slice().iter().any(|axis| {
        axis.max_velocity().is_some_and(|v| v > machine.velocity)
            || axis
                .max_acceleration()
                .is_some_and(|a| a > machine.acceleration)
            || axis
                .max_deceleration()
                .is_some_and(|a| a > machine.acceleration)
            || axis.max_jerk().is_some_and(|j| j > machine.jerk)
    }) {
        return Err(Error::Configuration);
    }
    Ok(())
}

/**
 * Defer machine-specific approval until the operation's full ownership is known.
 */
pub(crate) fn bind(
    path: TraversalPath,
    limits: &AxisKinematicLimits,
    machine: Limits,
    axes: &[Axis],
    sample: &Sample,
) -> Result<ReactivePath, Error> {
    let period = machine.cycle;
    match path {
        TraversalPath::Line(line) => {
            ReactivePath::on_line(axes, line, limits, period, sample, |_| true)
        }
        TraversalPath::Polyline(lines) => {
            ReactivePath::on_polyline(axes, lines, limits, period, sample, |_| true)
        }
        TraversalPath::Arc(arc) => {
            ReactivePath::on_arc(axes, arc, limits, period, sample, |_| true)
        }
        TraversalPath::Mixed(elements) => {
            ReactivePath::on_geometric_path(axes, elements, limits, period, sample, |_| true)
        }
    }
}

/**
 * Bind each SDK geometry with the existing tracker. The machine-specific
 * approval is required once for the full union after all mappings succeed.
 */
pub(crate) fn prepare(
    sequence: TraversalSequence,
    limits: AxisKinematicLimits,
    machine: Limits,
    axes: &[Axis],
    sample: &Sample,
    compatible: impl FnOnce(AxisOwnership) -> bool,
    publisher: Option<Publisher>,
) -> Result<ReactiveTraversalSequence<'static>, Error> {
    validate(&limits, machine)?;
    let mut paths = Vec::with_capacity(sequence.items.len());
    for item in sequence.items {
        let path = bind(item.path, &limits, machine, axes, sample)?;
        paths.push((path, item.config));
    }
    ReactiveTraversalSequence::observed(paths, compatible, publisher)
}
