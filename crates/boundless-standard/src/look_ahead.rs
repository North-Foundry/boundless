//! Standard look-ahead strategies and feed-programmed sequence planning.

use crate::streaming::{IncrementalStops, Propagation};
use boundless_sdk::{IncrementalLookAhead, VelocityReduction};
use boundless_sdk::{LookAheadStrategy, MotionLaw, PlanningError, PlanningSegment, Scalar};

/// Assign a full stop to every boundary in a sequence.
pub struct ExactStopLookAhead;

impl LookAheadStrategy for ExactStopLookAhead {
    /**
     * Create independent state for each streaming session.
     */
    fn incremental(&self, _law: &dyn MotionLaw) -> Option<Box<dyn IncrementalLookAhead + '_>> {
        Some(Box::new(IncrementalStops))
    }

    /**
     * Return zero speed at all boundaries after validating the supplied caps.
     */
    fn plan(
        &self,
        segments: &[PlanningSegment],
        caps: &[Scalar],
        _law: &dyn MotionLaw,
    ) -> Result<Vec<Scalar>, PlanningError> {
        validate_inputs(segments, caps)?;
        Ok(vec![0.0; caps.len()])
    }
}

/// Propagate boundary speed limits backward and then forward.
pub struct ForwardBackwardLookAhead;

impl LookAheadStrategy for ForwardBackwardLookAhead {
    /**
     * Create independent state for each streaming session.
     */
    fn incremental(&self, law: &dyn MotionLaw) -> Option<Box<dyn IncrementalLookAhead + '_>> {
        law.deterministic()
            .then(|| Box::<Propagation>::default() as Box<dyn IncrementalLookAhead>)
    }

    /**
     * Compute conservative speeds consistent with each segment's
     * backward entry and forward exit reachability.
     */
    fn plan(
        &self,
        segments: &[PlanningSegment],
        caps: &[Scalar],
        law: &dyn MotionLaw,
    ) -> Result<Vec<Scalar>, PlanningError> {
        propagate(segments, caps, law, |_, _| {})
    }

    /**
     * Emit only reductions actually applied by a pass.
     */
    fn plan_with_observer(
        &self,
        segments: &[PlanningSegment],
        caps: &[Scalar],
        law: &dyn MotionLaw,
        observe: &mut dyn FnMut(usize, VelocityReduction),
    ) -> Result<Vec<Scalar>, PlanningError> {
        propagate(segments, caps, law, observe)
    }
}

/**
 * Share selection logic. A no-op observer compiles away on the default path.
 */
fn propagate(
    segments: &[PlanningSegment],
    caps: &[Scalar],
    law: &dyn MotionLaw,
    mut observe: impl FnMut(usize, VelocityReduction),
) -> Result<Vec<Scalar>, PlanningError> {
    validate_inputs(segments, caps)?;

    let mut speeds = caps.to_vec();
    let mut reduce = |speeds: &mut [Scalar], index: usize, limit: Scalar, reason| {
        if limit < speeds[index] {
            speeds[index] = limit;
            observe(index, reason);
        }
    };
    for (index, segment) in segments.iter().enumerate() {
        let limit = segment.propagation_limit(law)?;
        reduce(&mut speeds, index, limit, VelocityReduction::LawDomain);
        reduce(&mut speeds, index + 1, limit, VelocityReduction::LawDomain);
    }

    for segment_index in (0..segments.len()).rev() {
        let reachable = segments[segment_index].reachable_entry(law, speeds[segment_index + 1])?;
        reduce(
            &mut speeds,
            segment_index,
            reachable,
            VelocityReduction::BackwardBraking,
        );
    }

    for segment_index in 0..segments.len() {
        let reachable = segments[segment_index].reachable_exit(law, speeds[segment_index])?;
        reduce(
            &mut speeds,
            segment_index + 1,
            reachable,
            VelocityReduction::ForwardAcceleration,
        );
    }

    Ok(speeds)
}

/**
 * Check sequence size and finite nonnegative physical boundary caps.
 */
fn validate_inputs(segments: &[PlanningSegment], caps: &[Scalar]) -> Result<(), PlanningError> {
    if segments.is_empty() {
        return Err(PlanningError::EmptySequence);
    }
    let expected = segments.len() + 1;
    if caps.len() != expected {
        return Err(PlanningError::BoundaryCount {
            expected,
            actual: caps.len(),
        });
    }
    for (index, &cap) in caps.iter().enumerate() {
        if !cap.is_finite() || cap < 0.0 {
            return Err(PlanningError::InvalidBoundary { index });
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::{ExactStopLookAhead, ForwardBackwardLookAhead};
    use boundless_sdk::{LookAheadStrategy, PlanningError};

    /**
     * Reject an empty batch before either strategy attempts boundary access.
     */
    #[test]
    fn both_strategies_reject_empty_sequences() {
        let caps = [];
        assert!(matches!(
            ExactStopLookAhead.plan(&[], &caps, &crate::TrapezoidalProfileGenerator),
            Err(PlanningError::EmptySequence)
        ));
        assert!(matches!(
            ForwardBackwardLookAhead.plan(&[], &caps, &crate::TrapezoidalProfileGenerator),
            Err(PlanningError::EmptySequence)
        ));
    }
}
