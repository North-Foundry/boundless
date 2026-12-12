//! Standard look-ahead strategies and feed-programmed sequence planning.

use boundless_sdk::{LookAheadStrategy, MotionLaw, PlanningError, PlanningSegment, Scalar};

/// Assign a full stop to every boundary in a sequence.
pub struct ExactStopLookAhead;

impl LookAheadStrategy for ExactStopLookAhead {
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
     * Compute conservative speeds consistent with each segment's
     * backward entry and forward exit reachability.
     */
    fn plan(
        &self,
        segments: &[PlanningSegment],
        caps: &[Scalar],
        law: &dyn MotionLaw,
    ) -> Result<Vec<Scalar>, PlanningError> {
        validate_inputs(segments, caps)?;

        let mut speeds = caps.to_vec();
        for (index, segment) in segments.iter().enumerate() {
            let limit = segment.propagation_limit(law)?;
            speeds[index] = speeds[index].min(limit);
            speeds[index + 1] = speeds[index + 1].min(limit);
        }

        for segment_index in (0..segments.len()).rev() {
            let reachable =
                segments[segment_index].reachable_entry(law, speeds[segment_index + 1])?;
            speeds[segment_index] = speeds[segment_index].min(reachable);
        }

        for segment_index in 0..segments.len() {
            let reachable = segments[segment_index].reachable_exit(law, speeds[segment_index])?;
            speeds[segment_index + 1] = speeds[segment_index + 1].min(reachable);
        }

        Ok(speeds)
    }
}

/**
 * Check sequence size, cap validity, and mandatory zero-speed endpoints.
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
        if !cap.is_finite() || cap < 0.0 || ((index == 0 || index + 1 == expected) && cap != 0.0) {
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
