use std::time::Duration;

use boundless_math::{Scalar, Tolerance};

use super::{
    LookAheadStrategy, MotionBlock, MotionLaw, MotionPlan, MotionPlanner, PlanningError,
    PlanningSegment, junction,
};
use crate::{AxisKinematicLimits, MotionError, MotionTiming, TimedMovement};

impl MotionPlanner {
    /**
     * Plan a finite, nonempty sequence starting and ending at rest. Every
     * block keeps its programmed geometry, index and requested feed.
     * The same metric, axis configuration and motion law apply throughout.
     */
    pub fn plan_sequence(
        &self,
        blocks: &[MotionBlock],
        limits: &AxisKinematicLimits,
        law: &dyn MotionLaw,
        strategy: &dyn LookAheadStrategy,
    ) -> Result<MotionPlan, PlanningError> {
        if blocks.is_empty() {
            return Err(PlanningError::EmptySequence);
        }
        let mut segments: Vec<PlanningSegment> = Vec::with_capacity(blocks.len());
        let mut caps = vec![0.0; blocks.len() + 1];
        for (index, block) in blocks.iter().enumerate() {
            let (start, target) = block.path.endpoints();
            if index > 0 {
                let previous = blocks[index - 1].path.endpoints().1;
                if !previous.axis_space().is_compatible(start.axis_space()) {
                    return Err(MotionError::IncompatibleAxisSpace.into());
                }
                if previous != start {
                    return Err(PlanningError::Disconnected { index });
                }
            }
            let (length, constraints) = self.prepare_linear(&block.path, block.feed, limits)?;
            if segments
                .first()
                .is_some_and(|first| first.path_length().unit() != length.unit())
            {
                return Err(PlanningError::IncompatibleUnits { index });
            }
            for (axis, required) in &block.axis_laws {
                if start.as_slice()[*axis] != target.as_slice()[*axis] && required != law.name() {
                    return Err(PlanningError::IncompatibleLaw {
                        index,
                        axis: *axis,
                        required: required.clone(),
                        selected: law.name().to_owned(),
                    });
                }
            }
            let segment = PlanningSegment {
                length,
                constraints,
            };
            let speed = segment
                .physical(
                    constraints
                        .max_velocity()
                        .expect("feed always supplies a velocity"),
                )?
                .min(block.feed.per_second());
            if index > 0 {
                let previous = &blocks[index - 1];
                caps[index] = if !previous.stop
                    && junction::continuous(
                        &previous.path,
                        segments[index - 1].length(),
                        &block.path,
                        segment.length(),
                    ) {
                    speed.min(caps[index])
                } else {
                    0.0
                };
            }
            caps[index + 1] = speed;
            segments.push(segment);
        }
        caps[blocks.len()] = 0.0;
        let speeds = strategy.plan(&segments, &caps, law)?;
        validate_boundaries(&speeds, &caps)?;
        let mut movements = Vec::with_capacity(blocks.len());
        for (index, (block, segment)) in blocks.iter().zip(segments).enumerate() {
            let entry = segment.normalized(speeds[index])?;
            let exit = segment.normalized(speeds[index + 1])?;
            let profile = law.generate_between(&segment.constraints, entry, exit)?;
            let movement = TimedMovement::from_plan_with_profile(
                block.path.clone(),
                profile,
                MotionTiming::FeedRate(block.feed),
                Some(segment.length),
            )?;
            validate_endpoints(&movement, index, &speeds)?;
            movements.push(movement);
        }
        MotionPlan::assemble(movements, speeds)
    }
}

/**
 * Check one-sided derivatives against the authoritative physical junction
 * velocities. Division, construction and multiplication each round. A
 * relative-only budget keeps exact stops exact.
 */
fn validate_endpoints(
    movement: &TimedMovement,
    index: usize,
    speeds: &[Scalar],
) -> Result<(), PlanningError> {
    let tolerance = Tolerance::new(0.0, 16.0 * Scalar::EPSILON).expect("constant tolerance");
    let length = movement
        .path_length()
        .expect("feed motion is measured")
        .value();
    for (boundary, time) in [(index, Duration::ZERO), (index + 1, movement.duration())] {
        let expected = speeds[boundary];
        let velocity = movement
            .profile_sample_at(time)?
            .velocity()
            .ok_or(PlanningError::InvalidBoundary { index: boundary })?;
        if (velocity == 0.0) != (expected == 0.0) || !tolerance.matches(velocity * length, expected)
        {
            return Err(PlanningError::InvalidBoundary { index: boundary });
        }
    }
    Ok(())
}

/**
 * Check external strategy output before indexing or invoking a generator.
 */
fn validate_boundaries(speeds: &[Scalar], caps: &[Scalar]) -> Result<(), PlanningError> {
    if speeds.len() != caps.len() {
        return Err(PlanningError::BoundaryCount {
            expected: caps.len(),
            actual: speeds.len(),
        });
    }
    for (index, (&speed, &cap)) in speeds.iter().zip(caps).enumerate() {
        if !(0.0..=cap).contains(&speed) {
            return Err(PlanningError::InvalidBoundary { index });
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Never let an external strategy override feed, stop or sign restrictions.
     */
    #[test]
    fn rejects_invalid_strategy_speeds() {
        let caps = [0.0, 1.0, 0.0];
        for (index, value) in [
            (0, Scalar::MIN_POSITIVE),
            (1, Scalar::NAN),
            (1, Scalar::INFINITY),
            (1, -1.0),
            (1, 1.0_f64.next_up()),
            (2, 1.0),
        ] {
            let mut speeds = caps;
            speeds[index] = value;
            assert_eq!(
                validate_boundaries(&speeds, &caps),
                Err(PlanningError::InvalidBoundary { index })
            );
        }
    }
}
