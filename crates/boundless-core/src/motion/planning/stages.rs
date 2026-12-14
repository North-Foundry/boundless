use std::time::Duration;

use boundless_math::{Scalar, Tolerance};

use super::{
    JunctionCondition, MotionBlock, MotionLaw, MotionPlanner, PlanningError, PlanningSegment,
    junction,
};
use crate::{AxisKinematicLimits, MotionError, MotionTiming, TimedMovement};

impl MotionPlanner {
    /**
     * Check connectivity before measuring and projecting immutable geometry.
     * Return the local cap separately from the preceding junction restriction.
     */
    pub(super) fn prepare_segment(
        &self,
        block: &MotionBlock,
        limits: &AxisKinematicLimits,
        index: usize,
        previous: Option<(&MotionBlock, &PlanningSegment)>,
    ) -> Result<(PlanningSegment, Scalar, JunctionCondition), PlanningError> {
        if let Some((left, _)) = previous {
            let start = block.path.endpoints().0;
            let target = left.path.endpoints().1;
            if !target.axis_space().is_compatible(start.axis_space()) {
                return Err(MotionError::IncompatibleAxisSpace.into());
            }
            if target != start {
                return Err(PlanningError::Disconnected { index });
            }
        }
        let (length, constraints) = self.prepare_geometry(&block.path, block.feed, limits)?;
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
        let condition = match previous {
            None => JunctionCondition::Endpoint,
            Some((_, prior)) if prior.path_length().unit() != segment.path_length().unit() => {
                return Err(PlanningError::IncompatibleUnits { index });
            }
            Some((left, _)) if left.requires_stop() => JunctionCondition::MandatoryStop,
            Some((left, prior)) => {
                junction::assess(&left.path, prior.length(), &block.path, segment.length())
            }
        };
        Ok((segment, speed, condition))
    }
}

impl JunctionCondition {
    /**
     * Combine neighboring physical caps, preserving exact stops.
     */
    pub(super) fn cap(self, left: Scalar, right: Scalar) -> Scalar {
        match self {
            Self::Endpoint => right,
            Self::Continuous => left.min(right),
            _ => 0.0,
        }
    }
}

impl PlanningSegment {
    /**
     * Fit the chosen physical pair on the law's time grid and verify its
     * realized one-sided derivatives before the movement can be published.
     */
    pub(super) fn fit(
        &self,
        block: &MotionBlock,
        law: &dyn MotionLaw,
        index: usize,
        pair: [Scalar; 2],
        zero_acceleration: bool,
    ) -> Result<(TimedMovement, [Scalar; 2]), PlanningError> {
        let entry = self.normalized(pair[0])?;
        let exit = self.normalized(pair[1])?;
        let profile = law.generate_between(&self.constraints, entry, exit)?;
        let movement = TimedMovement::from_plan_with_profile(
            block.path.clone(),
            profile,
            MotionTiming::FeedRate(block.feed),
            Some(self.length.clone()),
        )?;
        let realized = validate_endpoints(&movement, index, pair, zero_acceleration)?;
        Ok((movement, realized))
    }
}

/**
 * Check one-sided derivatives against the authoritative physical junction
 * velocities. Relative-only tolerance preserves exact stops.
 */
fn validate_endpoints(
    movement: &TimedMovement,
    index: usize,
    speeds: [Scalar; 2],
    zero_acceleration: bool,
) -> Result<[Scalar; 2], PlanningError> {
    let mut velocities = [0.0; 2];
    let tolerance = Tolerance::new(0.0, 16.0 * Scalar::EPSILON).expect("constant tolerance");
    let length = movement
        .path_length()
        .expect("feed motion is measured")
        .value();
    for (boundary, time) in [(index, Duration::ZERO), (index + 1, movement.duration())] {
        let expected = speeds[boundary - index];
        let sample = movement.profile_sample_at(time)?;
        if zero_acceleration && sample.acceleration() != Some(0.0) {
            return Err(crate::ProfileError::InfeasibleProfile {
                reason: "motion law did not supply guaranteed zero boundary acceleration",
            }
            .into());
        }
        let velocity = sample
            .velocity()
            .ok_or(PlanningError::InvalidBoundary { index: boundary })?;
        velocities[boundary - index] = velocity;
        let physical_velocity = velocity * length;
        if !velocity.is_finite()
            || velocity < 0.0
            || !physical_velocity.is_finite()
            || (velocity == 0.0) != (expected == 0.0)
            || !tolerance.matches(physical_velocity, expected)
        {
            return Err(PlanningError::InvalidBoundary { index: boundary });
        }
    }
    Ok(velocities)
}
