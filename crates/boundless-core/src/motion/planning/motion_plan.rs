use std::time::Duration;

use boundless_math::Scalar;

use crate::{AxisKinematicLimits, MotionError, TimedMovement, TimedMovementSample};

use super::{
    GeometricPlan, LookAheadStrategy, MotionBoundary, MotionLaw, MotionPlanner, PlanningError,
    SegmentSource,
};

impl MotionPlanner {
    /**
     * Time all effective segments with one law, retaining source attribution.
     */
    pub fn plan_geometry(
        &self,
        geometry: &GeometricPlan,
        limits: &AxisKinematicLimits,
        law: &dyn MotionLaw,
        strategy: &dyn LookAheadStrategy,
    ) -> Result<MotionPlan, PlanningError> {
        let mut plan = self.plan_sequence(geometry.segments(), limits, law, strategy)?;
        plan.set_sources(geometry.sources());
        Ok(plan)
    }

    /**
     * Plan geometry with explicit velocity-only physical endpoint states.
     * The result remains a planning fragment until `into_closed` verifies that
     * both endpoint velocities are exactly zero.
     */
    pub fn plan_geometry_with_boundaries(
        &self,
        geometry: &GeometricPlan,
        limits: &AxisKinematicLimits,
        law: &dyn MotionLaw,
        strategy: &dyn LookAheadStrategy,
        initial: MotionBoundary,
        terminal: MotionBoundary,
    ) -> Result<MotionFragment, PlanningError> {
        let mut fragment = self.plan_sequence_with_boundaries(
            geometry.segments(),
            limits,
            law,
            strategy,
            initial,
            terminal,
        )?;
        fragment.plan.set_sources(geometry.sources());
        Ok(fragment)
    }
}

/// An immutable sequence of timed movements and their planned boundary speeds.
pub struct MotionPlan {
    sources: Option<Vec<SegmentSource>>,
    movements: Vec<TimedMovement>,
    boundary_velocities: Vec<Scalar>,
    end_times: Vec<Duration>,
}

impl MotionPlan {
    /**
     * Attach previously validated geometric attribution to the timed batch.
     */
    pub(super) fn set_sources(&mut self, sources: &[SegmentSource]) {
        self.sources = Some(sources.to_vec());
    }

    /**
     * Resolve an execution movement index to its original programmed block(s).
     */
    pub fn source(&self, index: usize) -> Option<SegmentSource> {
        self.movements.get(index)?;
        Some(
            self.sources
                .as_ref()
                .map_or(SegmentSource::Block(index), |sources| sources[index]),
        )
    }

    /**
     * Assemble movements and boundary speeds while checking cumulative time.
     */
    pub(super) fn assemble(
        movements: Vec<TimedMovement>,
        boundary_velocities: Vec<Scalar>,
    ) -> Result<Self, PlanningError> {
        if movements.is_empty() {
            return Err(PlanningError::EmptySequence);
        }
        let mut elapsed = Duration::ZERO;
        let mut end_times = Vec::with_capacity(movements.len());
        for movement in &movements {
            elapsed = elapsed
                .checked_add(movement.duration())
                .filter(|time| time.as_nanos() <= u64::MAX as u128)
                .ok_or(PlanningError::UnrepresentableDuration)?;
            end_times.push(elapsed);
        }
        Ok(Self {
            sources: None,
            movements,
            boundary_velocities,
            end_times,
        })
    }

    /**
     * Borrow the ordered timed movements in this plan.
     */
    pub fn movements(&self) -> &[TimedMovement] {
        &self.movements
    }

    /**
     * Consume the plan and return its ordered timed movements.
     */
    pub fn into_movements(self) -> Vec<TimedMovement> {
        self.movements
    }

    /**
     * Borrow the planned physical speeds at all movement boundaries.
     */
    pub fn boundary_velocities(&self) -> &[Scalar] {
        &self.boundary_velocities
    }

    /**
     * Return the checked sum of all movement durations.
     */
    pub fn duration(&self) -> Duration {
        *self.end_times.last().expect("a validated plan is nonempty")
    }

    /**
     * Borrow cumulative movement end times measured from plan start.
     */
    pub fn end_times(&self) -> &[Duration] {
        &self.end_times
    }

    /**
     * Sample the movement active at elapsed plan time. A shared endpoint is
     * assigned to the preceding movement.
     */
    pub fn sample_at(&self, elapsed: Duration) -> Result<TimedMovementSample, MotionError> {
        if elapsed > self.duration() {
            return Err(MotionError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration(),
            });
        }
        let movement_index = self
            .end_times
            .partition_point(|&end_time| end_time < elapsed);
        let movement = &self.movements[movement_index];
        let start_time = if movement_index == 0 {
            Duration::ZERO
        } else {
            self.end_times[movement_index - 1]
        };
        movement.sample_at(elapsed - start_time)
    }
}

/// A planned finite sequence whose endpoint velocities may be open.
///
/// It deliberately exposes sampling and planning metadata without exposing
/// timed movements for execution. Convert a rest-to-rest fragment to a
/// `MotionPlan` with `into_closed` before passing it to execution APIs.
pub struct MotionFragment {
    pub(super) plan: MotionPlan,
    pub(super) initial: MotionBoundary,
    pub(super) terminal: MotionBoundary,
}

impl MotionFragment {
    /**
     * Borrow the planned physical boundary velocities, including both ends.
     */
    pub fn boundary_velocities(&self) -> &[Scalar] {
        self.plan.boundary_velocities()
    }

    /**
     * Return the checked sum of movement durations.
     */
    pub fn duration(&self) -> Duration {
        self.plan.duration()
    }

    /**
     * Borrow cumulative movement end times from fragment start.
     */
    pub fn end_times(&self) -> &[Duration] {
        self.plan.end_times()
    }

    /**
     * Resolve an effective movement index to its programmed source.
     */
    pub fn source(&self, index: usize) -> Option<SegmentSource> {
        self.plan.source(index)
    }

    /**
     * Sample the planned movement active at elapsed fragment time.
     */
    pub fn sample_at(&self, elapsed: Duration) -> Result<TimedMovementSample, MotionError> {
        self.plan.sample_at(elapsed)
    }

    /**
     * Read the requested initial and terminal velocity-only states.
     */
    pub fn boundaries(&self) -> (MotionBoundary, MotionBoundary) {
        (self.initial, self.terminal)
    }

    /**
     * Convert this fragment to an executable plan only when both endpoint
     * velocities are exactly zero.
     */
    pub fn into_closed(self) -> Result<MotionPlan, PlanningError> {
        if self.initial.velocity != 0.0 {
            return Err(PlanningError::OpenBoundary {
                endpoint: "initial",
            });
        }
        if self.terminal.velocity != 0.0 {
            return Err(PlanningError::OpenBoundary {
                endpoint: "terminal",
            });
        }
        Ok(self.plan)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{AxisSpace, LinearPath};

    /**
     * Build a one-axis movement with the supplied endpoints and duration.
     */
    fn movement(start: Scalar, target: Scalar, duration: Duration) -> TimedMovement {
        let axis_space = AxisSpace::builder().linear("X").build().unwrap();
        let start = axis_space.position(vec![start]).unwrap();
        let target = axis_space.position(vec![target]).unwrap();
        TimedMovement::new(LinearPath::new(start, target).unwrap(), duration).unwrap()
    }

    /**
     * Reject a plan whose cumulative duration exceeds `Duration::from_nanos(u64::MAX)`.
     */
    #[test]
    fn cumulative_duration_overflow_is_rejected() {
        let movements = vec![
            movement(0.0, 1.0, Duration::from_nanos(u64::MAX)),
            movement(1.0, 2.0, Duration::from_nanos(1)),
        ];

        let result = MotionPlan::assemble(movements, vec![0.0; 3]);

        assert!(matches!(
            result,
            Err(PlanningError::UnrepresentableDuration)
        ));
    }

    /**
     * Preserve cumulative times and assign an exact joint sample to its
     * preceding movement.
     */
    #[test]
    fn cumulative_times_and_exact_joint_sampling() {
        let plan = MotionPlan::assemble(
            vec![
                movement(0.0, 1.0, Duration::from_nanos(7)),
                movement(1.0, 12.0, Duration::from_nanos(11)),
            ],
            vec![0.0; 3],
        )
        .unwrap();

        assert_eq!(plan.duration(), Duration::from_nanos(18));
        assert_eq!(
            plan.end_times(),
            &[Duration::from_nanos(7), Duration::from_nanos(18)]
        );
        assert_eq!(
            plan.sample_at(Duration::from_nanos(7))
                .unwrap()
                .position()
                .as_slice(),
            &[1.0]
        );
        assert_eq!(
            plan.sample_at(Duration::from_nanos(8))
                .unwrap()
                .position()
                .as_slice(),
            &[2.0]
        );
    }
}
