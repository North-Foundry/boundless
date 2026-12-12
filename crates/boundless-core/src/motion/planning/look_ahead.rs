use super::PlanningError;
use crate::{MotionProfile, MotionProfileGenerator, PathLength, ProfileError, ProgressConstraints};
use boundless_math::Scalar;

/// Feasibility and generation for the same normalized, unit-distance law.
/// All speeds here are in reciprocal seconds. The generator must honor every
/// configured derivative limit, including transitions at shared boundaries.
pub trait MotionLaw: MotionProfileGenerator {
    /**
     * Stable application-level law identifier for axis compatibility checks.
     */
    fn name(&self) -> &str;

    /**
     * Maximum reachable exit speed, capped by the velocity limit. Return
     * UnsupportedConstraint if monotone, single-pass propagation is invalid.
     */
    fn reachable_exit(
        &self,
        constraints: &ProgressConstraints,
        entry: Scalar,
    ) -> Result<Scalar, ProfileError>;

    /**
     * Maximum entry speed allowing the given exit, with the same contract.
     */
    fn reachable_entry(
        &self,
        constraints: &ProgressConstraints,
        exit: Scalar,
    ) -> Result<Scalar, ProfileError>;

    /**
     * Build the executable curve, rejecting infeasible boundary pairs.
     * Its one-sided endpoint velocities must agree with the requested speeds.
     */
    fn generate_between(
        &self,
        constraints: &ProgressConstraints,
        entry: Scalar,
        exit: Scalar,
    ) -> Result<Box<dyn MotionProfile>, ProfileError>;
}

/// A finite batch strategy chooses one physical velocity per junction.
pub trait LookAheadStrategy {
    /**
     * Return N+1 nonnegative speeds in path units per second bounded by
     * caps. A zero cap is a mandatory stop, including both batch ends.
     */
    fn plan(
        &self,
        segments: &[PlanningSegment],
        caps: &[Scalar],
        law: &dyn MotionLaw,
    ) -> Result<Vec<Scalar>, PlanningError>;
}

/// Measured segment and projected constraints supplied to a strategy.
#[derive(Clone, Debug)]
pub struct PlanningSegment {
    pub(super) length: PathLength,
    pub(super) constraints: ProgressConstraints,
}

impl PlanningSegment {
    /**
     * Measured length in the common path unit.
     */
    pub fn length(&self) -> Scalar {
        self.length.value()
    }

    /**
     * Physical measurement including the metric unit.
     */
    pub fn path_length(&self) -> &PathLength {
        &self.length
    }

    /**
     * Normalized limits including the programmed feed cap.
     */
    pub fn constraints(&self) -> &ProgressConstraints {
        &self.constraints
    }

    /**
     * Propagate a physical exit speed backward under the selected law.
     */
    pub fn reachable_entry(
        &self,
        law: &dyn MotionLaw,
        exit: Scalar,
    ) -> Result<Scalar, PlanningError> {
        self.physical(law.reachable_entry(&self.constraints, self.normalized(exit)?)?)
    }

    /**
     * Propagate a physical entry speed forward under the selected law.
     */
    pub fn reachable_exit(
        &self,
        law: &dyn MotionLaw,
        entry: Scalar,
    ) -> Result<Scalar, PlanningError> {
        self.physical(law.reachable_exit(&self.constraints, self.normalized(entry)?)?)
    }

    /**
     * Convert to normalized speed without losing a moving boundary.
     */
    pub(super) fn normalized(&self, speed: Scalar) -> Result<Scalar, PlanningError> {
        check_conversion(speed, speed / self.length())
    }

    /**
     * Convert a law result to physical speed without overflow or underflow.
     */
    pub(super) fn physical(&self, speed: Scalar) -> Result<Scalar, PlanningError> {
        check_conversion(speed, speed * self.length())
    }
}

/**
 * Require a finite nonnegative conversion that preserves exact stops.
 */
fn check_conversion(input: Scalar, output: Scalar) -> Result<Scalar, PlanningError> {
    if !output.is_finite() || output < 0.0 || (input != 0.0 && output == 0.0) {
        return Err(ProfileError::NumericalFailure {
            operation: "boundary velocity conversion",
        }
        .into());
    }
    Ok(output)
}
