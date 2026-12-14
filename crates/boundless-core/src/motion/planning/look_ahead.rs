use super::PlanningError;
use crate::{MotionProfile, MotionProfileGenerator, PathLength, ProfileError, ProgressConstraints};
use boundless_math::Scalar;

/// Feasibility and generation for the same normalized, unit-distance law.
/// All speeds here are in reciprocal seconds. The generator must honor every
/// configured derivative limit, including transitions at shared boundaries.
pub trait MotionLaw: MotionProfileGenerator {
    /**
     * Opt into reuse of domain bounds, directional answers and profiles for
     * identical inputs under immutable configuration, including rounded time
     * and all endpoint derivatives. The default assumes no such guarantee.
     */
    fn deterministic(&self) -> bool {
        false
    }

    /**
     * Lower bound on every successful normalized reachable_entry result
     * throughout this domain, including rounding. Zero disables nonzero
     * backward independence proofs. This never selects a speed for execution.
     */
    fn guaranteed_entry(&self, _constraints: &ProgressConstraints) -> Result<Scalar, ProfileError> {
        Ok(0.0)
    }

    /**
     * Promise that every generated segment supplies exactly zero one-sided
     * normalized acceleration at both ends, including moving junctions.
     * This permits explicit zero tangential acceleration requests. The
     * default makes no acceleration promise and accepts only unspecified
     * acceleration. Neither contract supports nonzero acceleration requests.
     */
    fn guarantees_zero_boundary_acceleration(&self) -> bool {
        false
    }

    /**
     * Normalized boundary speed domain for monotone propagation. Clip
     * both ends before applying either directional bound. A law can still
     * generate explicitly selected pairs outside this conservative domain.
     */
    fn propagation_limit(&self, constraints: &ProgressConstraints) -> Result<Scalar, ProfileError> {
        constraints
            .max_velocity()
            .ok_or(ProfileError::InsufficientConstraint {
                parameter: "max_velocity",
            })
    }

    /**
     * Conservative reachable exit bound within the propagation domain.
     * Return UnsupportedConstraint if single-pass propagation is invalid.
     */
    fn reachable_exit(
        &self,
        constraints: &ProgressConstraints,
        entry: Scalar,
    ) -> Result<Scalar, ProfileError>;

    /**
     * Conservative entry bound for the given exit, with the same contract.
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
     * Optionally construct bounded, private state for one streaming session.
     * Returning None uses the finite strategy on the mutable window.
     */
    fn incremental(
        &self,
        _law: &dyn MotionLaw,
    ) -> Option<Box<dyn super::IncrementalLookAhead + '_>> {
        None
    }

    /**
     * Optional independent proof for a finite strategy, after selection.
     * The claim covers both velocities of every indicated segment under
     * every valid extension. Unknown successors may force an exact stop.
     */
    fn certified_prefix(
        &self,
        _segments: &[PlanningSegment],
        _caps: &[Scalar],
        _speeds: &[Scalar],
        _law: &dyn MotionLaw,
    ) -> usize {
        0
    }

    /**
     * Optionally report each strict reduction during selection. The return
     * value must match plan for identical inputs. The default makes no
     * claims about how the strategy obtained its speeds.
     */
    fn plan_with_observer(
        &self,
        segments: &[PlanningSegment],
        caps: &[Scalar],
        law: &dyn MotionLaw,
        _observe: &mut dyn FnMut(usize, super::VelocityReduction),
    ) -> Result<Vec<Scalar>, PlanningError> {
        self.plan(segments, caps, law)
    }

    /**
     * Return N+1 nonnegative speeds in path units per second bounded by
     * caps. A zero cap is a mandatory stop; nonzero endpoint caps represent
     * required boundary speeds that the planner verifies without clipping.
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
     * Return the common physical entry and exit limit for propagation.
     */
    pub fn propagation_limit(&self, law: &dyn MotionLaw) -> Result<Scalar, PlanningError> {
        self.physical(law.propagation_limit(&self.constraints)?)
    }

    /**
     * Convert the law's uniform lower bound using the same rounding as
     * actual reachability. An unrepresentable bound proves nothing.
     */
    pub fn guaranteed_entry(&self, law: &dyn MotionLaw) -> Scalar {
        law.guaranteed_entry(&self.constraints)
            .ok()
            .and_then(|floor| self.physical(floor).ok())
            .unwrap_or(0.0)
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
     * Convert an upper bound conservatively. If multiplication overflows,
     * every representable physical speed is below the mathematical cap.
     * Round down when division back to progress would exceed the bound.
     */
    pub(super) fn physical(&self, speed: Scalar) -> Result<Scalar, PlanningError> {
        if !speed.is_finite() || speed < 0.0 {
            return Err(ProfileError::NumericalFailure {
                operation: "invalid normalized velocity bound",
            }
            .into());
        }
        let physical = (speed * self.length()).min(Scalar::MAX);
        let bound = if physical / self.length() > speed {
            physical.next_down()
        } else {
            physical
        };
        check_conversion(speed, bound)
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
