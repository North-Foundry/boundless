use boundless_sdk::*;

use super::{TrapezoidalVelocityProfile, timing::validate_boundary};

/// Builds trapezoidal or triangular profiles from normalized constraints.
///
/// A finite jerk constraint is rejected because acceleration is discontinuous
/// at this generator's phase boundaries.
pub struct TrapezoidalProfileGenerator;

impl MotionProfileGenerator for TrapezoidalProfileGenerator {
    /**
     * Require velocity, acceleration, and deceleration and reject finite jerk.
     */
    fn generate(
        &self,
        constraints: &ProgressConstraints,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        let (velocity, acceleration, deceleration) = validate_constraints(constraints)?;
        Ok(Box::new(TrapezoidalVelocityProfile::new(
            velocity,
            acceleration,
            deceleration,
        )?))
    }
}

impl MotionLaw for TrapezoidalProfileGenerator {
    /**
     * The unit law has no mutable configuration and returns the same result
     * for identical constraints and boundary speeds.
     */
    fn deterministic(&self) -> bool {
        true
    }

    /**
     * Bound every backward result from below over the propagation domain.
     * `upper` in `reachable_speed` is at most `grid_cap`; substituting that
     * cap into the identical `powi(3)` reserve expression bounds its actual
     * binary64 reserve from above. The resulting second hypot leg is thus a
     * lower bound for every exit in-domain. `reachable_speed` checks that the
     * actual hypot result is at least its second leg; this method returns the
     * second leg directly, clipped to the output cap, without rounding it up.
     */
    fn guaranteed_entry(&self, constraints: &ProgressConstraints) -> Result<Scalar, ProfileError> {
        let (velocity, acceleration, deceleration) = validate_constraints(constraints)?;
        let grid_cap = grid_limit(deceleration, acceleration, velocity);
        if grid_cap == 0.0 {
            return Ok(0.0);
        }

        // Use the identical shared, explicitly multiplied cube expression as
        // `reachable_speed`, so overflow or underflow is handled consistently.
        let reserve_upper = grid_reserve(grid_cap, deceleration);
        if !reserve_upper.is_finite() || !(0.0..1.0).contains(&reserve_upper) {
            return Ok(0.0);
        }
        let increment = 2.0_f64.sqrt() * deceleration.sqrt();
        let second_leg = increment * (1.0 - reserve_upper).sqrt();
        if !second_leg.is_finite() || second_leg < 0.0 {
            return Ok(0.0);
        }
        Ok(second_leg.min(grid_cap))
    }

    /**
     * Restrict both junctions to the monotone nanosecond-grid envelope.
     */
    fn propagation_limit(&self, constraints: &ProgressConstraints) -> Result<Scalar, ProfileError> {
        let (cap, acceleration, deceleration) = validate_constraints(constraints)?;
        Ok(grid_limit(acceleration, deceleration, cap))
    }

    /**
     * Bound the exit speed after one unit of acceleration distance.
     */
    fn reachable_exit(
        &self,
        constraints: &ProgressConstraints,
        entry: Scalar,
    ) -> Result<Scalar, ProfileError> {
        let (velocity, acceleration, deceleration) = validate_constraints(constraints)?;
        validate_boundary("entry", entry, velocity)?;
        reachable_speed(entry, acceleration, deceleration, velocity)
    }

    /**
     * Bound the entry speed before one unit of deceleration distance.
     */
    fn reachable_entry(
        &self,
        constraints: &ProgressConstraints,
        exit: Scalar,
    ) -> Result<Scalar, ProfileError> {
        let (velocity, acceleration, deceleration) = validate_constraints(constraints)?;
        validate_boundary("exit", exit, velocity)?;
        reachable_speed(exit, deceleration, acceleration, velocity)
    }

    /**
     * Construct a boundary-constrained profile; construction checks feasibility.
     */
    fn generate_between(
        &self,
        constraints: &ProgressConstraints,
        entry: Scalar,
        exit: Scalar,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        let (velocity, acceleration, deceleration) = validate_constraints(constraints)?;
        Ok(Box::new(TrapezoidalVelocityProfile::with_boundaries(
            velocity,
            acceleration,
            deceleration,
            entry,
            exit,
        )?))
    }
}

/**
 * Conservative monotone envelope on the nanosecond grid. For the faster
 * endpoint v, reserve 2*v³*quantum/a of unit travel for a delayed ramp.
 * Near equal speeds a dip must also fit, hence v³ <= h/(8*quantum), where
 * h is the reciprocal sum of the two reciprocal slope limits. The second
 * cap keeps the squared envelope nondecreasing (1 - 6*v*quantum >= 0).
 * See planning.md for the two area bounds.
 */
fn grid_limit(limit: Scalar, opposite: Scalar, cap: Scalar) -> Scalar {
    let smaller = limit.min(opposite);
    let ratio = smaller / limit.max(opposite);
    let grid_cap = cap.min(1.0 / (6.0 * QUANTUM));
    // Divide in this order to avoid overflowing h/quantum at extreme slopes.
    let denominator = 8.0 * QUANTUM * (1.0 + ratio);
    if grid_cap.powi(3) * denominator <= smaller {
        grid_cap
    } else {
        (smaller / denominator).cbrt()
    }
}

const QUANTUM: Scalar = 1.0e-9;

/**
 * Bound the opposite speed only when the given fixed boundary belongs
 * to the propagation domain. A larger fixed boundary needs direct fitting.
 */
fn reachable_speed(
    known: Scalar,
    limit: Scalar,
    opposite: Scalar,
    cap: Scalar,
) -> Result<Scalar, ProfileError> {
    let grid_cap = grid_limit(limit, opposite, cap);
    if known > grid_cap && known.to_bits() - grid_cap.to_bits() > 8 {
        return Err(ProfileError::UnsupportedConstraint {
            parameter: "boundary outside propagation domain",
        });
    }
    if known >= grid_cap {
        return Ok(grid_cap);
    }
    let increment = 2.0_f64.sqrt() * limit.sqrt();
    let upper = known.hypot(increment).min(grid_cap);
    let reserve = grid_reserve(upper, limit);
    let second_leg = increment * (1.0 - reserve).sqrt();
    let reachable = known.hypot(second_leg);
    if !reachable.is_finite() || reachable < second_leg {
        return Err(ProfileError::NumericalFailure {
            operation: "trapezoidal reachability hypot lower bound",
        });
    }
    Ok(reachable.min(grid_cap))
}

/**
 * Shared monotone reserve expression. The operation order is intentionally
 * identical wherever the bound is evaluated.
 */
fn grid_reserve(speed: Scalar, limit: Scalar) -> Scalar {
    let square = speed * speed;
    let cube = square * speed;
    2.0 * QUANTUM * cube / limit
}

/**
 * Validate required limits and unsupported jerk consistently for generation
 * and both reachability directions.
 */
fn validate_constraints(
    constraints: &ProgressConstraints,
) -> Result<(Scalar, Scalar, Scalar), ProfileError> {
    if constraints.max_jerk().is_some() {
        return Err(ProfileError::UnsupportedConstraint {
            parameter: "max_jerk",
        });
    }
    let velocity = constraints
        .max_velocity()
        .ok_or(ProfileError::InsufficientConstraint {
            parameter: "max_velocity",
        })?;
    let acceleration =
        constraints
            .max_acceleration()
            .ok_or(ProfileError::InsufficientConstraint {
                parameter: "max_acceleration",
            })?;
    let deceleration =
        constraints
            .max_deceleration()
            .ok_or(ProfileError::InsufficientConstraint {
                parameter: "max_deceleration",
            })?;
    Ok((velocity, acceleration, deceleration))
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Construct complete normalized constraints with optional velocity cap.
     */
    fn constraints(velocity: Option<Scalar>) -> ProgressConstraints {
        ProgressConstraints::new(velocity, Some(4.0), Some(9.0), None).unwrap()
    }

    /**
     * Reachability uses unit distance, asymmetric limits, and caps each result.
     */
    #[test]
    fn reachability_is_hypot_based_and_capped() {
        let law = TrapezoidalProfileGenerator;
        let constraints = constraints(Some(10.0));
        for (speed, limit) in [
            (law.reachable_exit(&constraints, 3.0).unwrap(), 4.0),
            (law.reachable_entry(&constraints, 3.0).unwrap(), 9.0),
        ] {
            let ideal = (9.0_f64 + 2.0 * limit).sqrt();
            assert!(speed <= ideal + 4.0 * Scalar::EPSILON);
            assert!(speed >= ideal - 1e-6);
            let ramp_distance = (speed - 3.0).powi(2) / (2.0 * limit);
            let delay = (1.0 - ramp_distance) * (1.0 / 3.0 - 1.0 / speed);
            assert!(delay >= 1e-9);
        }
        assert_eq!(law.reachable_exit(&constraints, 10.0).unwrap(), 10.0);
    }

    /**
     * Reject invalid boundary assumptions and unsupported generator limits.
     */
    #[test]
    fn reachability_validates_inputs_and_required_constraints() {
        let law = TrapezoidalProfileGenerator;
        assert!(law.reachable_exit(&constraints(Some(10.0)), -1.0).is_err());
        assert!(law.reachable_entry(&constraints(None), 0.0).is_err());
        let jerk = ProgressConstraints::new(Some(10.0), Some(4.0), Some(9.0), Some(2.0)).unwrap();
        assert!(matches!(
            law.reachable_exit(&jerk, 0.0),
            Err(ProfileError::UnsupportedConstraint {
                parameter: "max_jerk"
            })
        ));
    }

    /**
     * Accept small cap round-trip error but reject a materially excessive speed.
     */
    #[test]
    fn boundary_validation_allows_eight_ulps_over_the_cap() {
        let law = TrapezoidalProfileGenerator;
        let constraints = constraints(Some(1.0));
        let tolerated = Scalar::from_bits(1.0_f64.to_bits() + 8);
        assert_eq!(law.reachable_exit(&constraints, tolerated).unwrap(), 1.0);
        let rejected = Scalar::from_bits(1.0_f64.to_bits() + 9);
        assert!(law.reachable_exit(&constraints, rejected).is_err());
    }

    /**
     * The advertised floor is respected throughout the closed propagation
     * domain, including its zero, interior, and upper-endpoint cases.
     */
    #[test]
    fn guaranteed_entry_is_a_lower_bound_for_every_sampled_domain_exit() {
        let law = TrapezoidalProfileGenerator;
        let constraints = constraints(Some(10.0));
        assert!(law.deterministic());
        let floor = law.guaranteed_entry(&constraints).unwrap();
        let cap = law.propagation_limit(&constraints).unwrap();
        assert!(floor > 0.0);
        for exit in [0.0, cap * 0.25, cap * 0.5, cap.next_down(), cap] {
            assert!(exit <= cap);
            assert!(law.reachable_entry(&constraints, exit).unwrap() >= floor);
        }
    }
}
