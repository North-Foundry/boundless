use boundless_sdk::*;

use super::{
    TrapezoidalVelocityProfile,
    trapezoidal_velocity::{conservative_duration, validate_boundary},
};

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
     * Return the stable identifier used by axis-law requirements.
     */
    fn name(&self) -> &str {
        "trapezoidal"
    }

    /**
     * Return the maximum exit speed after one unit of acceleration distance.
     */
    fn reachable_exit(
        &self,
        constraints: &ProgressConstraints,
        entry: Scalar,
    ) -> Result<Scalar, ProfileError> {
        let (velocity, acceleration, _) = validate_constraints(constraints)?;
        validate_boundary("entry", entry, velocity)?;
        reachable_speed(entry, acceleration, velocity)
    }

    /**
     * Return the maximum entry speed before one unit of deceleration distance.
     */
    fn reachable_entry(
        &self,
        constraints: &ProgressConstraints,
        exit: Scalar,
    ) -> Result<Scalar, ProfileError> {
        let (velocity, _, deceleration) = validate_constraints(constraints)?;
        validate_boundary("exit", exit, velocity)?;
        reachable_speed(exit, deceleration, velocity)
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
 * Bound a saturated ramp on the nanosecond time grid. A pure ramp from
 * speed s to v needs T = 2/(s+v) seconds for unit travel. At ceil(T), the
 * distance of a delayed ramp to w is s*ceil(T) + (w-s)^2/(2a). Limiting
 * this area to one reserves time for rounding without dilating either end.
 * The same construction runs in reverse for braking.
 */
fn reachable_speed(known: Scalar, limit: Scalar, cap: Scalar) -> Result<Scalar, ProfileError> {
    let increment = 2.0_f64.sqrt() * limit.sqrt();
    let continuous = known.hypot(increment);
    if known == 0.0 || known >= cap || continuous == known {
        return Ok(continuous.min(cap));
    }
    let raw = known.midpoint(continuous).recip();
    let (duration, _) = conservative_duration(raw)?;
    let available = (-known).mul_add(duration.as_secs_f64(), 1.0).max(0.0);
    let bound = (known + increment * available.sqrt()).min(continuous);
    // Leave room for physical-to-normalized round trips in both passes.
    Ok((bound * (1.0 - 8.0 * Scalar::EPSILON)).max(known).min(cap))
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
            let ramp_distance = (speed - 3.0).powi(2) / (2.0 * limit);
            let rounded = (2.0e9 / (3.0 + ideal)).ceil() / 1.0e9;
            let area = ramp_distance + 3.0 * rounded;
            assert!(area <= 1.0 && 1.0 - area <= 32.0 * Scalar::EPSILON);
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
}
