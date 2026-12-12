use boundless_math::Scalar;

use super::{AxisKinematicLimits, ProgressConstraints};
use crate::{ArcLengthPath, PlanningError, ProfileError, motion::path::sample_checked};

/**
 * Project physical axis limits using certified whole-curve derivative bounds.
 *
 * The returned acceleration budgets reserve half of each configured physical
 * acceleration limit for curvature and half for tangential acceleration.
 * This makes `|q''| V² + |q'| A` no greater than the configured limit.
 */
pub fn project_nonlinear_constraints(
    path: &dyn ArcLengthPath,
    limits: &AxisKinematicLimits,
) -> Result<ProgressConstraints, PlanningError> {
    let mut start = vec![0.0; path.axis_space().dimension()];
    let mut target = vec![0.0; path.axis_space().dimension()];
    sample_checked(path, 0.0, &mut start)?;
    sample_checked(path, 1.0, &mut target)?;

    project_curve_endpoints(path, limits, &start, &target)
}

/**
 * Reuse the checked endpoint buffers when the planner already owns them.
 */
pub(in crate::motion) fn project_curve_endpoints(
    path: &dyn ArcLengthPath,
    limits: &AxisKinematicLimits,
    start: &[Scalar],
    target: &[Scalar],
) -> Result<ProgressConstraints, PlanningError> {
    if !path.axis_space().is_compatible(limits.axis_space()) {
        return Err(crate::KinematicError::IncompatibleAxisSpace.into());
    }

    let mut max_velocity: Option<Scalar> = None;
    let mut max_acceleration: Option<Scalar> = None;
    let mut max_deceleration: Option<Scalar> = None;
    for (axis, limit) in limits.as_slice().iter().enumerate() {
        let bounds = path.bounds(axis)?;
        if !bounds.first.is_finite()
            || bounds.first < 0.0
            || !bounds.second.is_finite()
            || bounds.second < 0.0
        {
            return Err(ProfileError::NumericalFailure {
                operation: "invalid nonlinear derivative bound",
            }
            .into());
        }

        let start_derivatives = path.derivatives(0.0, axis)?;
        let target_derivatives = path.derivatives(1.0, axis)?;
        if !start_derivatives.first.is_finite()
            || !target_derivatives.first.is_finite()
            || !start_derivatives.second.is_finite()
            || !target_derivatives.second.is_finite()
            || start_derivatives
                .third
                .is_some_and(|value| !value.is_finite())
            || target_derivatives
                .third
                .is_some_and(|value| !value.is_finite())
            || start_derivatives.first.abs() > bounds.first
            || target_derivatives.first.abs() > bounds.first
            || start_derivatives.second.abs() > bounds.second
            || target_derivatives.second.abs() > bounds.second
            || (start[axis] != target[axis] && bounds.first == 0.0)
        {
            return Err(ProfileError::NumericalFailure {
                operation: "inconsistent nonlinear derivative bound",
            }
            .into());
        }

        let first = bounds.first;
        let second = bounds.second;
        if first == 0.0 && second == 0.0 {
            continue;
        }
        if limit.max_jerk().is_some() {
            return Err(ProfileError::UnsupportedConstraint { parameter: "jerk" }.into());
        }

        if first > 0.0 {
            if let Some(axis_velocity) = limit.max_velocity() {
                let projected = positive_ratio(axis_velocity, first, "nonlinear velocity")?;
                lower(&mut max_velocity, projected);
            }

            let acceleration_budget =
                common_acceleration_budget(limit.max_acceleration(), limit.max_deceleration());
            if let Some(axis_acceleration) = acceleration_budget {
                let tangential =
                    positive_ratio(half(axis_acceleration), first, "nonlinear acceleration")?;
                lower(&mut max_acceleration, tangential);
                lower(&mut max_deceleration, tangential);
            }
        }

        if second > 0.0 {
            // Curvature consumes half of either directional acceleration
            // budget. The velocity cap is common to acceleration and braking.
            if let Some(acceleration_budget) =
                common_acceleration_budget(limit.max_acceleration(), limit.max_deceleration())
            {
                let budget = half(acceleration_budget);
                let squared_speed = positive_ratio(budget, second, "curvature acceleration")?;
                let projected = squared_speed.sqrt().next_down();
                if !projected.is_finite() || projected <= 0.0 {
                    return Err(ProfileError::NumericalFailure {
                        operation: "curvature velocity projection",
                    }
                    .into());
                }
                lower(&mut max_velocity, projected);
            }
        }
    }

    Ok(ProgressConstraints::new(
        max_velocity,
        max_acceleration,
        max_deceleration,
        None,
    )?)
}

/**
 * Select the stricter configured directional acceleration for both slopes.
 */
fn common_acceleration_budget(
    acceleration: Option<Scalar>,
    deceleration: Option<Scalar>,
) -> Option<Scalar> {
    match (acceleration, deceleration) {
        (Some(acceleration), Some(deceleration)) => Some(acceleration.min(deceleration)),
        (Some(acceleration), None) => Some(acceleration),
        (None, Some(deceleration)) => Some(deceleration),
        (None, None) => None,
    }
}

/**
 * Return a downward-conservative positive ratio for a projected limit.
 */
fn positive_ratio(
    numerator: Scalar,
    denominator: Scalar,
    operation: &'static str,
) -> Result<Scalar, PlanningError> {
    let result = numerator / denominator;
    if result.is_finite() && result > 0.0 {
        // Division and square root may round up. Moving one representable
        // value downward keeps the projected value a conservative cap.
        let conservative = result.next_down();
        if conservative > 0.0 {
            Ok(conservative)
        } else {
            Err(ProfileError::NumericalFailure { operation }.into())
        }
    } else {
        Err(ProfileError::NumericalFailure { operation }.into())
    }
}

/**
 * Halve a finite positive acceleration budget without overflowing.
 */
fn half(value: Scalar) -> Scalar {
    let share = value * 0.5;
    // Rounding an odd subnormal upward can overspend the combined budget.
    if share + share > value {
        share.next_down()
    } else {
        share
    }
}

/**
 * Retain the strictest available normalized upper bound.
 */
fn lower(current: &mut Option<Scalar>, candidate: Scalar) {
    *current = Some(current.map_or(candidate, |existing| existing.min(candidate)));
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        AxisSpace, AxisUnit, DerivativeBounds, MotionError, Path, PathDerivatives, PathLength,
    };

    /**
     * Both shares together must fit even when halving is inexact.
     */
    #[test]
    fn subnormal_acceleration_shares_round_down() {
        for bits in 1..=15 {
            let budget = Scalar::from_bits(bits);
            assert_eq!(half(budget).to_bits(), bits / 2);
        }
    }

    #[derive(Debug)]
    struct CircularPath {
        space: AxisSpace,
        radius: Scalar,
        angle: Scalar,
        invalid_first_bound: bool,
    }

    impl Path for CircularPath {
        /**
         * Return the two-axis space used by this circular arc.
         */
        fn axis_space(&self) -> &AxisSpace {
            &self.space
        }

        /**
         * Evaluate a quarter circle using normalized arc length.
         */
        fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
            let angle = self.angle * progress;
            output[0] = self.radius * angle.cos();
            output[1] = self.radius * angle.sin();
            Ok(())
        }
    }

    impl ArcLengthPath for CircularPath {
        /**
         * Return the quarter-circle's physical length in millimeters.
         */
        fn length(&self) -> PathLength {
            PathLength::new(self.radius * self.angle, AxisUnit::Millimeters).unwrap()
        }

        /**
         * Evaluate the coordinate derivatives with respect to normalized arc length.
         */
        fn derivatives(
            &self,
            progress: Scalar,
            axis: usize,
        ) -> Result<PathDerivatives, MotionError> {
            let angle = self.angle * progress;
            let scale = self.radius * self.angle;
            let square_scale = scale * self.angle;
            Ok(match axis {
                0 => PathDerivatives {
                    first: -scale * angle.sin(),
                    second: -square_scale * angle.cos(),
                    third: Some(square_scale * self.angle * angle.sin()),
                },
                1 => PathDerivatives {
                    first: scale * angle.cos(),
                    second: -square_scale * angle.sin(),
                    third: Some(-square_scale * self.angle * angle.cos()),
                },
                _ => {
                    return Err(MotionError::OutputDimension {
                        expected: 2,
                        actual: axis,
                    });
                }
            })
        }

        /**
         * Return the analytical global first and second derivative bounds.
         */
        fn bounds(&self, axis: usize) -> Result<DerivativeBounds, MotionError> {
            Ok(match axis {
                0 | 1 => DerivativeBounds {
                    first: if self.invalid_first_bound && axis == 0 {
                        0.0
                    } else {
                        self.radius * self.angle
                    },
                    second: self.radius * self.angle * self.angle,
                },
                _ => {
                    return Err(MotionError::OutputDimension {
                        expected: 2,
                        actual: axis,
                    });
                }
            })
        }
    }

    /**
     * Constrain a circular path under asymmetric physical acceleration limits.
     */
    #[test]
    fn curvature_reduces_the_scalar_speed_cap() {
        let space = AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .build()
            .unwrap();
        let path = CircularPath {
            space: space.clone(),
            radius: 2.0,
            angle: std::f64::consts::FRAC_PI_2,
            invalid_first_bound: false,
        };
        let limits = AxisKinematicLimits::builder(space)
            .axis(
                "X",
                crate::AxisKinematicLimit::default()
                    .with_acceleration(12.0)
                    .unwrap()
                    .with_deceleration(8.0)
                    .unwrap(),
            )
            .axis(
                "Y",
                crate::AxisKinematicLimit::default()
                    .with_acceleration(12.0)
                    .unwrap()
                    .with_deceleration(8.0)
                    .unwrap(),
            )
            .build()
            .unwrap();

        let constraints = project_nonlinear_constraints(&path, &limits).unwrap();

        // The stricter 8 mm/s² budget is split evenly. Here max |q''| is
        // radius * angle², so the scalar-speed cap is sqrt((8 / 2) / max|q''|).
        let curvature = path.radius * path.angle * path.angle;
        assert!(constraints.max_velocity().unwrap() <= (4.0 / curvature).sqrt());
        // Both temporal slopes use half of the same stricter directional limit.
        assert!(constraints.max_acceleration().unwrap() <= 4.0 / (path.radius * path.angle));
        assert_eq!(
            constraints.max_deceleration(),
            constraints.max_acceleration()
        );
    }

    /**
     * Refuse a finite jerk limit when a curved axis is moving.
     */
    #[test]
    fn rejects_finite_jerk_on_a_moving_curved_axis() {
        let space = AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .build()
            .unwrap();
        let path = CircularPath {
            space: space.clone(),
            radius: 2.0,
            angle: std::f64::consts::FRAC_PI_2,
            invalid_first_bound: false,
        };
        let limits = AxisKinematicLimits::builder(space)
            .axis(
                "Y",
                crate::AxisKinematicLimit::default()
                    .with_jerk(10.0)
                    .unwrap(),
            )
            .build()
            .unwrap();

        assert!(matches!(
            project_nonlinear_constraints(&path, &limits),
            Err(PlanningError::Profile(
                ProfileError::UnsupportedConstraint { parameter: "jerk" }
            ))
        ));
    }

    /**
     * Reject derivative bounds contradicted by endpoint displacement.
     */
    #[test]
    fn rejects_zero_first_derivative_bound_for_a_moving_axis() {
        let space = AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .build()
            .unwrap();
        let path = CircularPath {
            space: space.clone(),
            radius: 2.0,
            angle: std::f64::consts::FRAC_PI_2,
            invalid_first_bound: true,
        };
        let limits = AxisKinematicLimits::unconstrained(space);
        assert!(matches!(
            project_nonlinear_constraints(&path, &limits),
            Err(PlanningError::Profile(ProfileError::NumericalFailure {
                operation: "inconsistent nonlinear derivative bound"
            }))
        ));
    }
}
