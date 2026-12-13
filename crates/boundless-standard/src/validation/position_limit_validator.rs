use std::time::Duration;

use boundless_sdk::{
    AxisLimitBoundary, AxisLimitViolation, AxisLimits, AxisLimitsCheckError, FaultDetails,
    MotionFault, MotionValidator, Position, ProposedMotion, ValidationContext, ValidationError,
};

/// Built-in validation for configured axes and inclusive coordinate limits.
#[derive(Debug)]
pub struct PositionLimitValidator {
    limits: AxisLimits,
    prepared_faults: Option<PreparedLimitFaults>,
}

#[derive(Debug)]
struct PreparedLimitFaults {
    incompatible_space: Option<ValidationError>,
    by_axis: Vec<[Option<ValidationError>; 2]>,
}

impl Clone for PositionLimitValidator {
    /**
     * Clone policy independently of single-use fault templates and their typed causes.
     */
    fn clone(&self) -> Self {
        Self::new(self.limits.clone())
    }
}

impl PositionLimitValidator {
    /**
     * Validate positions against limits bound to one ordered axis space.
     */
    pub fn new(limits: AxisLimits) -> Self {
        Self {
            limits,
            prepared_faults: None,
        }
    }

    /**
     * Borrow the configured limits used by this validator.
     */
    pub fn limits(&self) -> &AxisLimits {
        &self.limits
    }

    /**
     * Turn a typed position check error into a structured motion fault.
     */
    fn fault(error: AxisLimitsCheckError) -> ValidationError {
        let (code, details) = match &error {
            AxisLimitsCheckError::IncompatibleAxisSpace => {
                ("boundless.axis.incompatible_space", FaultDetails::new())
            }
            AxisLimitsCheckError::Violation(violation) => (
                "boundless.axis.position_limit",
                FaultDetails::new().with_position_violation(violation.clone()),
            ),
        };
        ValidationError::new(
            MotionFault::new(
                code,
                "validator",
                error.to_string(),
                None,
                Duration::ZERO,
                details,
            )
            .with_cause(error),
        )
    }

    /**
     * Reject a position that uses unconfigured axes or exceeds a bound.
     */
    fn check(&self, position: &Position) -> Result<(), ValidationError> {
        self.limits.check_position(position).map_err(Self::fault)
    }

    /**
     * Construct one retained fault template for an inclusive axis boundary.
     */
    fn prepared_fault(violation: AxisLimitViolation) -> ValidationError {
        let fault = MotionFault::new(
            "boundless.axis.position_limit",
            "validator",
            "axis position limit violated",
            None,
            Duration::ZERO,
            FaultDetails::new().with_position_violation(violation.clone()),
        )
        .with_cause(AxisLimitsCheckError::Violation(violation));
        ValidationError::new(fault)
    }

    /**
     * Check a position using a retained diagnostic template on rejection.
     */
    fn check_prepared(&mut self, position: &Position) -> Result<(), ValidationError> {
        let violation = match self.limits.first_violation(position) {
            Ok(Some(violation)) => violation,
            Ok(None) => return Ok(()),
            Err(error @ AxisLimitsCheckError::IncompatibleAxisSpace) => {
                if let Some(template) = self
                    .prepared_faults
                    .as_mut()
                    .and_then(|faults| faults.incompatible_space.take())
                {
                    return Err(template);
                }
                return Err(Self::fault(error));
            }
            Err(error) => return Err(Self::fault(error)),
        };

        let (axis_id, boundary, value, bound) = violation;
        let slot = match boundary {
            AxisLimitBoundary::Minimum => 0,
            AxisLimitBoundary::Maximum => 1,
        };
        if let Some(mut template) = self
            .prepared_faults
            .as_mut()
            .and_then(|faults| faults.by_axis[axis_id.index()][slot].take())
            && template.set_prepared_position_value(value)
        {
            return Err(template);
        }

        let axis = &self.limits.axis_space().axes()[axis_id.index()];
        Err(Self::fault(AxisLimitsCheckError::Violation(
            AxisLimitViolation {
                axis_id,
                axis_name: axis.name().to_owned(),
                value,
                bound,
                boundary,
                unit: axis.unit().clone(),
            },
        )))
    }

    /**
     * Build all typed diagnostic storage before prepared validation begins.
     */
    fn prepare_faults(&mut self) {
        let axes = self.limits.axis_space().axes();
        let by_axis = self
            .limits
            .as_slice()
            .iter()
            .zip(axes)
            .map(|(limit, axis)| {
                let Ok(axis_id) = self.limits.axis_space().axis_id(axis.name()) else {
                    return [None, None];
                };
                let make_violation = |boundary, value| AxisLimitViolation {
                    axis_id,
                    axis_name: axis.name().to_owned(),
                    value,
                    bound: value,
                    boundary,
                    unit: axis.unit().clone(),
                };
                [
                    limit.minimum().map(|minimum| {
                        Self::prepared_fault(make_violation(AxisLimitBoundary::Minimum, minimum))
                    }),
                    limit.maximum().map(|maximum| {
                        Self::prepared_fault(make_violation(AxisLimitBoundary::Maximum, maximum))
                    }),
                ]
            })
            .collect();
        self.prepared_faults = Some(PreparedLimitFaults {
            incompatible_space: Some(ValidationError::new(
                MotionFault::new(
                    "boundless.axis.incompatible_space",
                    "validator",
                    "position uses an incompatible axis space",
                    None,
                    Duration::ZERO,
                    FaultDetails::new(),
                )
                .with_cause(AxisLimitsCheckError::IncompatibleAxisSpace),
            )),
            by_axis,
        });
    }
}

impl MotionValidator for PositionLimitValidator {
    /**
     * Check the start and every explicit endpoint of the piecewise-linear path.
     */
    fn validate(
        &self,
        _context: &ValidationContext<'_>,
        proposed: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError> {
        self.check(proposed.start_position())?;
        for waypoint in proposed.waypoints() {
            self.check(waypoint)?;
        }
        Ok(())
    }

    /**
     * Check the configured axis space and initial coordinate bounds.
     */
    fn validate_initial(&self, initial_position: &Position) -> Result<(), ValidationError> {
        self.check(initial_position)
    }

    /**
     * Allocate diagnostic storage for every configured limit before execution.
     */
    fn prepare(&mut self) {
        self.prepare_faults();
    }

    /**
     * Check the proposal with prepared templates, moving a fault out on rejection.
     */
    fn validate_prepared(
        &mut self,
        _context: &ValidationContext<'_>,
        proposed: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError> {
        self.check_prepared(proposed.start_position())?;
        for waypoint in proposed.waypoints() {
            self.check_prepared(waypoint)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use boundless_sdk::{AxisLimit, AxisLimits, AxisSpace};

    /**
     * Build one position-limit validator for a single bounded X coordinate.
     */
    fn validator() -> PositionLimitValidator {
        let axes = AxisSpace::builder().linear("X").build().unwrap();
        let limits = AxisLimits::builder(axes)
            .axis("X", AxisLimit::new(Some(-2.0), Some(3.0)).unwrap())
            .build()
            .unwrap();
        PositionLimitValidator::new(limits)
    }

    /**
     * Verify prepared failures preserve code, details, and typed cause without formatting.
     */
    #[test]
    fn prepared_limit_failure_moves_typed_fault_template() {
        let mut validator = validator();
        validator.prepare_faults();
        let position = validator.limits.axis_space().position([4.5]).unwrap();
        let error = validator.check_prepared(&position).unwrap_err();
        assert_eq!(error.fault().code.as_str(), "boundless.axis.position_limit");
        let detail = error.fault().details.position_violation().unwrap();
        assert_eq!(detail.axis_name, "X");
        assert_eq!(detail.value, 4.5);
        assert_eq!(detail.bound, 3.0);
        let cause = error.fault().cause().unwrap();
        let typed = cause.downcast_ref::<AxisLimitsCheckError>().unwrap();
        let AxisLimitsCheckError::Violation(violation) = typed else {
            panic!("expected a typed position-limit cause");
        };
        assert_eq!(violation.value, 4.5);
        assert_eq!(violation.bound, 3.0);
    }

    /**
     * Verify preparation also retains the incompatible-space diagnostic.
     */
    #[test]
    fn prepared_incompatible_space_failure_is_typed() {
        let mut validator = validator();
        validator.prepare_faults();
        let other_axes = AxisSpace::builder().linear("Y").build().unwrap();
        let position = other_axes.position([0.0]).unwrap();
        let error = validator.check_prepared(&position).unwrap_err();
        assert_eq!(
            error.fault().code.as_str(),
            "boundless.axis.incompatible_space"
        );
        assert!(matches!(
            error
                .fault()
                .cause()
                .unwrap()
                .downcast_ref::<AxisLimitsCheckError>(),
            Some(AxisLimitsCheckError::IncompatibleAxisSpace)
        ));
    }
}
