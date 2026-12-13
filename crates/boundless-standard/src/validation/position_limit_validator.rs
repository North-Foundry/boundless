use std::time::Duration;

use boundless_sdk::{
    AxisId, AxisLimitBoundary, AxisLimitViolation, AxisLimits, AxisLimitsCheckError, AxisUnit,
    FaultDetails, MotionFault, MotionValidator, Position, ProposedMotion, ValidationContext,
    ValidationError,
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
    violation: Option<ValidationError>,
    // Retain custom unit buffers when a standard-unit axis rejects the proposal.
    custom_units: Option<Box<[String; 2]>>,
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
     * Reserve both copies of the axis name in the terminal violation template.
     */
    fn prepared_fault(axis_id: AxisId, name_capacity: usize) -> ValidationError {
        let violation = || AxisLimitViolation {
            axis_id,
            axis_name: String::with_capacity(name_capacity),
            value: 0.0,
            bound: 0.0,
            boundary: AxisLimitBoundary::Minimum,
            unit: AxisUnit::Millimeters,
        };
        let fault = MotionFault::new(
            "boundless.axis.position_limit",
            "validator",
            "axis position limit violated",
            None,
            Duration::ZERO,
            FaultDetails::new().with_position_violation(violation()),
        )
        .with_cause(AxisLimitsCheckError::Violation(violation()));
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
        let axis = &self.limits.axis_space().axes()[axis_id.index()];
        if let Some(faults) = &mut self.prepared_faults
            && let Some(mut template) = faults.violation.take()
            && template.set_prepared_position_violation(
                axis,
                violation,
                faults.custom_units.as_deref_mut(),
            )
        {
            return Err(template);
        }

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
        let space = self.limits.axis_space();
        let mut bounded_axes =
            self.limits
                .as_slice()
                .iter()
                .zip(space.axes())
                .filter_map(|(limit, axis)| {
                    (limit.minimum().is_some() || limit.maximum().is_some()).then_some(axis)
                });
        let mut violation = None;
        let mut custom_units = None;
        if let Some(first) = bounded_axes.next()
            && let Ok(axis_id) = space.axis_id(first.name())
        {
            let (name_capacity, unit_capacity) =
                std::iter::once(first)
                    .chain(bounded_axes)
                    .fold((0, 0), |(name, unit), axis| {
                        (
                            name.max(axis.name().len()),
                            unit.max(axis.unit().symbol().map_or(0, str::len)),
                        )
                    });
            violation = Some(Self::prepared_fault(axis_id, name_capacity));
            if unit_capacity > 0 {
                custom_units = Some(Box::new([
                    String::with_capacity(unit_capacity),
                    String::with_capacity(unit_capacity),
                ]));
            }
        }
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
            violation,
            custom_units,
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
     * Reserve diagnostics for a single terminal rejection before execution.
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
     * Borrow the two independently owned copies of a prepared violation.
     */
    fn violation_parts(error: &ValidationError) -> [&AxisLimitViolation; 2] {
        let fault = error.fault();
        let cause = fault
            .cause()
            .unwrap()
            .downcast_ref::<AxisLimitsCheckError>()
            .unwrap();
        let AxisLimitsCheckError::Violation(typed) = cause else {
            panic!("expected a typed position-limit cause");
        };
        [fault.details.position_violation().unwrap(), typed]
    }

    /**
     * Verify one template covers both bounds and retains custom storage across a standard fault.
     */
    #[test]
    fn prepared_template_reuses_names_and_only_moves_units_for_custom_faults() {
        let rotary_name = "long-rotary-axis-name";
        let custom_name = "sensor";
        let custom_unit = "μ-radians per volt";
        let axes = AxisSpace::builder()
            .linear("X")
            .rotary(rotary_name)
            .generic(custom_name, custom_unit)
            .build()
            .unwrap();
        let limits = AxisLimits::builder(axes.clone())
            .axis("X", AxisLimit::new(None, Some(1.0)).unwrap())
            .axis(rotary_name, AxisLimit::new(None, Some(3.0)).unwrap())
            .axis(custom_name, AxisLimit::new(Some(-2.0), None).unwrap())
            .build()
            .unwrap();
        let mut validator = PositionLimitValidator::new(limits);

        for (coordinates, index, boundary, value, bound) in [
            ([1.0, 4.0, -3.0], 1, AxisLimitBoundary::Maximum, 4.0, 3.0),
            ([1.0, 3.0, -3.0], 2, AxisLimitBoundary::Minimum, -3.0, -2.0),
        ] {
            validator.prepare_faults();
            validator
                .check_prepared(&axes.position([1.0, 3.0, -2.0]).unwrap())
                .unwrap();
            let reserve = validator.prepared_faults.as_ref().unwrap();
            let name_buffers = violation_parts(reserve.violation.as_ref().unwrap())
                .map(|part| part.axis_name.as_ptr());
            let unit_buffers = reserve
                .custom_units
                .as_ref()
                .unwrap()
                .each_ref()
                .map(|unit| unit.as_ptr());
            let position = axes.position(coordinates).unwrap();
            let error = validator.check_prepared(&position).unwrap_err();
            let AxisLimitsCheckError::Violation(expected) =
                validator.limits.check_position(&position).unwrap_err()
            else {
                panic!("expected an owned position-limit violation");
            };
            assert_eq!(expected.axis_id.index(), index);
            assert_eq!(
                (expected.boundary, expected.value, expected.bound),
                (boundary, value, bound)
            );
            let parts = violation_parts(&error);
            assert_eq!(parts, [&expected, &expected]);
            for (part, reserved_name) in parts.iter().zip(name_buffers) {
                assert_eq!(part.axis_name.as_ptr(), reserved_name);
            }

            let remaining_units = validator
                .prepared_faults
                .as_ref()
                .unwrap()
                .custom_units
                .as_ref()
                .unwrap();
            if index == 2 {
                for (part, reserved_unit) in parts.iter().zip(unit_buffers) {
                    assert_eq!(part.unit.symbol().unwrap().as_ptr(), reserved_unit);
                }
                assert!(remaining_units.iter().all(|unit| unit.capacity() == 0));
            } else {
                assert_eq!(
                    remaining_units.each_ref().map(|unit| unit.as_ptr()),
                    unit_buffers
                );
            }
        }
    }

    /**
     * Preserve the existing value-only bridge and its unique-cause check.
     */
    #[test]
    fn prepared_value_bridge_survives_template_compaction() {
        let mut validator = validator();
        validator.prepare_faults();
        let mut template = validator
            .prepared_faults
            .as_mut()
            .unwrap()
            .violation
            .take()
            .unwrap();
        let cloned = template.clone();
        assert!(!template.set_prepared_position_value(4.5));
        assert!(
            violation_parts(&template)
                .iter()
                .all(|part| part.value == 0.0)
        );
        drop(cloned);
        assert!(template.set_prepared_position_value(4.5));
        assert!(
            violation_parts(&template)
                .iter()
                .all(|part| part.value == 4.5)
        );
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
