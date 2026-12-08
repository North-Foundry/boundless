use std::{sync::Arc, time::Duration};

use boundless_math::Scalar;
use thiserror::Error;

use crate::{AxisUnit, PathLength, Position};

/// Effective constant velocities for straight-line motion under uniform progress.
#[derive(Clone, Debug, PartialEq)]
pub struct CommandedVelocity {
    axes: Arc<[Option<Scalar>]>,
    path: Option<PathVelocity>,
}

/// Finite signed path velocity in a declared coordinate unit per second.
#[derive(Clone, Debug, PartialEq)]
pub struct PathVelocity {
    value: Scalar,
    unit: AxisUnit,
}

/// A rejected non-finite commanded velocity or invalid coordinate unit.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum CommandedVelocityError {
    #[error("axis velocity at index {index} must be finite")]
    NonFiniteAxisVelocity { index: usize },
    #[error("path velocity must be finite")]
    NonFinitePathVelocity,
    #[error(transparent)]
    Axis(#[from] crate::AxisError),
}

impl CommandedVelocity {
    /**
     * Construct validated diagnostics supplied by an external motion primitive.
     */
    pub fn new(
        axes: impl Into<Vec<Option<Scalar>>>,
        path: Option<PathVelocity>,
    ) -> Result<Self, CommandedVelocityError> {
        let axes = axes.into();
        if let Some((index, _)) = axes
            .iter()
            .enumerate()
            .find(|(_, velocity)| velocity.is_some_and(|value| !value.is_finite()))
        {
            return Err(CommandedVelocityError::NonFiniteAxisVelocity { index });
        }
        Ok(Self {
            axes: axes.into(),
            path,
        })
    }

    /**
     * Derive velocities from the executed duration and validated linear geometry.
     */
    pub(super) fn linear(
        start: &Position,
        target: &Position,
        duration: Duration,
        path_length: Option<&PathLength>,
    ) -> Self {
        let seconds = duration.as_secs_f64();
        let axes = start
            .as_slice()
            .iter()
            .zip(target.as_slice())
            .map(|(&start, &target)| axis_velocity(start, target, seconds))
            .collect();
        let path = path_length.and_then(|length| {
            representable_velocity(length.value() / seconds, length.value() == 0.0).map(|value| {
                PathVelocity {
                    value,
                    unit: length.unit().clone(),
                }
            })
        });
        Self { axes, path }
    }

    /**
     * Borrow the signed axis velocities in coordinate order, in each axis
     * unit per second. An unavailable component is represented by `None`.
     */
    pub fn axis_velocities(&self) -> &[Option<Scalar>] {
        &self.axes
    }

    /**
     * Borrow the effective velocity in the measured path's coordinate unit.
     */
    pub fn path_velocity(&self) -> Option<&PathVelocity> {
        self.path.as_ref()
    }
}

impl PathVelocity {
    /**
     * Construct a finite signed path velocity in the supplied coordinate unit.
     */
    pub fn new(value: Scalar, unit: AxisUnit) -> Result<Self, CommandedVelocityError> {
        if !value.is_finite() {
            return Err(CommandedVelocityError::NonFinitePathVelocity);
        }
        unit.validate()?;
        Ok(Self { value, unit })
    }

    /**
     * Return the finite signed velocity per second.
     */
    pub fn value(&self) -> Scalar {
        self.value
    }

    /**
     * Borrow the coordinate unit of the distance traversed per second.
     */
    pub fn unit(&self) -> &AxisUnit {
        &self.unit
    }
}

/**
 * Prefer subtracting before division to preserve nearby-coordinate differences.
 * If opposite-sign displacement overflows, halve both endpoints and the time basis.
 */
fn axis_velocity(start: Scalar, target: Scalar, seconds: Scalar) -> Option<Scalar> {
    let displacement = target - start;
    let velocity = if displacement.is_finite() {
        displacement / seconds
    } else {
        (target * 0.5 - start * 0.5) / (seconds * 0.5)
    };
    representable_velocity(velocity, start == target)
}

/**
 * Leave overflow and underflow to zero unavailable. Retain true stationary zero.
 */
fn representable_velocity(velocity: Scalar, stationary: bool) -> Option<Scalar> {
    if stationary {
        Some(0.0)
    } else {
        (velocity.is_finite() && velocity != 0.0).then_some(velocity)
    }
}

#[cfg(test)]
mod tests {
    use super::{CommandedVelocity, CommandedVelocityError, PathVelocity};
    use crate::AxisUnit;

    /**
     * Accept finite signed path and axis velocities from an external primitive.
     */
    #[test]
    fn public_constructors_accept_signed_finite_velocities() {
        let path = PathVelocity::new(-2.5, AxisUnit::Millimeters).unwrap();
        let velocity = CommandedVelocity::new([Some(1.0), None, Some(-3.0)], Some(path)).unwrap();

        assert_eq!(velocity.axis_velocities(), &[Some(1.0), None, Some(-3.0)]);
        assert_eq!(velocity.path_velocity().unwrap().value(), -2.5);
    }

    /**
     * Reject non-finite values and invalid units at their public constructors.
     */
    #[test]
    fn public_constructors_reject_invalid_values() {
        assert!(matches!(
            CommandedVelocity::new([Some(f64::INFINITY)], None),
            Err(CommandedVelocityError::NonFiniteAxisVelocity { index: 0 })
        ));
        assert_eq!(
            PathVelocity::new(f64::NAN, AxisUnit::Degrees).unwrap_err(),
            CommandedVelocityError::NonFinitePathVelocity
        );
        assert!(PathVelocity::new(1.0, AxisUnit::Custom(String::new())).is_err());
    }
}
