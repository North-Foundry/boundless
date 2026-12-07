use std::{sync::Arc, time::Duration};

use boundless_math::Scalar;

use crate::{AxisUnit, PathLength, Position};

/// Effective constant velocities for straight-line motion under uniform progress.
#[derive(Clone, Debug, PartialEq)]
pub struct CommandedVelocity {
    axes: Arc<[Option<Scalar>]>,
    path: Option<PathVelocity>,
}

/// Finite nonnegative path velocity in a declared coordinate unit per second.
#[derive(Clone, Debug, PartialEq)]
pub struct PathVelocity {
    value: Scalar,
    unit: AxisUnit,
}

impl CommandedVelocity {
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
     * Return the finite nonnegative velocity per second.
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
