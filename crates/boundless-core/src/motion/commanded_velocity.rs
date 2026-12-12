use std::{sync::Arc, time::Duration};

use boundless_math::Scalar;
use thiserror::Error;

use crate::{AxisUnit, PathLength, Position};

/// Commanded affine velocities at one observation time.
///
/// Uniform movements retain the same value throughout; profiled movements
/// expose the instantaneous value derived from the current normalized velocity.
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
     * Report zero axis velocities for a stationary primitive with no path metric.
     */
    pub fn stationary(dimension: usize) -> Self {
        Self {
            axes: vec![Some(0.0); dimension].into(),
            path: None,
        }
    }

    /**
     * Derive velocities from the executed duration and validated linear geometry.
     */
    pub(super) fn linear(
        start: &Position,
        target: &Position,
        local: Option<&[Scalar]>,
        duration: Duration,
        path_length: Option<&PathLength>,
    ) -> Self {
        let seconds = duration.as_secs_f64();
        let axes = start
            .as_slice()
            .iter()
            .zip(target.as_slice())
            .enumerate()
            .map(|(axis, (&start, &target))| match local {
                Some(delta) => uniform_affine_velocity(0.0, delta[axis], seconds),
                None => uniform_affine_velocity(start, target, seconds),
            })
            .collect();
        let path = path_length.and_then(|length| {
            uniform_affine_velocity(0.0, length.value(), seconds).map(|value| PathVelocity {
                value,
                unit: length.unit().clone(),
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
 * Divide a coordinate displacement by an explicit positive duration.
 *
 * This preserves the precision of uniform movement diagnostics. If
 * opposite-sign displacement overflows, halve both endpoints and the time
 * basis. Overflow and nonzero underflow remain unavailable.
 */
pub(super) fn uniform_affine_velocity(
    start: Scalar,
    target: Scalar,
    seconds: Scalar,
) -> Option<Scalar> {
    if !seconds.is_finite() || seconds <= 0.0 {
        return None;
    }
    if start == target {
        return Some(0.0);
    }
    let displacement = target - start;
    let velocity = if displacement.is_finite() {
        displacement / seconds
    } else {
        let half_displacement = target * 0.5 - start * 0.5;
        if !half_displacement.is_finite() {
            return None;
        }
        half_displacement / (seconds * 0.5)
    };
    representable_velocity(velocity, false)
}

/**
 * Multiply a coordinate displacement by a normalized progress velocity.
 *
 * Genuine stationary axes and genuine zero normalized velocity produce zero.
 * If direct endpoint subtraction overflows, halve both endpoints and double
 * the progress velocity, choosing the ordering that avoids intermediate
 * overflow. Overflow and nonzero underflow remain unavailable.
 */
pub(super) fn affine_velocity(
    start: Scalar,
    target: Scalar,
    progress_velocity: Scalar,
) -> Option<Scalar> {
    if !progress_velocity.is_finite() {
        return None;
    }
    if start == target || progress_velocity == 0.0 {
        return Some(0.0);
    }
    let displacement = target - start;
    let velocity = if displacement.is_finite() {
        displacement * progress_velocity
    } else {
        let half_displacement = target * 0.5 - start * 0.5;
        if !half_displacement.is_finite() {
            return None;
        }
        let doubled_velocity = progress_velocity * 2.0;
        if doubled_velocity.is_finite() {
            half_displacement * doubled_velocity
        } else {
            (half_displacement * progress_velocity) * 2.0
        }
    };
    representable_velocity(velocity, false)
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
