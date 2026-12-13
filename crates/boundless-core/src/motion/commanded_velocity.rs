use std::{sync::Arc, time::Duration};

use boundless_math::Scalar;
use thiserror::Error;

use crate::{AxisUnit, PathLength, Position};

/// Commanded affine velocities at one observation time.
///
/// Uniform movements retain the same value throughout; profiled movements
/// expose the instantaneous value derived from the current normalized velocity.
#[derive(Clone, Debug)]
pub struct CommandedVelocity {
    axes: VelocityAxes,
    path: Option<PathVelocity>,
}

#[derive(Clone, Debug)]
enum VelocityAxes {
    Shared(Arc<[Option<Scalar>]>),
    Reusable(Vec<Option<Scalar>>),
}

/// Finite signed path velocity in a declared coordinate unit per second.
#[derive(Clone, Debug, PartialEq)]
pub struct PathVelocity {
    value: Scalar,
    unit: UnitStorage,
}

#[derive(Clone, Debug, PartialEq)]
enum UnitStorage {
    Standard(AxisUnit),
    Custom(Arc<AxisUnit>),
}

impl UnitStorage {
    /**
     * Share custom unit storage and inline the built-in unit variants.
     */
    fn new(unit: AxisUnit) -> Self {
        match unit {
            unit @ (AxisUnit::Millimeters | AxisUnit::Degrees) => Self::Standard(unit),
            unit @ AxisUnit::Custom(_) => Self::Custom(Arc::new(unit)),
        }
    }

    /**
     * Borrow the public coordinate unit represented by this storage.
     */
    fn as_unit(&self) -> &AxisUnit {
        match self {
            Self::Standard(unit) => unit,
            Self::Custom(unit) => unit.as_ref(),
        }
    }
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
            axes: VelocityAxes::Shared(axes.into()),
            path,
        })
    }

    /**
     * Allocate reusable axis storage for a movement sampling buffer.
     */
    pub(crate) fn reusable(dimension: usize) -> Self {
        Self {
            axes: VelocityAxes::Reusable(vec![None; dimension]),
            path: None,
        }
    }

    /**
     * Copy diagnostic values into storage of the same axis dimension.
     */
    pub(crate) fn copy_values_from(&mut self, other: &Self) {
        self.reusable_axis_velocities_mut()
            .copy_from_slice(other.axis_velocities());
        self.path.clone_from(&other.path);
    }

    /**
     * Share a completed owned sample with later snapshots and observers.
     */
    pub(super) fn into_shared(mut self) -> Self {
        if let VelocityAxes::Reusable(axes) = self.axes {
            self.axes = VelocityAxes::Shared(axes.into());
        }
        self
    }

    /**
     * Borrow only the unique storage created by the reusable constructor.
     */
    pub(super) fn reusable_axis_velocities_mut(&mut self) -> &mut [Option<Scalar>] {
        match &mut self.axes {
            VelocityAxes::Reusable(axes) => axes,
            VelocityAxes::Shared(_) => unreachable!("only reusable velocity is writable"),
        }
    }

    /**
     * Retain the prepared unit without copying a custom unit string.
     */
    pub(crate) fn set_path_value(
        &mut self,
        value: Option<Scalar>,
        template: Option<&PathVelocity>,
    ) {
        self.path = value
            .zip(template)
            .map(|(value, unit)| PathVelocity::with_unit(value, unit));
    }

    /**
     * Report zero axis velocities for a stationary primitive with no path metric.
     */
    pub fn stationary(dimension: usize) -> Self {
        Self {
            axes: VelocityAxes::Shared(vec![Some(0.0); dimension].into()),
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
        let axes: Vec<_> = start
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
                unit: UnitStorage::new(length.unit().clone()),
            })
        });
        Self {
            axes: VelocityAxes::Shared(axes.into()),
            path,
        }
    }

    /**
     * Borrow the signed axis velocities in coordinate order, in each axis
     * unit per second. An unavailable component is represented by `None`.
     */
    pub fn axis_velocities(&self) -> &[Option<Scalar>] {
        match &self.axes {
            VelocityAxes::Shared(axes) => axes,
            VelocityAxes::Reusable(axes) => axes,
        }
    }

    /**
     * Borrow the effective velocity in the measured path's coordinate unit.
     */
    pub fn path_velocity(&self) -> Option<&PathVelocity> {
        self.path.as_ref()
    }
}

impl PartialEq for CommandedVelocity {
    /**
     * Compare velocity values independent of owned or reusable storage form.
     */
    fn eq(&self, other: &Self) -> bool {
        self.axis_velocities() == other.axis_velocities() && self.path == other.path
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
        Ok(Self {
            value,
            unit: UnitStorage::new(unit),
        })
    }

    /**
     * Reuse a previously validated path unit while changing only its value.
     */
    pub(crate) fn with_unit(value: Scalar, unit: &PathVelocity) -> Self {
        Self {
            value,
            unit: unit.unit.clone(),
        }
    }

    /**
     * Create a zero-valued unit template for movement sampling.
     */
    pub(crate) fn unit_template(unit: &AxisUnit) -> Self {
        Self {
            value: 0.0,
            unit: UnitStorage::new(unit.clone()),
        }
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
        self.unit.as_unit()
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
