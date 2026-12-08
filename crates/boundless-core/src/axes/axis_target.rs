use std::collections::HashSet;

use boundless_math::Scalar;
use thiserror::Error;

use super::{AxisError, DistanceMode, Position};

/// A named coordinate or displacement supplied as part of a partial target.
#[derive(Clone, Debug, PartialEq)]
pub struct AxisTarget {
    name: String,
    value: Scalar,
}

impl AxisTarget {
    /**
     * Create a target value whose axis name is resolved against a position later.
     */
    pub fn new(name: impl Into<String>, value: Scalar) -> Self {
        Self {
            name: name.into(),
            value,
        }
    }

    /**
     * Borrow the deferred, case-sensitive axis name.
     */
    pub fn name(&self) -> &str {
        &self.name
    }

    /**
     * Return the supplied coordinate or displacement value.
     */
    pub fn value(&self) -> Scalar {
        self.value
    }
}

/// Invalid or unresolvable input for a partial axis target.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum AxisTargetError {
    /// No axis targets were supplied.
    #[error("at least one axis target is required")]
    EmptyTargets,
    /// A target axis name is empty, padded, or contains a control character.
    #[error("invalid target axis name: {0:?}")]
    InvalidAxisName(String),
    /// A target's value is NaN or infinite.
    #[error("target value for axis {0:?} must be finite")]
    NonFiniteValue(String),
    /// The current position's axis space does not define the requested name.
    #[error("unknown target axis: {0}")]
    UnknownAxis(String),
    /// More than one target names the same axis.
    #[error("duplicate target for axis: {0}")]
    DuplicateAxis(String),
    /// Applying a relative offset produced an unrepresentable coordinate.
    #[error("resolved coordinate for axis {0:?} is not finite")]
    NonFiniteResolvedCoordinate(String),
    /// Binding the resolved coordinates to the current axis space failed.
    #[error(transparent)]
    Position(#[from] AxisError),
}

/**
 * Reject invalid target definitions before an axis space is available.
 */
pub(crate) fn validate_axis_targets(targets: &[AxisTarget]) -> Result<(), AxisTargetError> {
    if targets.is_empty() {
        return Err(AxisTargetError::EmptyTargets);
    }
    let mut supplied = HashSet::with_capacity(targets.len());
    for target in targets {
        let name = target.name();
        if name.is_empty() || name.trim() != name || name.chars().any(char::is_control) {
            return Err(AxisTargetError::InvalidAxisName(name.to_owned()));
        }
        if !target.value.is_finite() {
            return Err(AxisTargetError::NonFiniteValue(name.to_owned()));
        }
        if !supplied.insert(name) {
            return Err(AxisTargetError::DuplicateAxis(name.to_owned()));
        }
    }
    Ok(())
}

/**
 * Resolve named partial targets into a full position in the current axis space.
 *
 * Unspecified coordinates retain their current values. Axis names are bound
 * only during this call, so target declarations can be reused with compatible
 * axis spaces whose local indices differ.
 */
pub fn resolve_axis_targets(
    current: &Position,
    targets: &[AxisTarget],
    mode: DistanceMode,
) -> Result<Position, AxisTargetError> {
    validate_axis_targets(targets)?;
    let space = current.axis_space();
    let mut coordinates = current.as_slice().to_vec();
    for target in targets {
        let index = space
            .axis_id(&target.name)
            .map_err(|_| AxisTargetError::UnknownAxis(target.name.clone()))?
            .index();
        let resolved = match mode {
            DistanceMode::Absolute => target.value,
            DistanceMode::Incremental => coordinates[index] + target.value,
        };
        if !resolved.is_finite() {
            return Err(AxisTargetError::NonFiniteResolvedCoordinate(
                target.name.clone(),
            ));
        }
        coordinates[index] = resolved;
    }

    Ok(space.position(coordinates)?)
}
