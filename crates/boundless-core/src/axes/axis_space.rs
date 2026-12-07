use std::sync::Arc;

use super::{AxisConfig, AxisError, AxisId, AxisSpaceBuilder, Position};
use boundless_math::Scalar;

/// Immutable ordered collection of uniquely named coordinate axes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AxisSpace {
    axes: Arc<[AxisConfig]>,
}

impl AxisSpace {
    /**
     * Start building an axis space by appending axis declarations in order.
     */
    pub fn builder() -> AxisSpaceBuilder {
        AxisSpaceBuilder::new()
    }

    /**
     * Return the number of configured coordinates.
     */
    pub fn dimension(&self) -> usize {
        self.axes.len()
    }

    /**
     * Borrow axis declarations in their stable coordinate order.
     */
    pub fn axes(&self) -> &[AxisConfig] {
        &self.axes
    }

    /**
     * Resolve an exact, case-sensitive axis name to its stable identifier.
     */
    pub fn axis_id(&self, name: &str) -> Result<AxisId, AxisError> {
        self.axes
            .iter()
            .position(|axis| axis.name() == name)
            .map(AxisId::new)
            .ok_or_else(|| AxisError::UnknownAxis(name.to_owned()))
    }

    /**
     * Look up an axis declaration by its identifier.
     */
    pub fn axis(&self, id: AxisId) -> Result<&AxisConfig, AxisError> {
        self.axes
            .get(id.index())
            .ok_or(AxisError::InvalidAxisId(id.index()))
    }

    /**
     * Compare complete ordered axis declarations, including names, kinds,
     * and units.
     */
    pub fn is_compatible(&self, other: &Self) -> bool {
        self == other
    }

    /**
     * Bind finite coordinates to this axis space after checking dimension.
     */
    pub fn position(&self, coordinates: impl Into<Vec<Scalar>>) -> Result<Position, AxisError> {
        Position::new(self.clone(), coordinates.into())
    }

    /**
     * Construct an axis space from validated ordered declarations.
     */
    pub(super) fn from_axes(axes: Vec<AxisConfig>) -> Self {
        Self { axes: axes.into() }
    }
}
