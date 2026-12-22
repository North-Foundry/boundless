//! Static command ownership in the machine's configured bus order.

use crate::machine::MAX_AXES;
use thiserror::Error;

const _: () = assert!(MAX_AXES <= u16::BITS as usize);

/**
 * A nonempty set of machine slots a source may command. Indices are local
 * to one ordered machine configuration, just like the HAL setpoint slice.
 * Ownership persists through holds, zero velocity and missing samples.
 */
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AxisOwnership {
    axis_count: usize,
    mask: u16,
}

/**
 * An invalid machine width, source declaration or collection of assignments.
 */
#[derive(Clone, Copy, Debug, Error, PartialEq, Eq)]
pub enum AxisOwnershipError {
    /// The configured machine must fit the fixed cyclic buffers.
    #[error("invalid machine axis count")]
    InvalidAxisCount,
    /// Every source must control at least one axis.
    #[error("motion source owns no axes")]
    Empty,
    /// The index lies outside the configured machine.
    #[error("invalid machine axis index {0}")]
    InvalidIndex(usize),
    /// One source listed the same index twice.
    #[error("duplicate axis index {0} in source declaration")]
    Duplicate(usize),
    /// Multiple sources claim the same command slot.
    #[error("multiple motion sources own axis {0}")]
    Overlap(usize),
    /// A declaration was prepared for a different number of machine axes.
    #[error("axis ownership does not match the machine axis count")]
    AxisCountMismatch,
}

impl AxisOwnership {
    /**
     * Resolve zero-based machine indices once during setup. Input order
     * does not affect the resulting set or its iteration order.
     */
    pub fn new(axis_count: usize, indices: &[usize]) -> Result<Self, AxisOwnershipError> {
        validate_count(axis_count)?;
        if indices.is_empty() {
            return Err(AxisOwnershipError::Empty);
        }
        let mut mask = 0;
        for &axis in indices {
            if axis >= axis_count {
                return Err(AxisOwnershipError::InvalidIndex(axis));
            }
            let bit = 1u16 << axis;
            if mask & bit != 0 {
                return Err(AxisOwnershipError::Duplicate(axis));
            }
            mask |= bit;
        }
        Ok(Self { axis_count, mask })
    }

    /**
     * Reserve every configured slot, including any axis stationary for
     * some or all of the current path.
     */
    pub fn all(axis_count: usize) -> Result<Self, AxisOwnershipError> {
        validate_count(axis_count)?;
        Ok(Self {
            axis_count,
            mask: u16::MAX >> (u16::BITS as usize - axis_count),
        })
    }

    /**
     * Return the width of the full machine batch, including unowned slots.
     */
    pub fn axis_count(self) -> usize {
        self.axis_count
    }

    /**
     * Test command authority. Indices outside this machine return false.
     */
    pub fn owns(self, axis: usize) -> bool {
        axis < self.axis_count && self.mask & (1u16 << axis) != 0
    }

    /**
     * Visit only owned slots in ascending machine order.
     */
    pub fn indices(self) -> impl Iterator<Item = usize> {
        (0..self.axis_count).filter(move |&axis| self.owns(axis))
    }

    /**
     * Combine a pair of exclusive assignments for one machine at setup.
     */
    pub(super) fn disjoint_union(
        axis_count: usize,
        pair: [Self; 2],
    ) -> Result<Self, AxisOwnershipError> {
        Self::validate_disjoint(axis_count, &pair)?;
        Ok(Self {
            axis_count,
            mask: pair[0].mask | pair[1].mask,
        })
    }

    /**
     * Check exclusive command slots before cyclic execution. Gaps are allowed.
     * Report the lowest conflicting axis of the first overlapping assignment.
     *
     * All declarations must use the same machine and axis order. This checks
     * width and exclusivity only. A machine-specific check must separately
     * establish that coupled joints, transmissions and constraints permit
     * independent control before any sources can run together.
     */
    pub fn validate_disjoint(
        axis_count: usize,
        assignments: &[Self],
    ) -> Result<(), AxisOwnershipError> {
        validate_count(axis_count)?;
        let mut claimed = 0;
        for assignment in assignments {
            if assignment.axis_count != axis_count {
                return Err(AxisOwnershipError::AxisCountMismatch);
            }
            let overlap = claimed & assignment.mask;
            if overlap != 0 {
                return Err(AxisOwnershipError::Overlap(
                    overlap.trailing_zeros() as usize
                ));
            }
            claimed |= assignment.mask;
        }
        Ok(())
    }
}

/**
 * Reject widths that cannot map to the CNC's command and feedback arrays.
 */
fn validate_count(axis_count: usize) -> Result<(), AxisOwnershipError> {
    if (1..=MAX_AXES).contains(&axis_count) {
        Ok(())
    } else {
        Err(AxisOwnershipError::InvalidAxisCount)
    }
}
