use boundless_math::Scalar;

use crate::{LinearPath, PathLength, Position};

/// A linear segment with measured length and cumulative distance interval.
pub struct TrajectorySegment {
    pub(super) path: LinearPath,
    pub(super) length: PathLength,
    pub(super) cumulative_start: Scalar,
    pub(super) cumulative_end: Scalar,
}

impl TrajectorySegment {
    /**
     * Borrow the segment's linear geometric path.
     */
    pub fn path(&self) -> &LinearPath {
        &self.path
    }

    /**
     * Borrow the exact segment start.
     */
    pub fn start(&self) -> &Position {
        self.path.endpoints().0
    }

    /**
     * Borrow the exact segment target.
     */
    pub fn target(&self) -> &Position {
        self.path.endpoints().1
    }

    /**
     * Borrow the measured segment length.
     */
    pub fn length(&self) -> &PathLength {
        &self.length
    }

    /**
     * Return the inclusive cumulative distance at which this segment starts.
     */
    pub fn cumulative_start(&self) -> Scalar {
        self.cumulative_start
    }

    /**
     * Return the cumulative distance at which this segment ends.
     */
    pub fn cumulative_end(&self) -> Scalar {
        self.cumulative_end
    }
}
