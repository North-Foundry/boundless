use std::time::Duration;

use crate::Position;

/// A terminal or segment boundary reached during one cursor advance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CursorBoundary {
    /// The beginning of the path or trajectory.
    Start,
    /// The end of the path or trajectory.
    End,
    /// Both boundaries coincide on a zero-length path.
    Coincident,
    /// The zero-based trajectory segment entered at a corner.
    Segment(usize),
}

/// The position, waypoints, boundary, and time budget after one cursor tick.
#[derive(Clone, Debug, PartialEq)]
pub struct CursorStep {
    position: Position,
    waypoints: Vec<Position>,
    boundary: Option<CursorBoundary>,
    available_time: Duration,
    consumed_time: Duration,
}

impl CursorStep {
    /**
     * Borrow the resulting absolute commanded position.
     */
    pub fn position(&self) -> &Position {
        &self.position
    }

    /**
     * Borrow targets and crossed contour corners in travel order, excluding
     * the position at the start of this tick. Holding ticks have no waypoints.
     */
    pub fn waypoints(&self) -> &[Position] {
        &self.waypoints
    }

    /**
     * Transfer the traversed position chain without copying it.
     */
    pub fn into_waypoints(self) -> Vec<Position> {
        self.waypoints
    }

    /**
     * Return the last boundary reached in this tick, if any.
     */
    pub fn boundary(&self) -> Option<CursorBoundary> {
        self.boundary
    }

    /**
     * Return the tick's supplied advancement-time budget.
     */
    pub fn available_time(&self) -> Duration {
        self.available_time
    }

    /**
     * Return advancement time consumed before stopping at a boundary.
     */
    pub fn consumed_time(&self) -> Duration {
        self.consumed_time
    }

    /**
     * Return time left after reaching a boundary, or the full budget for a hold.
     */
    pub fn remaining_time(&self) -> Duration {
        self.available_time - self.consumed_time
    }

    /**
     * Create a fully validated cursor-step result.
     */
    pub(crate) fn new(
        position: Position,
        waypoints: Vec<Position>,
        boundary: Option<CursorBoundary>,
        available_time: Duration,
        consumed_time: Duration,
    ) -> Self {
        Self {
            position,
            waypoints,
            boundary,
            available_time,
            consumed_time,
        }
    }
}
