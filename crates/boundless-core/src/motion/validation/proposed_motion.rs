use std::time::Duration;

use crate::Position;

/// A position proposal with a piecewise-linear interpretation and an aggregate duration.
#[derive(Clone, Copy, Debug)]
pub struct ProposedMotion<'motion> {
    start_position: &'motion Position,
    waypoints: &'motion [Position],
    duration: Duration,
}

impl<'motion> ProposedMotion<'motion> {
    /**
     * Borrow the start, ordered target waypoints, and aggregate duration.
     *
     * The caller performs structural validation before constructing a proposal.
     * An empty waypoint list represents a stationary hold at the start.
     */
    pub(crate) fn new(
        start_position: &'motion Position,
        waypoints: &'motion [Position],
        duration: Duration,
    ) -> Self {
        Self {
            start_position,
            waypoints,
            duration,
        }
    }

    /**
     * Borrow the position at which the proposed motion starts.
     */
    pub fn start_position(&self) -> &Position {
        self.start_position
    }

    /**
     * Borrow the final waypoint, or the start for an empty stationary hold.
     */
    pub fn target_position(&self) -> &Position {
        self.waypoints.last().unwrap_or(self.start_position)
    }

    /**
     * Borrow target waypoints in their execution order.
     */
    pub fn waypoints(&self) -> &[Position] {
        self.waypoints
    }

    /**
     * Iterate ordered linear segments, including the final explicit endpoint.
     */
    pub fn segments(&self) -> impl Iterator<Item = MotionSegmentRef<'_>> {
        let mut start = self.start_position;
        self.waypoints.iter().map(move |target| {
            let segment = MotionSegmentRef { start, target };
            start = target;
            segment
        })
    }

    /**
     * Return the aggregate duration assigned to this proposal.
     */
    pub fn duration(&self) -> Duration {
        self.duration
    }
}

/// Borrowed endpoints of one ordered linear segment in a proposal.
#[derive(Clone, Copy, Debug)]
pub struct MotionSegmentRef<'motion> {
    start: &'motion Position,
    target: &'motion Position,
}

impl MotionSegmentRef<'_> {
    /**
     * Borrow the segment's start position.
     */
    pub fn start_position(&self) -> &Position {
        self.start
    }

    /**
     * Borrow the segment's target position.
     */
    pub fn target_position(&self) -> &Position {
        self.target
    }
}
