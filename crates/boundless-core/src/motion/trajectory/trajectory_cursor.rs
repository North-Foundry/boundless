use std::time::Duration;

use boundless_math::Scalar;

use crate::motion::{cursor::advance::advance_distance, path::sample_checked};
use crate::{AxisUnit, CursorBoundary, CursorError, CursorStep, PathLength, Position};

use super::{Trajectory, TrajectorySegment};

/// Move bidirectionally through a complete trajectory using signed feed.
pub struct TrajectoryCursor {
    trajectory: Trajectory,
    distance: Scalar,
    active_segment: usize,
}

impl TrajectoryCursor {
    /**
     * Create a cursor at the trajectory's exact initial position.
     */
    pub fn new(trajectory: Trajectory) -> Self {
        Self {
            trajectory,
            distance: 0.0,
            active_segment: 0,
        }
    }

    /**
     * Advance by signed distance, crossing any number of checked segments.
     * The final sampled position is appended after any corners crossed.
     */
    pub fn advance(
        &mut self,
        signed_velocity: Scalar,
        unit: &AxisUnit,
        available_time: Duration,
    ) -> Result<CursorStep, CursorError> {
        let advance = advance_distance(
            self.distance,
            self.trajectory.length.value(),
            signed_velocity,
            unit,
            self.trajectory.length.unit(),
            available_time,
        )?;
        let next_segment = if advance.moved {
            self.segment_for(advance.distance, signed_velocity)
        } else {
            self.active_segment
        };
        let position = self.sample_at(advance.distance, next_segment)?;
        let (mut waypoints, last_corner) = self.crossed_waypoints(self.distance, advance.distance);
        if advance.moved && waypoints.last() != Some(&position) {
            waypoints.push(position.clone());
        }
        let boundary = advance.boundary.or(last_corner);
        self.distance = advance.distance;
        self.active_segment = next_segment;
        Ok(CursorStep::new(
            position,
            waypoints,
            boundary,
            available_time,
            advance.consumed_time,
        ))
    }

    /**
     * Sample the current absolute position, preserving exact segment endpoints.
     */
    pub fn position(&self) -> Result<Position, CursorError> {
        self.sample_at(self.distance, self.active_segment)
    }

    /**
     * Return total normalized progress from the trajectory start.
     */
    pub fn progress(&self) -> Scalar {
        self.distance / self.trajectory.length.value()
    }

    /**
     * Return current cumulative distance from the trajectory start.
     */
    pub fn distance(&self) -> Scalar {
        self.distance
    }

    /**
     * Borrow the total trajectory length and its unit.
     */
    pub fn length(&self) -> &PathLength {
        &self.trajectory.length
    }

    /**
     * Return the zero-based active segment index.
     */
    pub fn active_segment(&self) -> usize {
        self.active_segment
    }

    /**
     * Borrow the active measured segment.
     */
    pub fn active_segment_data(&self) -> &TrajectorySegment {
        &self.trajectory.segments[self.active_segment]
    }

    /**
     * Report whether the cursor is at the exact trajectory start.
     */
    pub fn is_at_start(&self) -> bool {
        self.distance == 0.0
    }

    /**
     * Report whether the cursor is at the exact trajectory end.
     */
    pub fn is_at_end(&self) -> bool {
        self.distance == self.trajectory.length.value()
    }

    /**
     * Reset to the exact trajectory start and first segment.
     */
    pub fn reset(&mut self) {
        self.distance = 0.0;
        self.active_segment = 0;
    }

    /**
     * Assign a joint to the following segment during forward travel and the preceding
     * segment during reverse travel.
     */
    fn segment_for(&self, distance: Scalar, velocity: Scalar) -> usize {
        let segments = self.trajectory.segments();
        if velocity < 0.0 {
            segments.partition_point(|segment| segment.cumulative_end < distance)
        } else {
            segments
                .partition_point(|segment| segment.cumulative_end <= distance)
                .min(segments.len() - 1)
        }
    }

    /**
     * Sample a cumulative distance using the selected segment, retaining exact
     * stored coordinates at every segment endpoint.
     */
    fn sample_at(&self, distance: Scalar, index: usize) -> Result<Position, CursorError> {
        let segment = &self.trajectory.segments[index];
        if distance == segment.cumulative_start {
            return Ok(segment.start().clone());
        }
        if distance == segment.cumulative_end {
            return Ok(segment.target().clone());
        }
        let interval_width = segment.cumulative_end - segment.cumulative_start;
        let local_distance = distance - segment.cumulative_start;
        let progress = (local_distance / interval_width).min(Scalar::next_down(1.0));
        let mut output = vec![0.0; self.trajectory.axis_space().dimension()];
        sample_checked(&segment.path, progress, &mut output)?;
        let position = self
            .trajectory
            .axis_space()
            .position(output)
            .map_err(crate::MotionError::from)?;
        Ok(position)
    }

    /**
     * Collect crossed endpoints and the final corner identity in travel order.
     */
    fn crossed_waypoints(
        &self,
        from: Scalar,
        to: Scalar,
    ) -> (Vec<Position>, Option<CursorBoundary>) {
        let segments = self.trajectory.segments();
        if from == to {
            return (Vec::new(), None);
        }
        if from < to {
            let first = segments.partition_point(|segment| segment.cumulative_end <= from);
            let end = segments.partition_point(|segment| segment.cumulative_end <= to);
            let corner =
                (end > first && end < segments.len()).then_some(CursorBoundary::Segment(end));
            let waypoints = segments[first..end]
                .iter()
                .map(|segment| segment.target().clone())
                .collect();
            (waypoints, corner)
        } else {
            let first = segments.partition_point(|segment| segment.cumulative_start < to);
            let end = segments.partition_point(|segment| segment.cumulative_start < from);
            let corner = (end > first && first > 0).then(|| CursorBoundary::Segment(first - 1));
            let waypoints = segments[first..end]
                .iter()
                .rev()
                .map(|segment| segment.start().clone())
                .collect();
            (waypoints, corner)
        }
    }
}
