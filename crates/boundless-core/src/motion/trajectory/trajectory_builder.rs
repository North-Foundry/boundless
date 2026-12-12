use crate::{CursorError, Geometry, PathLength, PathMetric};

use super::{Trajectory, TrajectorySegment};

/// Build a trajectory while checking metric, continuity, units and ordering.
pub struct TrajectoryBuilder<'metric> {
    metric: Box<dyn PathMetric + 'metric>,
    segments: Vec<TrajectorySegment>,
}

impl<'metric> TrajectoryBuilder<'metric> {
    /**
     * Create an empty builder with a path metric policy.
     */
    pub fn new(metric: impl PathMetric + 'metric) -> Self {
        Self {
            metric: Box::new(metric),
            segments: Vec::new(),
        }
    }

    /**
     * Measure and append one path after checking compatibility and exact
     * positional continuity. A rejected path leaves the builder intact.
     */
    pub fn push(&mut self, path: impl Into<Geometry>) -> Result<&mut Self, CursorError> {
        let path = path.into();
        let (start, target) = path.endpoints();
        let previous = self.segments.last();
        if let Some(previous) = previous {
            if !previous
                .target()
                .axis_space()
                .is_compatible(start.axis_space())
            {
                return Err(CursorError::IncompatibleAxisSpace);
            }
            if previous.target() != start {
                return Err(CursorError::DisconnectedSegments);
            }
        }

        let length = if let Some(curve) = path.curve() {
            self.metric.curve_length(curve)?
        } else {
            self.metric
                .affine_length(path.linear().expect("non-curve geometry is affine"))?
        };
        if path.linear().is_some() && start == target && length.value() != 0.0 {
            return Err(CursorError::InvalidStationaryLength);
        }
        if length.value() == 0.0 {
            return Err(CursorError::ZeroLengthSegment);
        }
        if previous.is_some_and(|segment| segment.length().unit() != length.unit()) {
            return Err(CursorError::IncompatibleUnits);
        }

        let cumulative_start = previous.map_or(0.0, TrajectorySegment::cumulative_end);
        let cumulative_end = cumulative_start + length.value();
        if !cumulative_end.is_finite() {
            return Err(CursorError::CumulativeLengthOverflow);
        }
        if cumulative_end <= cumulative_start {
            return Err(CursorError::CumulativeOrderingLost);
        }

        self.segments.push(TrajectorySegment {
            path,
            length,
            cumulative_start,
            cumulative_end,
        });
        Ok(self)
    }

    /**
     * Build a nonempty trajectory with a checked finite cumulative length.
     */
    pub fn build(self) -> Result<Trajectory, CursorError> {
        let last = self.segments.last().ok_or(CursorError::EmptyTrajectory)?;
        let length = PathLength::new(last.cumulative_end(), last.length().unit().clone())?;
        Ok(Trajectory {
            segments: self.segments,
            length,
        })
    }
}
