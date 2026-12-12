use crate::{AxisSpace, PathLength, PathMetric, Position};

use super::{TrajectoryBuilder, TrajectorySegment};

/// A checked, ordered sequence of distance-parameterized path segments.
pub struct Trajectory {
    pub(super) segments: Vec<TrajectorySegment>,
    pub(super) length: PathLength,
}

impl Trajectory {
    /**
     * Start building a trajectory measured with the supplied path metric.
     */
    pub fn builder<'metric>(metric: impl PathMetric + 'metric) -> TrajectoryBuilder<'metric> {
        TrajectoryBuilder::new(metric)
    }

    /**
     * Borrow the ordered axis definitions shared by every segment.
     */
    pub fn axis_space(&self) -> &AxisSpace {
        self.start().axis_space()
    }

    /**
     * Borrow all measured segments in trajectory order.
     */
    pub fn segments(&self) -> &[TrajectorySegment] {
        &self.segments
    }

    /**
     * Borrow the total measured trajectory length and its unit.
     */
    pub fn length(&self) -> &PathLength {
        &self.length
    }

    /**
     * Borrow the exact initial position.
     */
    pub fn start(&self) -> &Position {
        self.segments[0].start()
    }

    /**
     * Borrow the exact final position.
     */
    pub fn target(&self) -> &Position {
        self.segments[self.segments.len() - 1].target()
    }
}
