use std::time::Duration;

use boundless_math::Scalar;

use super::{CursorError, CursorStep, advance::advance_distance};
use crate::{AxisUnit, Path, PathLength, PathMetric, Position, motion::path::sample_checked};

/// A stateful cursor that advances or reverses by signed metric distance.
pub struct PathCursor<'path> {
    path: Box<dyn Path + 'path>,
    start: Position,
    target: Position,
    length: PathLength,
    distance: Scalar,
}

impl<'path> PathCursor<'path> {
    /**
     * Validate affine geometry and measure its endpoints with the supplied
     * path metric. The metric unit governs every later advancement.
     */
    pub fn new(path: impl Path + 'path, metric: impl PathMetric) -> Result<Self, CursorError> {
        Self::from_boxed(Box::new(path), &metric)
    }

    /**
     * Validate an owned path selected through a heterogeneous collection.
     */
    pub fn from_boxed(
        path: Box<dyn Path + 'path>,
        metric: &(impl PathMetric + ?Sized),
    ) -> Result<Self, CursorError> {
        if !path.has_linear_progress() {
            return Err(CursorError::NonAffinePath);
        }
        let axis_space = path.axis_space();
        let mut output = vec![0.0; axis_space.dimension()];
        sample_checked(path.as_ref(), 0.0, &mut output)?;
        let start = axis_space
            .position(output.clone())
            .map_err(crate::MotionError::from)?;
        sample_checked(path.as_ref(), 1.0, &mut output)?;
        let target = axis_space
            .position(output)
            .map_err(crate::MotionError::from)?;
        let length = metric.linear_length(&start, &target)?;
        if length.value() == 0.0 && start != target {
            return Err(CursorError::InvalidZeroLengthPath);
        }
        if length.value() > 0.0 && start == target {
            return Err(CursorError::InvalidStationaryLength);
        }
        Ok(Self {
            path,
            start,
            target,
            length,
            distance: 0.0,
        })
    }

    /**
     * Advance by signed distance `velocity * available_time`, clamped to the
     * path. Velocity must use the path length's explicit unit per second.
     */
    pub fn advance(
        &mut self,
        signed_velocity: Scalar,
        unit: &AxisUnit,
        available_time: Duration,
    ) -> Result<CursorStep, CursorError> {
        let advance = advance_distance(
            self.distance,
            self.length.value(),
            signed_velocity,
            unit,
            self.length.unit(),
            available_time,
        )?;
        let position = self.sample_distance(advance.distance)?;
        let waypoints = if advance.moved {
            vec![position.clone()]
        } else {
            Vec::new()
        };
        self.distance = advance.distance;
        Ok(CursorStep::new(
            position,
            waypoints,
            advance.boundary,
            available_time,
            advance.consumed_time,
        ))
    }

    /**
     * Sample and return the exact current absolute position on the path.
     */
    pub fn position(&self) -> Result<Position, CursorError> {
        self.sample_distance(self.distance)
    }

    /**
     * Sample any validated distance without changing cursor state.
     */
    fn sample_distance(&self, distance: Scalar) -> Result<Position, CursorError> {
        if distance == 0.0 {
            return Ok(self.start.clone());
        }
        if distance == self.length.value() {
            return Ok(self.target.clone());
        }
        let progress = (distance / self.length.value()).min(Scalar::next_down(1.0));
        let mut output = vec![0.0; self.path.axis_space().dimension()];
        sample_checked(self.path.as_ref(), progress, &mut output)?;
        let position = self
            .path
            .axis_space()
            .position(output)
            .map_err(crate::MotionError::from)?;
        Ok(position)
    }

    /**
     * Return normalized progress from the path start, or zero for a
     * zero-length path.
     */
    pub fn progress(&self) -> Scalar {
        if self.length.value() == 0.0 {
            0.0
        } else {
            self.distance / self.length.value()
        }
    }

    /**
     * Return current distance from the path start in the path length's unit.
     */
    pub fn distance(&self) -> Scalar {
        self.distance
    }

    /**
     * Borrow the validated metric length and its unit.
     */
    pub fn length(&self) -> &PathLength {
        &self.length
    }

    /**
     * Report whether the cursor is at the path's exact start boundary.
     */
    pub fn is_at_start(&self) -> bool {
        self.distance == 0.0
    }

    /**
     * Report whether the cursor is at the path's exact end boundary.
     */
    pub fn is_at_end(&self) -> bool {
        self.distance == self.length.value()
    }

    /**
     * Reset the cursor to its exact start position.
     */
    pub fn reset(&mut self) {
        self.distance = 0.0;
    }
}
