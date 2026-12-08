use std::time::Duration;

use boundless_math::Scalar;

use super::{path::sample_checked, progress::elapsed_progress};
use crate::{
    AxisSpace, CommandedVelocity, LinearPath, MotionError, MotionTiming, Path, PathLength,
    Position, euclidean_linear_length, validate_path_sample,
};

/// A geometric path parameterized by a positive duration and external time.
pub struct TimedMovement {
    path: Box<dyn Path>,
    duration: Duration,
    timing: MotionTiming,
    path_length: Option<PathLength>,
    commanded_velocity: Option<CommandedVelocity>,
    start: Position,
    target: Position,
}

impl TimedMovement {
    /**
     * Validate the duration and both geometric endpoints before storing an
     * owned path. An external implementation must keep its geometry fixed.
     */
    pub fn new(path: impl Path + 'static, duration: Duration) -> Result<Self, MotionError> {
        Self::from_boxed(Box::new(path), duration)
    }

    /**
     * Retain the timing request and measurement alongside validated execution.
     */
    pub(super) fn from_plan(
        path: LinearPath,
        duration: Duration,
        timing: MotionTiming,
        path_length: Option<PathLength>,
    ) -> Result<Self, MotionError> {
        if duration.is_zero() {
            return Err(MotionError::ZeroDuration);
        }
        let (start, target) = path.endpoints();
        let start = start.clone();
        let target = target.clone();
        Ok(Self::from_validated(
            Box::new(path),
            duration,
            timing,
            start,
            target,
            path_length,
        ))
    }

    /**
     * Validate endpoints of a dynamically selected owned path.
     */
    pub fn from_boxed(path: Box<dyn Path>, duration: Duration) -> Result<Self, MotionError> {
        if duration.is_zero() {
            return Err(MotionError::ZeroDuration);
        }
        let axis_space = path.axis_space();
        let mut output = vec![0.0; axis_space.dimension()];
        sample_checked(path.as_ref(), 0.0, &mut output)?;
        let start = axis_space.position(output.as_slice())?;
        sample_checked(path.as_ref(), 1.0, &mut output)?;
        let target = axis_space.position(output)?;
        let path_length = if path.has_linear_progress() {
            euclidean_linear_length(&start, &target).ok()
        } else {
            None
        };
        Ok(Self::from_validated(
            path,
            duration,
            duration.into(),
            start,
            target,
            path_length,
        ))
    }

    /**
     * Assemble validated execution and compute optional velocity diagnostics.
     */
    fn from_validated(
        path: Box<dyn Path>,
        duration: Duration,
        timing: MotionTiming,
        start: Position,
        target: Position,
        path_length: Option<PathLength>,
    ) -> Self {
        let commanded_velocity = path
            .has_linear_progress()
            .then(|| CommandedVelocity::linear(&start, &target, duration, path_length.as_ref()));
        Self {
            path,
            duration,
            timing,
            path_length,
            commanded_velocity,
            start,
            target,
        }
    }

    /**
     * Return the immutable definitions validated at construction.
     */
    pub fn axis_space(&self) -> &AxisSpace {
        self.start.axis_space()
    }

    /**
     * Return the full positive movement duration.
     */
    pub fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Return the original programming request used to construct the movement.
     */
    pub fn timing(&self) -> MotionTiming {
        self.timing
    }

    /**
     * Borrow the measured path length, if available.
     */
    pub fn path_length(&self) -> Option<&PathLength> {
        self.path_length.as_ref()
    }

    /**
     * Borrow the constant analytical interior velocity, when the geometry
     * declares affine progress. Boundary velocity is left to the caller.
     */
    pub fn commanded_velocity(&self) -> Option<&CommandedVelocity> {
        self.commanded_velocity.as_ref()
    }

    /**
     * Borrow the validated absolute position at elapsed time zero.
     */
    pub fn start(&self) -> &Position {
        &self.start
    }

    /**
     * Borrow the validated absolute position at the full duration.
     */
    pub fn target(&self) -> &Position {
        &self.target
    }

    /**
     * Return normalized progress for elapsed time in [zero, duration].
     * Preserve exact endpoint values and keep interior progress below one.
     */
    pub fn progress_at(&self, elapsed: Duration) -> Result<Scalar, MotionError> {
        if elapsed > self.duration {
            return Err(MotionError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration,
            });
        }
        Ok(if elapsed.is_zero() {
            0.0
        } else if elapsed == self.duration {
            1.0
        } else {
            elapsed_progress(elapsed, self.duration)
        })
    }

    /**
     * Write a position for an explicitly supplied elapsed time in
     * [zero, duration]. The buffer must match the movement axis dimension.
     */
    pub fn sample(&self, elapsed: Duration, output: &mut [Scalar]) -> Result<(), MotionError> {
        let progress = self.progress_at(elapsed)?;
        if elapsed.is_zero() || elapsed == self.duration {
            validate_path_sample(self.axis_space(), 0.0, output)?;
            let endpoint = if elapsed.is_zero() {
                &self.start
            } else {
                &self.target
            };
            output.copy_from_slice(endpoint.as_slice());
        } else {
            sample_checked(self.path.as_ref(), progress, output)?;
        }
        Ok(())
    }

    /**
     * Return an absolute position associated with this movement's axis space.
     */
    pub fn position_at(&self, elapsed: Duration) -> Result<Position, MotionError> {
        let mut output = vec![0.0; self.axis_space().dimension()];
        self.sample(elapsed, &mut output)?;
        Ok(self.axis_space().position(output)?)
    }
}
