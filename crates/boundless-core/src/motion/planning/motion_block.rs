use super::PlanningError;
use crate::{FeedRate, LinearPath, MotionError, Path, motion::path::sample_checked};

/// One feed-programmed affine path. Its index identifies it in the final plan.
#[derive(Clone, Debug)]
pub struct MotionBlock {
    pub(super) path: LinearPath,
    pub(super) feed: FeedRate,
    pub(super) stop: bool,
}

impl MotionBlock {
    /**
     * Request coordinated motion, allowing a continuous exit where feasible.
     */
    pub fn new(path: LinearPath, feed: FeedRate) -> Self {
        Self {
            path,
            feed,
            stop: false,
        }
    }

    /**
     * Resolve an external path that guarantees affine progress. Its endpoints
     * fully determine the geometry used for projection and execution.
     */
    pub fn from_path(path: &dyn Path, feed: FeedRate) -> Result<Self, PlanningError> {
        if !path.has_linear_progress() {
            return Err(PlanningError::UnsupportedGeometry);
        }
        let endpoint = |progress| -> Result<_, MotionError> {
            let mut values = vec![0.0; path.axis_space().dimension()];
            sample_checked(path, progress, &mut values)?;
            Ok(path.axis_space().position(values)?)
        };
        Ok(Self::new(
            LinearPath::new(endpoint(0.0)?, endpoint(1.0)?)?,
            feed,
        ))
    }

    /**
     * Require an exact stop at this block's target.
     */
    pub fn stop_after(mut self) -> Self {
        self.stop = true;
        self
    }
}
