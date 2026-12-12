use super::{PathControl, PlanningError};
use crate::{FeedRate, Geometry, LinearPath, MotionError, Path, motion::path::sample_checked};

/// One feed-programmed path with immutable local permissions.
#[derive(Clone, Debug)]
pub struct MotionBlock {
    pub(super) path: Geometry,
    pub(super) feed: FeedRate,
    stop: bool,
    pub(super) protected: bool,
    control: PathControl,
}

impl MotionBlock {
    /**
     * Request coordinated motion, allowing a continuous exit where feasible.
     */
    pub fn new(path: impl Into<Geometry>, feed: FeedRate) -> Self {
        Self {
            path: path.into(),
            protected: false,
            control: PathControl::default(),
            feed,
            stop: false,
        }
    }

    /**
     * Resolve an external path that guarantees affine progress. Its endpoints
     * and any validated local displacement determine the affine geometry.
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
        let start = endpoint(0.0)?;
        let target = endpoint(1.0)?;
        let line = match path.local_displacement() {
            Some(delta) => LinearPath::with_local_displacement(start, target, delta.to_vec())
                .map_err(|_| PlanningError::UnsupportedGeometry)?,
            None => LinearPath::new(start, target)?,
        };
        Ok(Self::new(line, feed))
    }

    /**
     * Require an exact stop at this block's target.
     */
    pub fn stop_after(mut self) -> Self {
        self.stop = true;
        self
    }

    /**
     * Set geometric authorization without cancelling an explicit stop or barrier.
     */
    pub fn with_path_control(mut self, control: PathControl) -> Self {
        self.control = control;
        self
    }

    /**
     * Preserve the target even where nonzero junction speed remains feasible.
     */
    pub fn protect_after(mut self) -> Self {
        self.protected = true;
        self
    }

    /**
     * Inspect the effective requirement at this block's exit.
     */
    pub fn requires_stop(&self) -> bool {
        self.stop || self.control == PathControl::ExactStop
    }

    /**
     * Inspect the explicit geometry barrier independently of a required stop.
     */
    pub fn is_protected_after(&self) -> bool {
        self.protected
    }

    /**
     * Return the programmed mode.
     */
    pub fn path_control(&self) -> PathControl {
        self.control
    }

    /**
     * Borrow the programmed or generated path.
     */
    pub fn geometry(&self) -> &Geometry {
        &self.path
    }

    /**
     * Return the feed cap with its original time basis.
     */
    pub fn feed(&self) -> FeedRate {
        self.feed
    }
}
