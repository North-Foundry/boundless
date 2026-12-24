//! Signed velocity control of a single finite Euclidean line.

use super::{kinematics::project_linear_displacements, online_motion::BoundedMotion};
use crate::{
    AxisKinematicLimit, AxisKinematicLimits, KinematicError, LinearPath, MetricError, MotionError,
    OnlineMotion, OnlineMotionError, OnlineMotionState, Path, PathLength,
};
use boundless_math::Scalar;
use std::time::Duration;
use thiserror::Error;

mod polyline;
pub use polyline::ReactivePolyline;

/// A rejected line, set of derivative limits or velocity evaluation.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum ReactivePathError {
    /// A temporary floor must be finite and between zero and current travel.
    #[error("lower bound outside the traversed distance")]
    InvalidLowerBound,
    /// The present retreat cannot brake to rest within the new domain.
    #[error("insufficient stopping distance for the lower bound")]
    InfeasibleLowerBound,
    #[error(transparent)]
    Metric(#[from] MetricError),
    #[error(transparent)]
    Projection(#[from] KinematicError),
    #[error(transparent)]
    Geometry(#[from] MotionError),
    #[error(transparent)]
    Tracking(#[from] OnlineMotionError),
    #[error(transparent)]
    Sequence(#[from] crate::CursorError),
}

/**
 * Track signed distance per second on one finite line. Positive requests
 * travel toward the target. Negative requests return toward the start.
 * Storage is allocated at construction and reused by every evaluation.
 * A tick performs one axis pass for sampling and one for projection. The
 * scalar solver uses at most 160 bisections when braking must start within
 * the tick. A failed numerical solve preserves the previous reference.
 *
 * ```
 * use boundless_core::{AxisKinematicLimit, AxisKinematicLimits, AxisSpace,
 *     LinearPath, ReactiveLinearPath};
 * use std::time::Duration;
 *
 * let axes = AxisSpace::builder().linear("X").linear("Y").build()?;
 * let line = LinearPath::new(axes.position([0., 0.])?, axes.position([3., 4.])?)?;
 * let limit = AxisKinematicLimit::new(Some(4.), Some(8.), None, Some(40.))?;
 * let limits = AxisKinematicLimits::new(axes, [limit; 2])?;
 * let mut path = ReactiveLinearPath::new(line, &limits)?;
 * let state = path.tick(2., Duration::from_millis(100))?;
 * assert!(state.velocity > 0.);
 * assert_eq!(path.axes()[1].velocity, 0.8 * state.velocity);
 * path.tick(-2., Duration::from_secs(2))?;
 * assert_eq!(path.state().position, 0.);
 * # Ok::<(), Box<dyn std::error::Error>>(())
 * ```
 */
#[derive(Clone, Debug)]
pub struct ReactiveLinearPath {
    path: LinearPath,
    length: PathLength,
    limits: AxisKinematicLimit,
    tracker: BoundedMotion,
    direction: Vec<Scalar>,
    positions: Vec<Scalar>,
    axes: Vec<OnlineMotionState>,
}

impl ReactiveLinearPath {
    /**
     * Start at rest at the first endpoint. The Euclidean metric requires
     * homogeneous linear millimeters or rotary degrees. Every moving axis
     * requires velocity, acceleration and jerk bounds. Optional deceleration
     * limits also apply symmetrically. Stationary axes impose no constraint.
     */
    pub fn new(path: LinearPath, limits: &AxisKinematicLimits) -> Result<Self, ReactivePathError> {
        let prepared = PreparedLine::new(&path, limits)?;
        let distance = prepared.length.value();
        let tracker = BoundedMotion::new(OnlineMotion::new(0., prepared.limits)?, distance);
        let positions = path.endpoints().0.as_slice().to_vec();
        let axes = positions
            .iter()
            .map(|&position| OnlineMotionState {
                position,
                velocity: 0.,
                acceleration: 0.,
            })
            .collect();
        Ok(Self {
            path,
            length: prepared.length,
            limits: prepared.limits,
            tracker,
            direction: prepared.direction,
            positions,
            axes,
        })
    }

    /**
     * Return the finite travel and its coordinate unit.
     */
    pub fn length(&self) -> &PathLength {
        &self.length
    }

    /**
     * Return the effective symmetric derivative limits along the line.
     */
    pub fn limits(&self) -> AxisKinematicLimit {
        self.limits
    }

    /**
     * Return distance from the start, signed speed and signed acceleration.
     */
    pub fn state(&self) -> OnlineMotionState {
        self.tracker.motion.state()
    }

    /**
     * Borrow the corresponding axis references in declaration order.
     */
    pub fn axes(&self) -> &[OnlineMotionState] {
        &self.axes
    }

    /**
     * Restrict reverse travel to a distance from the original start.
     * Reject invalid or unreachable bounds without changing the prior one.
     */
    pub fn try_set_lower_bound(&mut self, target: Scalar) -> Result<(), ReactivePathError> {
        self.tracker.try_set_lower_bound(target)
    }

    /**
     * Test rest at the active lower limit, or the origin if unrestricted.
     * Local state distinguishes coincident or rounded global references.
     */
    pub fn at_lower_bound(&self) -> bool {
        self.tracker.at_lower_bound()
    }

    /**
     * Reopen travel to the original start, preserving continuous braking.
     */
    pub fn clear_lower_bound(&mut self) {
        self.tracker.clear_lower_bound();
    }

    /**
     * Hold one finite request for a positive duration. Reversal first
     * brings both derivatives to zero. At an endpoint, outward requests
     * hold and an inward request can depart. Errors preserve all public
     * state. Evaluation never allocates.
     */
    pub fn tick(
        &mut self,
        request: Scalar,
        dt: Duration,
    ) -> Result<OnlineMotionState, ReactivePathError> {
        self.evaluate::<false>(request, dt).map(|(state, _)| state)
    }

    /**
     * Evaluate one tick and report whether endpoint braking began within it.
     * The optional count is the number of midpoint probes used by that search.
     * Requests already on a braking boundary report None.
     */
    #[doc(hidden)]
    pub fn tick_with_bisections(
        &mut self,
        request: Scalar,
        dt: Duration,
    ) -> Result<(OnlineMotionState, Option<u16>), ReactivePathError> {
        self.evaluate::<true>(request, dt)
    }

    /** Compile midpoint counting out of ordinary cyclic evaluation. */
    fn evaluate<const OBSERVE: bool>(
        &mut self,
        request: Scalar,
        dt: Duration,
    ) -> Result<(OnlineMotionState, Option<u16>), ReactivePathError> {
        let mut next = self.tracker;
        let work = next.advance::<OBSERVE>(request, dt)?;
        let state = next.motion.state();
        if !next.contains_position() {
            return Err(OnlineMotionError::NumericalFailure.into());
        }
        self.path
            .sample(state.position / self.length.value(), &mut self.positions)?;
        for ((axis, &position), &component) in self
            .axes
            .iter_mut()
            .zip(&self.positions)
            .zip(&self.direction)
        {
            *axis = OnlineMotionState {
                position,
                velocity: component * state.velocity,
                acceleration: component * state.acceleration,
            };
        }
        self.tracker = next;
        Ok((state, work))
    }
}

/** Validated affine direction and projected scalar limits, without runtime state. */
pub(super) struct PreparedLine {
    pub(super) length: PathLength,
    pub(super) direction: Vec<Scalar>,
    pub(super) limits: AxisKinematicLimit,
}

impl PreparedLine {
    /** Measure one line and derive its physical scalar limits. */
    pub(super) fn new(
        path: &LinearPath,
        limits: &AxisKinematicLimits,
    ) -> Result<Self, ReactivePathError> {
        if !path.axis_space().is_compatible(limits.axis_space()) {
            return Err(KinematicError::IncompatibleAxisSpace.into());
        }
        let length = path.euclidean_length()?;
        let distance = length.value();
        if distance == 0. {
            return Err(KinematicError::ZeroLength.into());
        }
        let (start, end) = path.endpoints();
        let mut direction = Vec::with_capacity(path.axis_space().dimension());
        for (i, limit) in limits.as_slice().iter().enumerate() {
            let delta = path
                .local_displacement()
                .map_or_else(|| end.as_slice()[i] - start.as_slice()[i], |local| local[i]);
            let component = delta / distance;
            if delta != 0. {
                if component == 0. || !component.is_finite() {
                    return Err(OnlineMotionError::NumericalFailure.into());
                }
                if limit.max_velocity().is_none()
                    || limit.max_acceleration().is_none()
                    || limit.max_jerk().is_none()
                {
                    return Err(OnlineMotionError::MissingLimits.into());
                }
            }
            direction.push(component);
        }
        // Project a unit of travel to obtain physical rather than normalized bounds.
        let bounds = project_linear_displacements(&direction, limits)?;
        let acceleration = bounds
            .max_acceleration()
            .map(|a| a.min(bounds.max_deceleration().unwrap_or(a)));
        let limits =
            AxisKinematicLimit::new(bounds.max_velocity(), acceleration, None, bounds.max_jerk())?;
        Ok(Self {
            length,
            direction,
            limits,
        })
    }
}
