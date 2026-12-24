//! Signed velocity tracking on one finite circular arc.

use super::online_motion::BoundedMotion;
use crate::{
    AxisKinematicLimit, AxisKinematicLimits, CircularArc, KinematicError, OnlineMotion,
    OnlineMotionError, OnlineMotionState, Path, PathLength, ReactivePathError,
};
use boundless_math::Scalar;
use std::time::Duration;

/**
 * Travel on an immutable arc with a signed request in millimeters per second.
 * The two ends of a full revolution are distinct scalar states. The generator
 * holds at either end until a request points back into the arc.
 *
 * ```
 * use boundless_core::{AxisKinematicLimit, AxisKinematicLimits, AxisSpace,
 *     CircularArc, ReactiveCircularPath};
 * use std::{f64::consts::TAU, time::Duration};
 * let axes = AxisSpace::builder().linear("X").linear("Y").build()?;
 * let arc = CircularArc::new(axes.position([0., 0.])?, [0, 1], 5., 0., -TAU)?;
 * let bound = AxisKinematicLimit::new(Some(10.), Some(30.), None, Some(200.))?;
 * let limits = AxisKinematicLimits::new(axes, [bound; 2])?;
 * let mut motion = ReactiveCircularPath::new(arc, &limits)?;
 * let state = motion.tick(2., Duration::from_millis(1))?;
 * assert!(state.velocity > 0. && motion.axes()[1].velocity < 0.);
 * # Ok::<(), Box<dyn std::error::Error>>(())
 * ```
 */
#[derive(Clone, Debug)]
pub struct ReactiveCircularPath {
    arc: CircularArc,
    limits: AxisKinematicLimit,
    tracker: BoundedMotion,
    axes: Vec<OnlineMotionState>,
}

impl ReactiveCircularPath {
    /**
     * Prepare the scalar envelope, initial reference and storage at rest.
     * Only the two plane axes require configured derivative limits.
     */
    pub fn new(arc: CircularArc, limits: &AxisKinematicLimits) -> Result<Self, ReactivePathError> {
        if !arc.axis_space().is_compatible(limits.axis_space()) {
            return Err(KinematicError::IncompatibleAxisSpace.into());
        }
        let limits = envelope(arc.radius(), arc.plane.map(|i| limits.as_slice()[i]))?;
        let tracker = BoundedMotion::new(OnlineMotion::new(0., limits)?, arc.length().value());
        let mut positions = vec![0.; arc.axis_space().dimension()];
        arc.sample(0., &mut positions)?;
        let axes = positions
            .into_iter()
            .map(|position| OnlineMotionState {
                position,
                velocity: 0.,
                acceleration: 0.,
            })
            .collect();
        Ok(Self {
            arc,
            limits,
            tracker,
            axes,
        })
    }

    /**
     * Return the finite scalar travel in millimeters.
     */
    pub fn length(&self) -> &PathLength {
        self.arc.length()
    }

    /**
     * Return the effective symmetric scalar velocity, acceleration and jerk caps.
     */
    pub fn limits(&self) -> AxisKinematicLimit {
        self.limits
    }

    /**
     * Read distance from the programmed start and its two signed derivatives.
     */
    pub fn state(&self) -> OnlineMotionState {
        self.tracker.motion.state()
    }

    /**
     * Return the two moving indices in the arc's ordered axis space.
     */
    pub fn plane(&self) -> [usize; 2] {
        self.arc.plane
    }

    /**
     * Borrow axis references in declaration order, including stationary axes.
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
     * Advance one positive duration. Compute the moving pair on the stack
     * before committing either reference. Errors leave the last state intact.
     */
    pub fn tick(
        &mut self,
        request: Scalar,
        dt: Duration,
    ) -> Result<OnlineMotionState, ReactivePathError> {
        let mut next = self.tracker;
        next.advance::<false>(request, dt)?;
        let state = next.motion.state();
        let progress = state.position / self.length().value();
        if !next.contains_position() {
            return Err(OnlineMotionError::NumericalFailure.into());
        }
        let frame = self.arc.frame(progress);
        let centripetal = state.velocity * (state.velocity / self.arc.radius());
        let mut pair = [state; 2];
        for (i, axis) in pair.iter_mut().enumerate() {
            axis.position = frame.position[i];
            axis.velocity = frame.tangent[i] * state.velocity;
            axis.acceleration =
                frame.tangent[i].mul_add(state.acceleration, -frame.radial[i] * centripetal);
            if !axis.position.is_finite()
                || !axis.velocity.is_finite()
                || !axis.acceleration.is_finite()
            {
                return Err(OnlineMotionError::NumericalFailure.into());
            }
        }
        for (index, axis) in self.arc.plane.into_iter().zip(pair) {
            self.axes[index] = axis;
        }
        self.tracker = next;
        Ok(state)
    }
}

/**
 * For an orthonormal tangent T and outward radius U, acceleration is
 * T a - U v²/r and jerk is T (j - v³/r²) - U 3va/r. Bound the Euclidean
 * norms by the tighter per-axis caps at every instant, including reversals.
 * Reserve at most half the acceleration for curvature, a quarter of jerk
 * for turning the tangent and half for the radial cross term. Spend the
 * actual residual norm on scalar derivatives, recovering slack at low speed.
 */
fn envelope(
    radius: Scalar,
    axes: [AxisKinematicLimit; 2],
) -> Result<AxisKinematicLimit, ReactivePathError> {
    let mut velocity = Scalar::INFINITY;
    let mut acceleration = Scalar::INFINITY;
    let mut jerk = Scalar::INFINITY;
    for axis in axes {
        let (Some(v), Some(a), Some(j)) = (
            axis.max_velocity(),
            axis.max_acceleration(),
            axis.max_jerk(),
        ) else {
            return Err(OnlineMotionError::MissingLimits.into());
        };
        velocity = velocity.min(v);
        acceleration = acceleration
            .min(a)
            .min(axis.max_deceleration().unwrap_or(a));
        jerk = jerk.min(j);
    }
    // Factor the roots to avoid forming radius squared or a large product.
    let radius_root = radius.cbrt();
    let v = velocity
        .min(acceleration.sqrt() * (radius.sqrt() * std::f64::consts::FRAC_1_SQRT_2))
        .min(jerk.cbrt() * radius_root * (radius_root * 0.25_f64.cbrt()))
        .next_down();
    let omega = (v / radius).next_up();
    let normal = (v * omega).next_up();
    let geometric = (normal * omega).next_up();
    let a = residual(acceleration, normal)?.min((jerk / omega / 6.).next_down());
    let cross = ((a * omega).next_up() * 3.).next_up();
    let j = (residual(jerk, cross)? - geometric).next_down();
    if [v, a, j]
        .iter()
        .any(|&value| !value.is_finite() || value <= 0.)
    {
        return Err(OnlineMotionError::NumericalFailure.into());
    }
    Ok(AxisKinematicLimit::new(Some(v), Some(a), None, Some(j))?)
}

/**
 * Compute a downward-rounded sqrt(budget² - used²) without squaring
 * dimensional magnitudes. Round consumption up and remaining capacity down.
 */
fn residual(budget: Scalar, used: Scalar) -> Result<Scalar, OnlineMotionError> {
    let ratio = (used / budget).next_up();
    if !(0.0..1.0).contains(&ratio) {
        return Err(OnlineMotionError::NumericalFailure);
    }
    let fraction = (-ratio).mul_add(ratio, 1.).next_down().sqrt().next_down();
    Ok((budget * fraction).next_down())
}
