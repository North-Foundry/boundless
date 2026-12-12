use boundless_math::Scalar;

/// A physical path boundary state in path units per second and path units per
/// second squared.
///
/// The current `MotionLaw` contract supports velocity only. Any specified
/// acceleration, including zero, is rejected instead of being inferred or
/// silently ignored.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotionBoundary {
    /// Required nonnegative physical path velocity.
    pub velocity: Scalar,
    /// Optional required physical tangential acceleration.
    pub acceleration: Option<Scalar>,
}

impl MotionBoundary {
    /**
     * Create a velocity-only boundary with unspecified acceleration.
     */
    pub const fn velocity(velocity: Scalar) -> Self {
        Self {
            velocity,
            acceleration: None,
        }
    }
}
