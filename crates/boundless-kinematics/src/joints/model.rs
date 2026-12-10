use boundless_math::{Scalar, Transform3};

use crate::KinematicsError;

/// Classification of one tangent coordinate for step sizing and diagnostics.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TangentKind {
    /// A length-like tangent coordinate.
    Linear,
    /// An angle-like tangent coordinate in radians.
    Angular,
}

/**
 * Object-safe mathematical behavior of one mechanical joint.
 *
 * Position coordinates describe the stored configuration and may differ in
 * dimensionality from tangent coordinates, which describe velocity-like
 * increments on the joint's configuration manifold. The variable transform
 * returned by [`JointModel::transform`] maps from the joint's output frame into
 * its neutral input frame; a graph applies the fixed joint placement before it.
 */
pub trait JointModel: Send + Sync {
    /**
     * Return the number of stored position coordinates.
     */
    fn position_dimension(&self) -> usize;

    /**
     * Return the number of tangent coordinates.
     */
    fn tangent_dimension(&self) -> usize;

    /**
     * Write the neutral configuration coordinates into `output`.
     */
    fn neutral(&self, output: &mut [Scalar]) -> Result<(), KinematicsError>;

    /**
     * Validate the dimensionality, finiteness, and manifold invariants.
     */
    fn validate(&self, configuration: &[Scalar]) -> Result<(), KinematicsError>;

    /**
     * Evaluate the variable joint transformation at a configuration.
     */
    fn transform(&self, configuration: &[Scalar]) -> Result<Transform3, KinematicsError>;

    /**
     * Integrate a tangent increment from a configuration into preallocated output.
     */
    fn integrate(
        &self,
        configuration: &[Scalar],
        increment: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError>;

    /**
     * Compute a tangent increment that integrates `from` into `to`.
     */
    fn difference(
        &self,
        from: &[Scalar],
        to: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError>;

    /**
     * Report whether per-position-coordinate box limits are meaningful.
     * Manifold-valued models override this to return `false`.
     */
    fn supports_joint_limits(&self) -> bool {
        true
    }

    /**
     * Report whether an individual position coordinate can be selected as a
     * scalar task or constraint. Manifold-valued models override this.
     */
    fn supports_scalar_coordinate_selection(&self) -> bool {
        true
    }

    /**
     * Classify one tangent coordinate. The default treats third-party
     * extensions as translation-like unless they override it.
     */
    fn tangent_kind(&self, _index: usize) -> TangentKind {
        TangentKind::Linear
    }

    /**
     * Optionally write analytical body twists for every tangent coordinate.
     * `output` has length `6 * tangent_dimension`, ordered as angular X, Y, Z
     * followed by linear X, Y, Z for each tangent coordinate. Twists are
     * expressed in the joint's output frame. Return `Ok(false)` when no
     * analytical derivative is available; numerical differentiation remains
     * available to callers.
     */
    fn tangent_derivative(
        &self,
        _configuration: &[Scalar],
        _output: &mut [Scalar],
    ) -> Result<bool, KinematicsError> {
        Ok(false)
    }
}
