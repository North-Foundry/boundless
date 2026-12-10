//! Joint models, coordinate dimensionality, and the generic joint contract.

mod coordinate;
mod fixed;
mod floating;
mod helical;
mod limits;
mod model;
mod planar;
mod prismatic;
mod revolute;
mod spherical;
mod universal;

pub use coordinate::JointCoordinate;
pub use fixed::FixedJoint;
pub use floating::FloatingJoint;
pub use helical::HelicalJoint;
pub use limits::JointLimits;
pub use model::{JointModel, TangentKind};
pub use planar::PlanarJoint;
pub use prismatic::PrismaticJoint;
pub use revolute::RevoluteJoint;
pub use spherical::SphericalJoint;
pub use universal::UniversalJoint;

use crate::KinematicsError;
use boundless_math::Scalar;

/**
 * Reject a configuration slice whose length differs from the model position dimension.
 */
pub(crate) fn require_length(
    configuration: &[Scalar],
    expected: usize,
) -> Result<(), KinematicsError> {
    if configuration.len() != expected {
        return Err(KinematicsError::DimensionMismatch {
            expected,
            actual: configuration.len(),
        });
    }
    if configuration
        .iter()
        .any(|coordinate| !coordinate.is_finite())
    {
        return Err(KinematicsError::InvalidConfiguration {
            reason: "coordinates must be finite".to_owned(),
        });
    }
    Ok(())
}

/**
 * Copy an equal-length configuration slice into preallocated output.
 */
pub(crate) fn copy_configuration(
    configuration: &[Scalar],
    output: &mut [Scalar],
) -> Result<(), KinematicsError> {
    if output.len() != configuration.len() {
        return Err(KinematicsError::DimensionMismatch {
            expected: configuration.len(),
            actual: output.len(),
        });
    }
    output.copy_from_slice(configuration);
    Ok(())
}
