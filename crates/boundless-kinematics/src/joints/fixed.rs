use boundless_math::{Scalar, Transform3};

use super::{JointModel, copy_configuration, require_length};
use crate::KinematicsError;

/// A rigid connection with no configuration coordinates.
#[derive(Clone, Copy, Debug, Default)]
pub struct FixedJoint;

impl JointModel for FixedJoint {
    /**
     * A fixed joint has no position coordinates.
     */
    fn position_dimension(&self) -> usize {
        0
    }

    /**
     * A fixed joint has no tangent coordinates.
     */
    fn tangent_dimension(&self) -> usize {
        0
    }

    /**
     * The neutral configuration is the empty slice.
     */
    fn neutral(&self, output: &mut [Scalar]) -> Result<(), KinematicsError> {
        if output.is_empty() {
            Ok(())
        } else {
            Err(KinematicsError::DimensionMismatch {
                expected: 0,
                actual: output.len(),
            })
        }
    }

    /**
     * Accept only an empty, trivially finite configuration.
     */
    fn validate(&self, configuration: &[Scalar]) -> Result<(), KinematicsError> {
        require_length(configuration, 0)
    }

    /**
     * A fixed joint contributes the identity variable transform.
     */
    fn transform(&self, configuration: &[Scalar]) -> Result<Transform3, KinematicsError> {
        self.validate(configuration)?;
        Ok(Transform3::identity())
    }

    /**
     * Integrate an empty increment into an empty configuration.
     */
    fn integrate(
        &self,
        configuration: &[Scalar],
        increment: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.validate(configuration)?;
        require_length(increment, 0)?;
        copy_configuration(configuration, output)
    }

    /**
     * The difference between empty configurations is empty.
     */
    fn difference(
        &self,
        from: &[Scalar],
        to: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.validate(from)?;
        self.validate(to)?;
        copy_configuration(from, output)
    }

    /**
     * Fixed joints support analytical zero derivatives trivially.
     */
    fn tangent_derivative(
        &self,
        _configuration: &[Scalar],
        _output: &mut [Scalar],
    ) -> Result<bool, KinematicsError> {
        Ok(true)
    }
}
