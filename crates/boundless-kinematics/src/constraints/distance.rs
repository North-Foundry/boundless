use std::sync::Arc;

use boundless_math::Scalar;

use super::{KinematicConstraint, require_output};
use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::graph::SubgraphMapping;
use crate::identity::FrameId;
use crate::runtime::KinematicEvaluationContext;

/// A residual equal to the distance between two frame origins minus an expected value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrameDistanceConstraint {
    first: FrameId,
    second: FrameId,
    expected_distance: Scalar,
}

impl FrameDistanceConstraint {
    /**
     * Store two frames and a finite nonnegative expected distance.
     */
    pub fn new(
        first: FrameId,
        second: FrameId,
        expected_distance: Scalar,
    ) -> Result<Self, KinematicsError> {
        if !expected_distance.is_finite() || expected_distance < 0.0 {
            return Err(KinematicsError::InvalidConstraint {
                reason: "expected distance must be finite and nonnegative".to_owned(),
            });
        }
        Ok(Self {
            first,
            second,
            expected_distance,
        })
    }

    /**
     * Return the first frame identity.
     */
    pub const fn first(&self) -> FrameId {
        self.first
    }

    /**
     * Return the second frame identity.
     */
    pub const fn second(&self) -> FrameId {
        self.second
    }

    /**
     * Return the expected origin distance.
     */
    pub const fn expected_distance(&self) -> Scalar {
        self.expected_distance
    }
}

impl KinematicConstraint for FrameDistanceConstraint {
    /**
     * Return one scalar residual.
     */
    fn dimension(&self) -> usize {
        1
    }

    /**
     * Require both frame references to resolve.
     */
    fn validate(&self, kinematics: &CompiledKinematics) -> Result<(), KinematicsError> {
        kinematics.frame(self.first)?;
        kinematics.frame(self.second)?;
        Ok(())
    }

    /**
     * Evaluate the origin-distance residual.
     */
    fn evaluate(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        require_output(output, 1)?;
        let relative = context.relative_transform(self.first, self.second)?;
        output[0] = relative.translation().norm()? - self.expected_distance;
        Ok(())
    }

    /**
     * Remap both frame identities.
     */
    fn remap_identities(
        &self,
        mapping: &SubgraphMapping,
    ) -> Result<Arc<dyn KinematicConstraint>, KinematicsError> {
        Ok(Arc::new(Self {
            first: mapping.frame(self.first)?,
            second: mapping.frame(self.second)?,
            expected_distance: self.expected_distance,
        }))
    }
}
