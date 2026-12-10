use std::sync::Arc;

use boundless_math::{Scalar, Vector3};

use super::{KinematicConstraint, require_output};
use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::graph::SubgraphMapping;
use crate::identity::FrameId;
use crate::runtime::KinematicEvaluationContext;

/// Three world-coordinate residuals constraining two frame-local points to coincide.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoincidentPointConstraint {
    first: FrameId,
    first_point: Vector3,
    second: FrameId,
    second_point: Vector3,
}

impl CoincidentPointConstraint {
    /**
     * Store two frame references and finite local points.
     */
    pub const fn new(
        first: FrameId,
        first_point: Vector3,
        second: FrameId,
        second_point: Vector3,
    ) -> Self {
        Self {
            first,
            first_point,
            second,
            second_point,
        }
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
}

impl KinematicConstraint for CoincidentPointConstraint {
    /**
     * Return three translational residuals.
     */
    fn dimension(&self) -> usize {
        3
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
     * Evaluate the world-coordinate separation of both local points.
     */
    fn evaluate(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        require_output(output, 3)?;
        let first = context
            .frame_transform(self.first)?
            .transform_point(self.first_point)?;
        let second = context
            .frame_transform(self.second)?
            .transform_point(self.second_point)?;
        output.copy_from_slice(first.subtract(&second)?.as_array());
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
            first_point: self.first_point,
            second: mapping.frame(self.second)?,
            second_point: self.second_point,
        }))
    }
}
