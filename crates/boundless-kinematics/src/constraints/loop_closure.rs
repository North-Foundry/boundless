use std::sync::Arc;

use boundless_math::{Scalar, Transform3};

use super::{KinematicConstraint, require_output};
use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::graph::SubgraphMapping;
use crate::identity::FrameId;
use crate::runtime::KinematicEvaluationContext;

/// Six residuals constraining the relative pose of two frames to an expected transform.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoopClosurePoseConstraint {
    first: FrameId,
    second: FrameId,
    expected: Transform3,
}

impl LoopClosurePoseConstraint {
    /**
     * Store two frames and their expected relative transform from first to second.
     */
    pub const fn new(first: FrameId, second: FrameId, expected: Transform3) -> Self {
        Self {
            first,
            second,
            expected,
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

    /**
     * Return the expected relative transform.
     */
    pub const fn expected(&self) -> Transform3 {
        self.expected
    }
}

impl KinematicConstraint for LoopClosurePoseConstraint {
    /**
     * Return three translational and three rotational residuals.
     */
    fn dimension(&self) -> usize {
        6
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
     * Evaluate shortest-rotation pose residuals.
     */
    fn evaluate(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        require_output(output, 6)?;
        let actual = context.relative_transform(self.first, self.second)?;
        let translation = actual
            .translation()
            .subtract(&self.expected.translation())?;
        let rotation = self
            .expected
            .rotation()
            .inverse()
            .compose(&actual.rotation())?
            .log()?;
        output[..3].copy_from_slice(translation.as_array());
        output[3..].copy_from_slice(rotation.as_array());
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
            expected: self.expected,
        }))
    }
}
