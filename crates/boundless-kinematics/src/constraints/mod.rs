//! Mechanical constraints and their independent evaluation contract.

mod coincidence;
mod distance;
mod linear_coordinate;
mod loop_closure;

use std::sync::Arc;

use boundless_math::Scalar;

pub use coincidence::CoincidentPointConstraint;
pub use distance::FrameDistanceConstraint;
pub use linear_coordinate::LinearCoordinateConstraint;
pub use loop_closure::LoopClosurePoseConstraint;

use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::graph::SubgraphMapping;
use crate::runtime::KinematicEvaluationContext;

/**
 * Object-safe mechanical equality constraint evaluated independently from task
 * objectives. A residual of zero means the constraint is satisfied.
 */
pub trait KinematicConstraint: Send + Sync {
    /**
     * Return the residual dimension.
     */
    fn dimension(&self) -> usize;

    /**
     * Validate referenced entities against one compiled model.
     */
    fn validate(&self, _kinematics: &CompiledKinematics) -> Result<(), KinematicsError> {
        Ok(())
    }

    /**
     * Evaluate residuals into preallocated storage.
     */
    fn evaluate(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError>;

    /**
     * Remap internal entity references when the constraint is inserted into a
     * host graph. Constraints without an implementation are rejected before
     * the host is modified.
     */
    fn remap_identities(
        &self,
        _mapping: &SubgraphMapping,
    ) -> Result<Arc<dyn KinematicConstraint>, KinematicsError> {
        Err(KinematicsError::UnsupportedTopology {
            reason: "constraint does not support identity remapping".to_owned(),
        })
    }
}

/**
 * Require exact preallocated residual storage.
 */
pub(crate) fn require_output(output: &[Scalar], expected: usize) -> Result<(), KinematicsError> {
    if output.len() != expected {
        return Err(KinematicsError::DimensionMismatch {
            expected,
            actual: output.len(),
        });
    }
    Ok(())
}
