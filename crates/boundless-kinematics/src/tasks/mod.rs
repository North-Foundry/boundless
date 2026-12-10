//! Kinematic task mappings, residuals, scaling, and optional analytical Jacobians.

mod composite;
mod joint_coordinate;
mod orientation;
mod pose;
mod position;
mod weights;

use boundless_math::{DenseMatrix, Scalar};

pub use composite::CompositeTask;
pub use joint_coordinate::JointCoordinateTask;
pub use orientation::{OrientationTask, RelativeOrientationTask};
pub use pose::{PoseTask, RelativePoseTask};
pub use position::{PositionTask, RelativePositionTask};
pub(crate) use weights::TaskWeights;

use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::runtime::KinematicEvaluationContext;

/**
 * Object-safe kinematic objective mapping an evaluated configuration into task
 * coordinates and then into residuals against its stored target.
 */
pub trait KinematicTask: Send + Sync {
    /**
     * Return the residual dimension.
     */
    fn dimension(&self) -> usize;

    /**
     * Validate frame or joint references against one compiled model.
     */
    fn validate(&self, kinematics: &CompiledKinematics) -> Result<(), KinematicsError>;

    /**
     * Evaluate the current task coordinates into preallocated storage.
     */
    fn evaluate(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError>;

    /**
     * Convert current task coordinates into residuals against the stored target.
     */
    fn residual(&self, current: &[Scalar], output: &mut [Scalar]) -> Result<(), KinematicsError>;

    /**
     * Multiplicative residual scaling used by the solver objective.
     */
    fn residual_scaling(&self) -> &[Scalar];

    /**
     * Absolute per-component convergence tolerances in task units.
     */
    fn residual_tolerance(&self) -> &[Scalar];

    /**
     * Optionally fill the derivative of the residual with respect to every
     * global tangent coordinate. `output` has one row per residual and
     * `kinematics.tangent_dimension()` columns; components of a composite task
     * start at `row_offset`. Return `Ok(false)` when no analytical derivative is
     * available so callers use numerical differentiation.
     */
    fn analytic_jacobian(
        &self,
        _context: &KinematicEvaluationContext<'_>,
        _output: &mut DenseMatrix,
        _row_offset: usize,
    ) -> Result<bool, KinematicsError> {
        Ok(false)
    }
}

/**
 * Require output storage of the task dimension.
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

/**
 * Evaluate a position task relative to the world or an attached frame.
 */
pub(crate) fn evaluate_position(
    context: &KinematicEvaluationContext<'_>,
    reference: crate::runtime::FrameReference,
    target_frame: crate::identity::FrameId,
    output: &mut [Scalar],
) -> Result<(), KinematicsError> {
    require_output(output, 3)?;
    let transform = context.relative_to(reference, target_frame)?;
    output.copy_from_slice(transform.translation().as_array());
    Ok(())
}

/**
 * Evaluate a position residual from an independently stored target.
 */
pub(crate) fn position_residual(
    current: &[Scalar],
    target: boundless_math::Vector3,
    output: &mut [Scalar],
) -> Result<(), KinematicsError> {
    require_output(current, 3)?;
    require_output(output, 3)?;
    for ((value, current), target) in output.iter_mut().zip(current).zip(target.as_array()) {
        *value = current - target;
        if !value.is_finite() {
            return Err(KinematicsError::NumericalFailure {
                reason: "position residual overflowed".to_owned(),
            });
        }
    }
    Ok(())
}

/**
 * Evaluate the shortest rotational residual `log(inverse(target) * current)`.
 */
pub(crate) fn orientation_residual(
    current_rotation: boundless_math::UnitQuaternion,
    target_rotation: boundless_math::UnitQuaternion,
    output: &mut [Scalar],
) -> Result<(), KinematicsError> {
    require_output(output, 3)?;
    let residual = target_rotation
        .inverse()
        .compose(&current_rotation)?
        .log()?;
    output.copy_from_slice(residual.as_array());
    Ok(())
}
