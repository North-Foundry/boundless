use boundless_math::Scalar;

use super::{KinematicTask, TaskWeights, require_output};
use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::joints::JointCoordinate;
use crate::runtime::KinematicEvaluationContext;

/// One unwrapped scalar joint-coordinate residual `q_selected - target`.
#[derive(Clone, Debug, PartialEq)]
pub struct JointCoordinateTask {
    coordinate: JointCoordinate,
    target: Scalar,
    weights: TaskWeights,
}

impl JointCoordinateTask {
    /**
     * Target one finite scalar joint coordinate without angular wrapping.
     */
    pub fn new(coordinate: JointCoordinate, target: Scalar) -> Result<Self, KinematicsError> {
        if !target.is_finite() {
            return Err(KinematicsError::InvalidTask {
                reason: "joint-coordinate target must be finite".to_owned(),
            });
        }
        Ok(Self {
            coordinate,
            target,
            weights: TaskWeights::uniform(1, 1e-8),
        })
    }

    /**
     * Replace the scalar residual scale.
     */
    pub fn with_scaling(mut self, scaling: Vec<Scalar>) -> Result<Self, KinematicsError> {
        self.weights = self.weights.with_scaling(scaling)?;
        Ok(self)
    }

    /**
     * Replace the scalar absolute tolerance.
     */
    pub fn with_tolerance(mut self, tolerance: Vec<Scalar>) -> Result<Self, KinematicsError> {
        self.weights = self.weights.with_tolerance(tolerance)?;
        Ok(self)
    }

    /**
     * Return the selected joint coordinate.
     */
    pub const fn coordinate(&self) -> JointCoordinate {
        self.coordinate
    }

    /**
     * Return the stored target coordinate.
     */
    pub const fn target(&self) -> Scalar {
        self.target
    }
}

impl KinematicTask for JointCoordinateTask {
    /**
     * Return one residual.
     */
    fn dimension(&self) -> usize {
        1
    }

    /**
     * Require a valid, independently selectable scalar joint coordinate.
     */
    fn validate(&self, kinematics: &CompiledKinematics) -> Result<(), KinematicsError> {
        let joint = kinematics.joint(self.coordinate.joint())?;
        if self.coordinate.index() >= joint.model().position_dimension() {
            return Err(KinematicsError::InvalidTask {
                reason: "joint-coordinate index exceeds the model position dimension".to_owned(),
            });
        }
        if !joint.model().supports_scalar_coordinate_selection() {
            return Err(KinematicsError::InvalidTask {
                reason: "joint model does not support scalar coordinate tasks".to_owned(),
            });
        }
        Ok(())
    }

    /**
     * Evaluate the selected joint coordinate.
     */
    fn evaluate(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        require_output(output, 1)?;
        output[0] = context.joint_coordinate(self.coordinate.joint(), self.coordinate.index())?;
        Ok(())
    }

    /**
     * Subtract the stored target without wrapping the coordinate.
     */
    fn residual(&self, current: &[Scalar], output: &mut [Scalar]) -> Result<(), KinematicsError> {
        require_output(current, 1)?;
        require_output(output, 1)?;
        output[0] = current[0] - self.target;
        if !output[0].is_finite() {
            return Err(KinematicsError::NumericalFailure {
                reason: "joint-coordinate residual overflowed".to_owned(),
            });
        }
        Ok(())
    }

    /**
     * Borrow the scalar scaling factor.
     */
    fn residual_scaling(&self) -> &[Scalar] {
        self.weights.scaling()
    }

    /**
     * Borrow the scalar absolute tolerance.
     */
    fn residual_tolerance(&self) -> &[Scalar] {
        self.weights.tolerance()
    }
}
