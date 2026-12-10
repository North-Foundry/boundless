use std::sync::Arc;

use boundless_math::Scalar;

use super::{KinematicConstraint, require_output};
use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::graph::SubgraphMapping;
use crate::joints::JointCoordinate;
use crate::runtime::KinematicEvaluationContext;

/// A linear scalar constraint `sum(coefficient * q) + constant = 0`.
#[derive(Clone, Debug, PartialEq)]
pub struct LinearCoordinateConstraint {
    terms: Vec<(JointCoordinate, Scalar)>,
    constant: Scalar,
}

impl LinearCoordinateConstraint {
    /**
     * Store finite coefficients and a finite constant.
     */
    pub fn new(
        terms: impl Into<Vec<(JointCoordinate, Scalar)>>,
        constant: Scalar,
    ) -> Result<Self, KinematicsError> {
        let terms = terms.into();
        if terms.is_empty() {
            return Err(KinematicsError::InvalidConstraint {
                reason: "linear coordinate constraint requires at least one term".to_owned(),
            });
        }
        if !constant.is_finite()
            || terms
                .iter()
                .any(|(_, coefficient)| !coefficient.is_finite())
        {
            return Err(KinematicsError::InvalidConstraint {
                reason: "linear coordinate constraint values must be finite".to_owned(),
            });
        }
        Ok(Self { terms, constant })
    }

    /**
     * Borrow the selected coordinate terms.
     */
    pub fn terms(&self) -> &[(JointCoordinate, Scalar)] {
        &self.terms
    }

    /**
     * Return the additive constant.
     */
    pub const fn constant(&self) -> Scalar {
        self.constant
    }
}

impl KinematicConstraint for LinearCoordinateConstraint {
    /**
     * Return one scalar residual.
     */
    fn dimension(&self) -> usize {
        1
    }

    /**
     * Require valid, independently selectable scalar joint coordinates.
     */
    fn validate(&self, kinematics: &CompiledKinematics) -> Result<(), KinematicsError> {
        for (coordinate, _) in &self.terms {
            let joint = kinematics.joint(coordinate.joint())?;
            if coordinate.index() >= joint.model().position_dimension() {
                return Err(KinematicsError::InvalidConstraint {
                    reason: "constraint coordinate index exceeds the joint dimension".to_owned(),
                });
            }
            if !joint.model().supports_scalar_coordinate_selection() {
                return Err(KinematicsError::InvalidConstraint {
                    reason: "constraint selects an unsupported manifold coordinate".to_owned(),
                });
            }
        }
        Ok(())
    }

    /**
     * Evaluate the linear residual.
     */
    fn evaluate(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        require_output(output, 1)?;
        let mut residual = self.constant;
        for (coordinate, coefficient) in &self.terms {
            residual = coefficient.mul_add(
                context.joint_coordinate(coordinate.joint(), coordinate.index())?,
                residual,
            );
        }
        if !residual.is_finite() {
            return Err(KinematicsError::NumericalFailure {
                reason: "linear constraint residual overflowed".to_owned(),
            });
        }
        output[0] = residual;
        Ok(())
    }

    /**
     * Remap selected joint identities.
     */
    fn remap_identities(
        &self,
        mapping: &SubgraphMapping,
    ) -> Result<Arc<dyn KinematicConstraint>, KinematicsError> {
        let terms = self
            .terms
            .iter()
            .map(|(coordinate, coefficient)| {
                Ok((
                    JointCoordinate::new(mapping.joint(coordinate.joint())?, coordinate.index()),
                    *coefficient,
                ))
            })
            .collect::<Result<Vec<_>, KinematicsError>>()?;
        Ok(Arc::new(Self {
            terms,
            constant: self.constant,
        }))
    }
}
