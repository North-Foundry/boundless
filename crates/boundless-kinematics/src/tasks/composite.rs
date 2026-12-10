use std::sync::Arc;

use boundless_math::{DenseMatrix, Scalar};

use super::{KinematicTask, require_output};
use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::runtime::KinematicEvaluationContext;

/// Deterministically ordered concatenation of independent task mappings.
#[derive(Clone, Default)]
pub struct CompositeTask {
    components: Vec<Arc<dyn KinematicTask>>,
    scaling: Vec<Scalar>,
    tolerance: Vec<Scalar>,
}

impl CompositeTask {
    /**
     * Create an empty composite task.
     */
    pub fn new() -> Self {
        Self::default()
    }

    /**
     * Append one owned task component, preserving residual order and weights.
     */
    pub fn with_component<T: KinematicTask + 'static>(
        self,
        component: T,
    ) -> Result<Self, KinematicsError> {
        self.with_shared_component(Arc::new(component))
    }

    /**
     * Append one shared task component, preserving residual order and weights.
     */
    pub fn with_shared_component(
        mut self,
        component: Arc<dyn KinematicTask>,
    ) -> Result<Self, KinematicsError> {
        if component.dimension() == 0 {
            return Err(KinematicsError::InvalidTask {
                reason: "composite task components must have positive dimension".to_owned(),
            });
        }
        if component.residual_scaling().len() != component.dimension()
            || component.residual_tolerance().len() != component.dimension()
        {
            return Err(KinematicsError::InvalidTask {
                reason: "task scaling and tolerance must match the residual dimension".to_owned(),
            });
        }
        self.scaling.extend_from_slice(component.residual_scaling());
        self.tolerance
            .extend_from_slice(component.residual_tolerance());
        self.components.push(component);
        Ok(self)
    }

    /**
     * Borrow the ordered task components.
     */
    pub fn components(&self) -> &[Arc<dyn KinematicTask>] {
        &self.components
    }
}

impl KinematicTask for CompositeTask {
    /**
     * Return the summed residual dimension.
     */
    fn dimension(&self) -> usize {
        self.components.iter().map(|task| task.dimension()).sum()
    }

    /**
     * Validate every component against the compiled model.
     */
    fn validate(&self, kinematics: &CompiledKinematics) -> Result<(), KinematicsError> {
        if self.components.is_empty() {
            return Err(KinematicsError::InvalidTask {
                reason: "composite task requires at least one component".to_owned(),
            });
        }
        for component in &self.components {
            component.validate(kinematics)?;
        }
        Ok(())
    }

    /**
     * Evaluate every component into its deterministic residual slice.
     */
    fn evaluate(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        require_output(output, self.dimension())?;
        let mut offset = 0usize;
        for component in &self.components {
            let end = offset + component.dimension();
            component.evaluate(context, &mut output[offset..end])?;
            offset = end;
        }
        Ok(())
    }

    /**
     * Compute residuals for every component in residual order.
     */
    fn residual(&self, current: &[Scalar], output: &mut [Scalar]) -> Result<(), KinematicsError> {
        require_output(current, self.dimension())?;
        require_output(output, self.dimension())?;
        let mut offset = 0usize;
        for component in &self.components {
            let end = offset + component.dimension();
            component.residual(&current[offset..end], &mut output[offset..end])?;
            offset = end;
        }
        Ok(())
    }

    /**
     * Borrow concatenated per-component scaling.
     */
    fn residual_scaling(&self) -> &[Scalar] {
        &self.scaling
    }

    /**
     * Borrow concatenated per-component tolerances.
     */
    fn residual_tolerance(&self) -> &[Scalar] {
        &self.tolerance
    }

    /**
     * Delegate analytical Jacobian rows to every component. The composite
     * reports success only when every component provides an analytical result.
     */
    fn analytic_jacobian(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut DenseMatrix,
        row_offset: usize,
    ) -> Result<bool, KinematicsError> {
        let mut offset = row_offset;
        let mut complete = true;
        for component in &self.components {
            if !component.analytic_jacobian(context, output, offset)? {
                complete = false;
            }
            offset += component.dimension();
        }
        Ok(complete)
    }
}
