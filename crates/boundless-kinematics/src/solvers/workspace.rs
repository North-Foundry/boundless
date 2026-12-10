use boundless_math::{DenseMatrix, LeastSquaresSolver, LeastSquaresWorkspace, Scalar};

use super::KinematicProblem;
use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::jacobian::JacobianWorkspace;
use crate::runtime::{KinematicConfiguration, KinematicRuntime};

/// Preallocated inverse-solver storage for one compiled model. Preparation may
/// resize buffers; accepted iterations reuse them without allocation.
pub struct SolverWorkspace {
    pub(crate) kinematics: CompiledKinematics,
    pub(crate) current: KinematicConfiguration,
    pub(crate) candidate: KinematicConfiguration,
    pub(crate) current_runtime: KinematicRuntime,
    pub(crate) candidate_runtime: KinematicRuntime,
    pub(crate) task: Vec<Scalar>,
    pub(crate) residual: Vec<Scalar>,
    pub(crate) candidate_task: Vec<Scalar>,
    pub(crate) candidate_residual: Vec<Scalar>,
    pub(crate) scaled_residual: Vec<Scalar>,
    pub(crate) jacobian: DenseMatrix,
    pub(crate) scaled_jacobian: DenseMatrix,
    pub(crate) full_jacobian: DenseMatrix,
    pub(crate) linear_matrix: DenseMatrix,
    pub(crate) linear_rhs: Vec<Scalar>,
    pub(crate) linear_workspace: LeastSquaresWorkspace,
    pub(crate) delta: Vec<Scalar>,
    pub(crate) step: Vec<Scalar>,
    pub(crate) constraint_residual: Vec<Scalar>,
    pub(crate) jacobian_workspace: JacobianWorkspace,
    pub(crate) residual_dimension: usize,
    pub(crate) active_dimension: usize,
}

impl SolverWorkspace {
    /**
     * Allocate empty solver storage for one compiled model.
     */
    pub fn new(kinematics: CompiledKinematics) -> Result<Self, KinematicsError> {
        let neutral = kinematics.neutral_configuration()?;
        let placeholder = DenseMatrix::identity(1)?;
        let jacobian_workspace = JacobianWorkspace::new(kinematics.clone(), 0)?;
        Ok(Self {
            current: neutral.clone(),
            candidate: neutral,
            current_runtime: kinematics.create_runtime()?,
            candidate_runtime: kinematics.create_runtime()?,
            task: Vec::new(),
            residual: Vec::new(),
            candidate_task: Vec::new(),
            candidate_residual: Vec::new(),
            scaled_residual: Vec::new(),
            jacobian: placeholder.clone(),
            scaled_jacobian: placeholder.clone(),
            full_jacobian: placeholder.clone(),
            linear_matrix: placeholder,
            linear_rhs: Vec::new(),
            linear_workspace: LeastSquaresWorkspace::default(),
            delta: Vec::new(),
            step: vec![0.0; kinematics.tangent_dimension()],
            constraint_residual: Vec::new(),
            jacobian_workspace,
            residual_dimension: 0,
            active_dimension: 0,
            kinematics,
        })
    }

    /**
     * Bind the workspace to a problem's seed and dimensions. Allocation occurs
     * only when a dimension differs from the prepared storage.
     */
    pub fn prepare(&mut self, problem: &KinematicProblem) -> Result<(), KinematicsError> {
        let expected = self.kinematics.model_identity();
        let actual = problem.kinematics().model_identity();
        if expected != actual {
            return Err(KinematicsError::InvalidModelIdentity { expected, actual });
        }
        problem.validate()?;
        let residual_dimension = problem.task().dimension();
        let active_dimension = problem.active_tangent_indices().len();
        let tangent_dimension = self.kinematics.tangent_dimension();
        if self.residual_dimension != residual_dimension {
            self.task.resize(residual_dimension, 0.0);
            self.residual.resize(residual_dimension, 0.0);
            self.candidate_task.resize(residual_dimension, 0.0);
            self.candidate_residual.resize(residual_dimension, 0.0);
            self.scaled_residual.resize(residual_dimension, 0.0);
            self.jacobian_workspace =
                JacobianWorkspace::new(self.kinematics.clone(), residual_dimension)?;
        }
        if self.residual_dimension != residual_dimension
            || self.active_dimension != active_dimension
            || self.jacobian.rows() != residual_dimension
            || self.jacobian.columns() != active_dimension
        {
            self.jacobian = DenseMatrix::zeros(residual_dimension, active_dimension)?;
            self.scaled_jacobian = DenseMatrix::zeros(residual_dimension, active_dimension)?;
        }
        if self.full_jacobian.rows() != residual_dimension
            || self.full_jacobian.columns() != tangent_dimension
        {
            self.full_jacobian = DenseMatrix::zeros(residual_dimension, tangent_dimension)?;
        }
        self.delta.resize(active_dimension, 0.0);
        self.step.resize(tangent_dimension, 0.0);
        self.constraint_residual
            .resize(self.kinematics.constraint_dimension(), 0.0);
        self.current.clone_from(problem.seed());
        self.candidate.prepare_evaluation_copy(&self.current)?;
        self.residual_dimension = residual_dimension;
        self.active_dimension = active_dimension;
        Ok(())
    }

    /**
     * Bind the reusable mathematical workspace to one linear solver and the
     * prepared augmented problem dimensions. Preparation may grow storage;
     * accepted solve iterations do not allocate.
     */
    pub(crate) fn prepare_least_squares<S: LeastSquaresSolver + ?Sized>(
        &mut self,
        solver: &S,
    ) -> Result<(), KinematicsError> {
        let rows = self
            .residual_dimension
            .checked_add(self.active_dimension)
            .ok_or_else(|| KinematicsError::InvalidSolverConfiguration {
                reason: "augmented least-squares dimensions overflowed".to_owned(),
            })?;
        let columns = self.active_dimension;
        let requirements = solver.workspace_requirements(rows, columns)?;
        if self.linear_matrix.rows() != rows || self.linear_matrix.columns() != columns {
            self.linear_matrix = DenseMatrix::zeros(rows, columns)?;
        }
        self.linear_rhs.resize(rows, 0.0);
        self.linear_workspace.reserve(requirements)?;
        Ok(())
    }
}
