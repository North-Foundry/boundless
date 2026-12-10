use crate::{DenseMatrix, MathError, Scalar};

/// Scalar and index capacities required by one least-squares implementation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WorkspaceRequirements {
    scalars: usize,
    indices: usize,
}

impl WorkspaceRequirements {
    /**
     * Describe a workspace with the requested scalar and index capacities.
     */
    pub const fn new(scalars: usize, indices: usize) -> Self {
        Self { scalars, indices }
    }

    /**
     * Return the required scalar capacity.
     */
    pub const fn scalars(self) -> usize {
        self.scalars
    }

    /**
     * Return the required index capacity.
     */
    pub const fn indices(self) -> usize {
        self.indices
    }
}

/// Reusable mutable storage for repeated least-squares solves.
///
/// Solvers interpret the scalar and index buffers according to their own
/// documented layout. A workspace may be reused for smaller problems and by
/// multiple independent solver instances, but it must not be shared mutably
/// between concurrent solves. The caller owns the workspace: capacity only
/// changes through [`LeastSquaresWorkspace::reserve`], and solvers receive
/// checked prefixes without access to the underlying vector capacities.
#[derive(Clone, Debug, Default)]
pub struct LeastSquaresWorkspace {
    scalars: Vec<Scalar>,
    indices: Vec<usize>,
}

impl LeastSquaresWorkspace {
    /**
     * Allocate zero-initialized storage for one solver's requirements.
     */
    pub fn new(requirements: WorkspaceRequirements) -> Result<Self, MathError> {
        let mut workspace = Self::default();
        workspace.reserve(requirements)?;
        Ok(workspace)
    }

    /**
     * Grow the workspace to at least the requested capacities.
     *
     * Existing storage is retained and never shrunk. Allocation occurs only
     * when a capacity increases; the normal solve path performs no allocation.
     */
    pub fn reserve(&mut self, requirements: WorkspaceRequirements) -> Result<(), MathError> {
        if self.scalars.len() < requirements.scalars {
            self.scalars
                .try_reserve_exact(requirements.scalars - self.scalars.len())
                .map_err(|_| MathError::AllocationFailed {
                    dimension: requirements.scalars,
                })?;
            self.scalars.resize(requirements.scalars, 0.0);
        }
        if self.indices.len() < requirements.indices {
            self.indices
                .try_reserve_exact(requirements.indices - self.indices.len())
                .map_err(|_| MathError::AllocationFailed {
                    dimension: requirements.indices,
                })?;
            self.indices.resize(requirements.indices, 0);
        }
        Ok(())
    }

    /**
     * Return the currently available capacities.
     */
    pub fn requirements(&self) -> WorkspaceRequirements {
        WorkspaceRequirements::new(self.scalars.len(), self.indices.len())
    }

    /**
     * Borrow every scalar slot, including unused capacity.
     */
    pub fn scalars(&self) -> &[Scalar] {
        &self.scalars
    }

    /**
     * Borrow every index slot, including unused capacity.
     */
    pub fn indices(&self) -> &[usize] {
        &self.indices
    }

    /**
     * Split the workspace into the requested mutable scalar and index
     * prefixes.
     *
     * This is the public mutation mechanism for external solver
     * implementations. The requested prefixes must fit the prepared capacity;
     * insufficient capacity reports [`MathError::InsufficientWorkspace`]
     * without allocating or resizing. The returned slices borrow disjoint
     * storage for the duration of the borrow, and unused capacity is not
     * exposed mutably, so implementations cannot change the workspace
     * capacities or deallocate storage.
     */
    pub fn split_mut(
        &mut self,
        scalars: usize,
        indices: usize,
    ) -> Result<(&mut [Scalar], &mut [usize]), MathError> {
        if self.scalars.len() < scalars || self.indices.len() < indices {
            return Err(MathError::InsufficientWorkspace {
                required_scalars: scalars,
                required_indices: indices,
                available_scalars: self.scalars.len(),
                available_indices: self.indices.len(),
            });
        }
        Ok((&mut self.scalars[..scalars], &mut self.indices[..indices]))
    }
}

/// Structured numerical observations from one successful solve.
///
/// Unavailable observations remain `None`; they are never fabricated. For a
/// numerically rank-deficient system the reported condition number describes
/// the retained singular subspace rather than the complete matrix.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LeastSquaresDiagnostics {
    /// Euclidean norm of the final residual `||A*x - b||`.
    pub residual_norm: Scalar,
    /// Numerical rank when the algorithm estimates one.
    pub estimated_rank: Option<usize>,
    /// Largest singular value when the algorithm computes one.
    pub largest_singular_value: Option<Scalar>,
    /// Smallest retained singular value, when meaningful.
    pub smallest_retained_singular_value: Option<Scalar>,
    /// Applied numerical rank threshold.
    pub rank_threshold: Option<Scalar>,
    /// Condition number of the retained numerical subspace.
    pub condition_number: Option<Scalar>,
    /// Iteration or sweep count when the algorithm is iterative.
    pub iterations: Option<usize>,
    /// Whether the algorithm reached its internal convergence criterion.
    pub converged: bool,
}

impl LeastSquaresDiagnostics {
    /**
     * Construct direct-solver diagnostics with only a residual norm available.
     */
    pub const fn new(residual_norm: Scalar) -> Self {
        Self {
            residual_norm,
            estimated_rank: None,
            largest_singular_value: None,
            smallest_retained_singular_value: None,
            rank_threshold: None,
            condition_number: None,
            iterations: None,
            converged: true,
        }
    }
}

/// Externally implementable dense least-squares solver.
///
/// Implementations solve `minimize ||A*x - b||²` for a rectangular matrix.
/// Individual algorithms may reject unsupported shapes or rank-deficient
/// systems with explicit [`MathError`] values. On failure the output buffer is
/// left untouched and must not be interpreted as a solution.
pub trait LeastSquaresSolver: Send + Sync {
    /**
     * Report the scalar and index capacities needed for one solve.
     */
    fn workspace_requirements(
        &self,
        rows: usize,
        columns: usize,
    ) -> Result<WorkspaceRequirements, MathError>;

    /**
     * Solve one dense least-squares problem into caller-provided storage.
     *
     * The solve path performs no allocation after `workspace` has been grown to
     * the reported requirements. Repeated successful solves reuse the same
     * immutable solver instance and mutable workspace.
     */
    fn solve(
        &self,
        matrix: &DenseMatrix,
        right_hand_side: &[Scalar],
        output: &mut [Scalar],
        workspace: &mut LeastSquaresWorkspace,
    ) -> Result<LeastSquaresDiagnostics, MathError>;
}

impl<T: LeastSquaresSolver + ?Sized> LeastSquaresSolver for &T {
    /**
     * Delegate through a shared reference.
     */
    fn workspace_requirements(
        &self,
        rows: usize,
        columns: usize,
    ) -> Result<WorkspaceRequirements, MathError> {
        (**self).workspace_requirements(rows, columns)
    }

    /**
     * Delegate one solve through a shared reference.
     */
    fn solve(
        &self,
        matrix: &DenseMatrix,
        right_hand_side: &[Scalar],
        output: &mut [Scalar],
        workspace: &mut LeastSquaresWorkspace,
    ) -> Result<LeastSquaresDiagnostics, MathError> {
        (**self).solve(matrix, right_hand_side, output, workspace)
    }
}

impl LeastSquaresSolver for Box<dyn LeastSquaresSolver> {
    /**
     * Delegate requirements through a trait object.
     */
    fn workspace_requirements(
        &self,
        rows: usize,
        columns: usize,
    ) -> Result<WorkspaceRequirements, MathError> {
        (**self).workspace_requirements(rows, columns)
    }

    /**
     * Delegate one solve through a trait object.
     */
    fn solve(
        &self,
        matrix: &DenseMatrix,
        right_hand_side: &[Scalar],
        output: &mut [Scalar],
        workspace: &mut LeastSquaresWorkspace,
    ) -> Result<LeastSquaresDiagnostics, MathError> {
        (**self).solve(matrix, right_hand_side, output, workspace)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Verify that a workspace grows without shrinking and rejects shortages.
     */
    #[test]
    fn workspace_grows_and_reports_shortages() {
        let mut workspace =
            LeastSquaresWorkspace::new(WorkspaceRequirements::new(8, 2)).expect("workspace");
        assert_eq!(workspace.requirements(), WorkspaceRequirements::new(8, 2));
        workspace
            .reserve(WorkspaceRequirements::new(4, 1))
            .expect("smaller request");
        assert_eq!(workspace.requirements(), WorkspaceRequirements::new(8, 2));
        workspace
            .reserve(WorkspaceRequirements::new(16, 4))
            .expect("larger request");
        assert_eq!(workspace.requirements(), WorkspaceRequirements::new(16, 4));
        assert!(matches!(
            workspace.split_mut(17, 0),
            Err(MathError::InsufficientWorkspace { .. })
        ));
        assert!(matches!(
            workspace.split_mut(0, 5),
            Err(MathError::InsufficientWorkspace { .. })
        ));
    }

    /**
     * Verify that direct diagnostics report only the residual norm.
     */
    #[test]
    fn direct_diagnostics_leave_unavailable_fields_empty() {
        let diagnostics = LeastSquaresDiagnostics::new(2.5);
        assert_eq!(diagnostics.residual_norm, 2.5);
        assert!(diagnostics.estimated_rank.is_none());
        assert!(diagnostics.converged);
    }
}
