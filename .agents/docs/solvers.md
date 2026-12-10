# Mathematical solvers

## Boundary

`boundless-math` owns dense mathematical least-squares solving. A mathematical
solver receives a rectangular matrix and right-hand side and finds `x` that
minimizes `||A*x - b||²`. It has no knowledge of machines, joints, frames,
tasks, damping, scaling, configuration integration, or joint limits.

`boundless-kinematics` owns the mechanical problem. It evaluates forward
kinematics, residuals and Jacobians, selects active tangent coordinates,
applies task and coordinate scaling, constructs the augmented damped problem,
integrates candidates, enforces joint limits, backtracks and reports kinematic
diagnostics. It depends on `boundless-math`; the dependency never runs in the
other direction.

The central extensibility rule is that a new mathematical solver implements
the public trait without modifying the kinematic solver, mechanical graph,
reference models or motion execution system.

## Problem and trait

The public contract is:

```rust
pub trait LeastSquaresSolver: Send + Sync {
    fn workspace_requirements(
        &self,
        rows: usize,
        columns: usize,
    ) -> Result<WorkspaceRequirements, MathError>;

    fn solve(
        &self,
        matrix: &DenseMatrix,
        right_hand_side: &[Scalar],
        output: &mut [Scalar],
        workspace: &mut LeastSquaresWorkspace,
    ) -> Result<LeastSquaresDiagnostics, MathError>;
}
```

`DenseMatrix` is finite, row-major and runtime-dimensional. The matrix may be
square, overdetermined, underdetermined or rank deficient. Individual
algorithms support different subsets and must report unsupported cases with
typed errors.

`WorkspaceRequirements` reports scalar and index capacities. Workspace growth
is explicit and happens during preparation, never inside a normal successful
solve. A workspace may be larger than the current request and may be reused by
multiple independent solvers. Insufficient capacity reports
`InsufficientWorkspace`.

Every implementation validates matrix, right-hand-side and output dimensions,
finite inputs, tolerance configuration, intermediate arithmetic and finite
results. Output storage is written only after a successful solve; on failure
its prior contents are preserved and must not be interpreted as a solution.
Dimension arithmetic is checked for overflow before allocation.

`LeastSquaresDiagnostics` reports a residual norm always, and optional
estimated rank, largest singular value, smallest retained singular value, rank
threshold, retained-subspace condition number, iteration count and convergence
status. Unavailable observations remain `None`; they are not fabricated.

## Implementations

### Normal equations with Cholesky

`NormalEquationsCholesky` is the algorithm historically used by the kinematic
inverse solver. It forms `H = Aᵀ A` and `g = Aᵀ b`, factors `H = L Lᵀ`, and
solves `L y = g` and `Lᵀ x = y`. It never forms an explicit inverse and adds no
implicit regularization.

Supported systems are those whose normal matrix is numerically positive
definite. A non-positive or non-finite pivot reports `NotPositiveDefinite`;
rank-deficient and many underdetermined systems therefore fail explicitly.
The numerical limitation is `condition(Aᵀ A) ≈ condition(A)²`, so this solver
is performance-oriented and less reliable for ill-conditioned systems.

### Householder QR

`HouseholderQR` uses compact Householder reflections with deterministic column
pivoting. It operates directly on `A`, never forms `Aᵀ A`, never constructs the
full orthogonal matrix `Q`, and applies each reflector to the remaining matrix
columns and the transformed right-hand side.

The rank threshold is relative to the largest original column norm. A pivot
counts toward the numerical rank when its magnitude exceeds
`rank_tolerance * scale`. The default relative tolerance is `1e-12`; it is
configurable with `with_rank_tolerance` and must lie in `[0, 1)`.

Supported shapes are full-column-rank square and overdetermined systems. Wide
systems report `UnsupportedSystemShape`. Rank-deficient systems report
`RankDeficientSystem`; no minimum-norm solution is produced. The residual norm
is taken from the transformed right-hand side below the triangular block.

### Singular value decomposition

`SvdLeastSquares` uses one-sided cyclic Jacobi orthogonalization of the working
matrix columns. For wide systems it decomposes the transpose and reconstructs
the minimum-norm solution in the original coordinate order. Singular values
are the final column norms, sorted descending, and the pseudoinverse truncates
values at

```text
threshold = max(absolute_rank_tolerance, relative_rank_tolerance * largest)
```

The defaults are an absolute tolerance of zero, a relative tolerance of
`1e-12`, and at most 100 sweeps. The internal Jacobi rotation tolerance is
`1e-15`. `with_rank_tolerances` and `with_max_sweeps` validate configuration.
Exhausting the sweep budget reports `SolverDidNotConverge` with the actual
sweep count and never publishes an incomplete solution.

This implementation supports square, overdetermined, underdetermined,
rank-deficient and numerically rank-deficient systems. It returns the
minimum-norm least-squares solution. For rank-deficient systems the reported
condition number describes the retained singular subspace; the complete matrix
has no finite condition number.

## Supported shapes

| Solver | Square | Overdetermined | Underdetermined | Rank deficient | Minimum norm |
| --- | --- | --- | --- | --- | --- |
| `NormalEquationsCholesky` | SPD only | SPD normal matrix | SPD normal matrix only | No | No |
| `HouseholderQR` | Full column rank | Full column rank | Explicit rejection | Explicit rejection | No |
| `SvdLeastSquares` | Yes | Yes | Yes | Yes | Yes |

## Allocation behavior

Construction and explicit workspace growth allocate. Repeated successful
solves with sufficient workspace do not allocate for all three implementations.
The benchmark workload `mathematics.least_squares` measures this path and
reports zero allocations per solve for the tested matrices. Kinematic solves
include additional configuration, validation and result-reporting work; those
allocations are measured separately and are not attributed to the mathematical
solver.

The `mathematics.least_squares_setup` workload measures construction separately.
At the 12 by 6 SVD shape, solver construction and workspace construction each
performed one allocation per operation, while repeated `reserve` calls on an
already prepared workspace performed none. Construction and workspace growth
are outside the ordinary solve path.

## Damped least squares

The kinematic objective is

```text
minimize ||J*delta + r||² + lambda²*||delta||²
```

with task scaling `S` and tangent scaling `D` already applied conceptually as
`J_s = S J D`, `r_s = S r`, and `delta_physical = D delta_scaled`. The solver
constructs the augmented problem

```text
A = [ J_s ]        b = [ -r_s ]
    [ lambda I ]        [  0   ]
```

and asks the mathematical implementation to minimize `||A*delta_s - b||²`.
Normal-equations Cholesky may internally form `Aᵀ A = J_sᵀ J_s + lambda² I`;
QR and SVD operate directly on `A`. Damping is applied once. The physical
increment is recovered by multiplying the scaled solution by `D`, followed by
per-coordinate step limits.

`SolverSettings::damping` is the coefficient `lambda`, not `lambda²`. The
objective contains `lambda²` through the augmented identity block.

## Kinematic selection

The default remains the historical algorithm:

```rust
use boundless_kinematics::solvers::{DampedLeastSquares, NormalEquationsCholesky};

let solver = DampedLeastSquares::new();
let _default: DampedLeastSquares<NormalEquationsCholesky> = solver;
```

Another mathematical implementation is supplied without changing kinematic
logic:

```rust
use boundless_kinematics::solvers::{DampedLeastSquares, HouseholderQR};

let solver = DampedLeastSquares::from_linear_solver(HouseholderQR::new());
```

The replacement form is also available:

```rust
use boundless_kinematics::solvers::{DampedLeastSquares, SvdLeastSquares};

let solver = DampedLeastSquares::new().with_linear_solver(SvdLeastSquares::new());
```

Runtime selection uses the object-safe adapter:

```rust
use boundless_kinematics::solvers::{
    DampedLeastSquares, LeastSquaresSolver, SvdLeastSquares,
};

let mathematical: Box<dyn LeastSquaresSolver> = Box::new(SvdLeastSquares::new());
let solver = DampedLeastSquares::from_linear_solver(mathematical);
```

The kinematic solver remains a single implementation. There are no
`CholeskyKinematics`, `HouseholderKinematics` or `SvdKinematics` variants; the
mathematical algorithm is a replaceable dependency of the same bounded damped
least-squares algorithm.

## Testing and benchmarks

Mathematical tests use identity, square, consistent and inconsistent
overdetermined, underdetermined minimum-norm, rank-deficient minimum-norm,
damped, zero, single-row, single-column, wide and ill-conditioned systems.
They verify dimensions, non-finite inputs, tolerances, workspace shortages and
reuse, output preservation on failure, rank thresholds and bounded SVD sweeps.

Kinematic tests run the reference bed-slinger and XYZC configurations plus a
synthetic six-revolute chain with every mathematical implementation. The
external-solver test implements the trait in an integration test and supplies
it to `DampedLeastSquares`, including numerical error propagation.

The benchmark catalog extends the existing infrastructure with three levels:
`mathematics.least_squares` for isolated solves, `kinematics.inverse` for the
complete inverse operation, and `kinematics.trajectory` for sequential targets
seeded by the previous solution. Accuracy notes report residual, solution
error, backward error, numerical rank, threshold, condition estimate and
sweeps where available. Allocation mode verifies the mathematical solve path.

## Numerical limitations

- Normal equations square the condition number and cannot reveal numerical
  rank through Cholesky alone.
- QR with column pivoting improves rank identification but is not a full
  rank-revealing decomposition in the sense of SVD.
- SVD truncation changes the effective problem. The threshold is a numerical
  policy, not a statement that truncated directions are exactly zero.
- A successful least-squares solve does not guarantee kinematic convergence,
  uniqueness, avoidance of singularities, or satisfaction of hard constraints.
- Benchmark timings describe the measured environment. They are not hard
  real-time guarantees and do not generalize across CPUs.
