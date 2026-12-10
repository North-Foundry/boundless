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

`LeastSquaresWorkspace::split_mut(scalars, indices)` is the public checked
mutation mechanism for external implementations. It returns the requested
mutable scalar and index prefixes, rejects insufficient capacity with
`InsufficientWorkspace`, and never allocates, resizes or exposes the underlying
vector capacities. The caller owns the workspace and grows it only through
`reserve`. The external-solver integration test implements a diagonal and
single-column solver entirely outside `boundless-math`, uses both buffer kinds
for a real operation, reuses one workspace across calls, and propagates typed
failures without writing output.

Every implementation validates matrix, right-hand-side and output dimensions,
finite inputs, tolerance configuration, intermediate arithmetic and finite
results. Output storage is written only after a successful solve; on failure
its prior contents are preserved and must not be interpreted as a solution.
Dimension arithmetic is checked for overflow before allocation.

The transactional rule is verified at late failure points, not only during
input validation. Householder QR computes and validates the candidate solution
and residual norm before copying the permuted solution into the output. The
normal-equations implementation likewise computes residual diagnostics before
committing. The SVD zero-matrix branch validates `||b||` before writing its zero
solution. Regression tests use a representable solution whose residual norm
exceeds the finite `f64` range; every solver reports `NonFiniteResult` and the
sentinel output remains unchanged.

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

Solution reconstruction does not form `scale * sigma * sigma`. The
implementation divides scaled singular-vector projections by the matrix scale
and singular value through a shared mantissa-exponent primitive, so a
representable solution is not silently replaced by zero when an intermediate
squared product would overflow. The regression case `A = [[1e308], [1e308]]`,
`b = [1, 1]` returns `x ≈ 1e-308` and is checked with a relative comparison.
The wide reconstruction path uses the same policy.

Rank decisions are made in the normalized working-matrix space. The equivalent
normalized threshold is `max(absolute / scale, relative * largest_normalized)`;
the solver does not multiply every singular value back to the original scale
merely to decide rank. Reported singular values, thresholds and condition
numbers are optional observations: an unrepresentable value is `None` rather
than an invented infinity or NaN. The residual norm and solve status remain
mandatory.

Jacobi rotations accumulate scale-normalized column energies and cross
products, compare convergence with square roots rather than squared products,
and use `hypot` for the rotation angle. This preserves the bounded sweep policy
and avoids overflow in `1 + zeta * zeta`. If two columns differ by more than the
representable binary64 exponent range, the normalized working matrix can lose a
nonzero direction. When the requested rank policy would retain that direction
(both tolerances effectively zero), the solver reports `NumericalFailure`
instead of returning a silently truncated solution. With a positive relative
or absolute threshold the direction is truncated by the documented rank policy.

This implementation supports square, overdetermined, underdetermined,
rank-deficient and numerically rank-deficient systems. It returns the
minimum-norm least-squares solution. For rank-deficient systems the reported
condition number describes the retained singular subspace; the complete matrix
has no finite condition number.

The SVD is not an independent correctness reference for itself. Benchmark
fixtures include analytically constructed systems whose expected solution comes
from known singular vectors, singular values and null-space perturbations; the
older comparative SVD reference remains available for datasets without an
analytical construction.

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
include additional configuration, validation and result-reporting work; the
complete convenience solve allocates during preparation. The prepared inverse
path described in [kinematics.md](kinematics.md) performs no allocation after
preparation for the tested first-party models and mathematical solvers.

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
- Compact Householder reflectors can overflow while transforming an extreme
  finite right-hand side even when the exact solution is representable. The
  solver reports `NonFiniteResult` and preserves the output; it does not publish
  a silently incorrect solution.
- SVD truncation changes the effective problem. The threshold is a numerical
  policy, not a statement that truncated directions are exactly zero.
- SVD normalization uses one common power-of-two scale. Columns separated by
  more than the binary64 exponent range can lose a representable direction; a
  zero rank threshold then reports `NumericalFailure` rather than truncating it
  silently.
- A successful least-squares solve does not guarantee kinematic convergence,
  uniqueness, avoidance of singularities, or satisfaction of hard constraints.
- Benchmark timings describe the measured environment. They are not hard
  real-time guarantees and do not generalize across CPUs.
