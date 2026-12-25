# Mathematics

`Scalar` is native `f64`. Points are affine positions and vectors are displacements. Both store a positive, runtime-defined number of finite components in ordered storage with checked updates. Dimension-sensitive operations reject mismatches. Vector addition, subtraction, scaling, division, dot products, norms and normalization operate independently of coordinate units. Points support displacement, translation, distance and linear interpolation.

Norms and normalization first scale by the largest magnitude. The scaled sum of squares prevents intermediate overflow and avoids rounding each subnormal square separately. The dot product accumulates in component order and can lose precision from cancellation or reject overflowing partial sums. Binary64 rounding and underflow still apply. Interpolation preserves exact endpoints and handles opposite-sign coordinates without first subtracting them. Unrepresentable zero and origin allocation sizes return an error.

Fixed-size three-dimensional types supplement the runtime-dimensional types. `Vector3` stores three finite components. `Matrix3` stores a finite row-major 3x3 matrix. `UnitQuaternion` stores validated unit components in `[w, x, y, z]` order with Hamilton multiplication and right-handed rotation semantics. `Transform3` stores rotation and translation and composes as `T_A_C = T_A_B * T_B_C`, with translation `p_A_C = p_A_B + R_A_B * p_B_C`. `DenseMatrix` stores contiguous row-major runtime dimensions. Fixed-size operations do not allocate; dense matrix use may allocate unless caller-provided workspaces are used.

Quaternion normalization rejects zero-length components. Exponential and logarithmic maps use rotation vectors in radians; the logarithm returns the shortest rotation with norm in `[0, PI]` and a deterministic axis sign at 180 degrees. `q` and `-q` compare equal under rotational equality. Dense Cholesky solves require symmetric positive-definite storage and reject indefinite matrices. LU solves reject singular square matrices. `Point::copy_from_slice` checks dimension and finiteness before replacing
any coordinates in the existing allocation.

`boundless-math` also exposes the dense least-squares contract
`LeastSquaresSolver`, reusable `LeastSquaresWorkspace` storage, and structured
`LeastSquaresDiagnostics`. The three concrete implementations are
`NormalEquationsCholesky` (the historical inverse-solver algorithm),
`HouseholderQR` with deterministic column pivoting, and `SvdLeastSquares` using
one-sided Jacobi orthogonalization. Inputs and outputs are finite `Scalar`
storage; rectangular shapes are supported according to each algorithm's
documented limits. The contract is independent of kinematics. See
[solvers.md](solvers.md) for the full numerical and workspace behavior.

Extreme-scale least-squares reconstruction uses shared scaled multiplication
and division primitives rather than intermediate squared singular-value
products. Rank decisions are made in normalized space and optional
unrepresentable diagnostics remain unavailable. These primitives are internal
to `boundless-math`; the public contract remains the solver trait and its
checked workspace.

The standard crate provides `EuclideanMetric`, which delegates displacement and norm calculation to these affine point and vector operations. Core retains the shared `euclidean_linear_length` measurement used by the planner and `TimedMovement` defaults. A coordinate-space distance that overflows stays unavailable for duration-based interpolation. Linear diagnostics subtract before dividing for nearby coordinates, and halve the endpoints and time when the raw signed displacement overflows.

Use exact equality for exact comparisons and `Tolerance::new(absolute, relative)` for approximate ones. Each pair of components may differ by at most the larger of the absolute tolerance and the relative tolerance times the larger component magnitude. Tolerances are finite and nonnegative. Non-finite scalar inputs never approximately compare equal.

Incremental axis targets add finite offsets to finite current coordinates. If
the result is not representable as a finite `Scalar`, target resolution fails;
rotary coordinates are not implicitly wrapped. Cursor boundary times use an
exact ratio of binary64 distance and speed and round upward to integer
nanoseconds. Interior interpolation and cursor positions still use binary64
arithmetic and therefore retain normal rounding limitations.

## Programmed circular arcs

Keep the starting direction separate from the signed phase so a short
sweep survives a large starting angle. Reduce the phase to the nearest
quarter turn using a fused residual. The remaining angle t has magnitude
at most π/4. Use the standard `sin_cos` and the identity
cos(t) − 1 = −sin(t)²/(1 + cos(t)) for local displacement. Near a translated
extremum this preserves a small sag even when cosine rounds to one.
Cardinal rotations permute and negate the stored initial radius, so both
signs of a full turn return exactly to the initial Cartesian coordinates.

The [reactive circle envelope](motion.md#continuous-derivative-bounds)
factors the speed roots and evaluates remaining capacity as
B sqrt(1 − (used/B)²). Round estimated consumption upwards and residual
budgets downwards, rejecting unrepresentable or exhausted budgets. Scalar
limits are sufficient in exact arithmetic. Binary64 state integration,
phase reduction and trigonometric functions remain subject to roundoff.
Spatial detail below the coordinate spacing can disappear. A distinguishable
scalar endpoint therefore remains essential even for a short arc.

The [CNC arc mapping](platform.md#finite-cnc-arcs) permutes the two plane
components by exact axis ID. This preserves the per-component bounds when
the supplied caps correspond to those physical drives in millimeters.
A scale factor or coupled Jacobian would require separate certification.
The worker uses scalar rest and distance to classify endpoints, including
the two identical Cartesian references of a full turn.

## Mixed path junctions

For distance-parametrized q, the axis derivatives are q′v,
q″v² + q′a and q‴v³ + 3q″va + q′j. Matching tangent alone leaves
an acceleration jump (q″right − q″left)v². At a tangent line-to-arc
join its magnitude would be v²/r. Reaching v = a = 0 makes velocity
and acceleration continuous for either direction at every supported
join. Jerk may change discontinuously between bounded one-sided values.
The line projection and circular envelope apply on their respective sides.
No nonzero state transfers to a different set of limits.

Distances accumulate within a line block using its checked trajectory.
Add its fixed preceding offset to each knot and to the public local
distance. Check adjacent global knots for finite, strict ordering with
at least one interior binary64 value. Local integration avoids subtracting
large offsets. Rounding can still mask tiny increments in the published
coordinate. An interior local distance that rounds onto a block boundary
is reported at the nearest representable interior distance. Decisions to
leave a block use local endpoint rest.

## Interpolation at extreme scale

Affine acceleration uses the same overflow-aware product as signed velocity
and jerk. A known zero stays zero even if direct endpoint subtraction would
overflow. Circular third derivatives scale the projected first derivative
by the negative squared turn angle. An unrepresentable optional third
derivative remains unavailable. Invalid required first or second derivatives
still fail sampling. Neither change alters feasibility checks or tolerances.

## Temporary lower travel bound

For a candidate distance b, first require a finite 0 ≤ b ≤ s. Each bounded
leg is monotone until rest. A forward leg can finish under its unchanged
upper envelope before reversing. For a retreat, the signed displacement B
of the existing zero-target transition is nonpositive. Evaluate it from
zero on a copy of the compensated velocity tracker. Require

    (s + residual) + B ≥ b

using the existing clearance calculation, subtracting nearby coordinates
before combining with B. A committed brake already has an anchor E. In
that case use E ≥ b directly. Relaxing a bound retains the proof for the
old domain. The test certifies the generator's own braking strategy.
It does not search for an alternative control law. A rejected update never
changes the anchor, compensation terms, references or previous bound.

Subsequent negative requests use b as the braking endpoint. Prefix selection
and integration retain the original tolerances and 160-probe maximum. A
committed brake continues to rest even after removal of the bound, then
unused tick time may serve another leg. The candidate must lie within the
local domain before publication. No derivative or position is clipped.

At a protected join, both derivatives vanish before the next tracker starts.
Thus a limit on an earlier run needs no stopping distance from the active
run. Resolve the containing block and line segment by ordered scalar knots,
including the block offset in comparisons. Invert the segment's published
affine fraction against its run-local endpoints. An arc uses local arc
length directly. If inverse rounding would publish below the requested
distance, test the next greater local binary64 value. Reject an unrepresentable
interior instead of substituting an endpoint. Exact knots use their prepared
local boundaries. Rebinding the current published distance retains the
corresponding local reference, since multiple local values can share a global
coordinate. Position accuracy remains limited by the spacing of the cumulative
distance, local affine arithmetic and the original geometry. A matching
rounded coordinate alone does not establish rest.

Use `at_lower_bound()` to recognize a stopped reference. This checks exact
local position, zero velocity and zero acceleration on the bound run and
block, or at the permanent start when unrestricted. A protected junction
can be stationary on another run. A repeated Cartesian point can represent
several different scalar distances. Neither is sufficient to confirm a stop.
The published distance at an accepted bound may round upward. Compare it
with the trigger when a programmed retreat requires a distinct position.

## Standard EDM radial line targets

`boundless_standard::edm` samples a public SDK unit `CircularArc` at zero
center to obtain directions before applying scale and translation.

For ordered axes (u, v), index i in [0, N) has angle phase ± 2πi/N radians.
Positive rotation goes from u towards v. Add r times the cosine and sine
to those origin coordinates and add the signed axial offset h on a separate
axis. The ideal length is hypot(r, h). The returned line uses the represented
endpoints, so translation can introduce coordinate-scale rounding error.

Compute one phase direction and rotate it independently for each index with
the arc quarter-turn reduction. This avoids cumulative drift and adding a
small step to a huge phase. Clockwise order uses N − i for nonzero indices
to preserve the exact same represented set. No full-turn sample is emitted.
Counts above 2^53 exceed consecutive binary64 integer precision. Fallible
reservations check output and duplicate-detection storage before generation.

Reject lost nonzero axial travel and lost planar components above eight
machine epsilons in the unit direction, allowing rotation noise at cardinal
directions. Check endpoint finiteness, Euclidean length and nonzero normalized
components for moving axes. Compare all represented plane pairs with signed
zeros identified. Any collision rejects the entire set. No axis limits,
machine reachability or traversal timing are inferred from geometry.
