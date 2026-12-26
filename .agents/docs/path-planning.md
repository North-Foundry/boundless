# Geometric path planning

[Working three-axis example](../../crates/boundless-standard/examples/contour.rs) ·
[Simulation](../../crates/boundless-standard/examples/contour_comparison.rs) ·
[Temporal planning](planning.md)

## Order of operations

Program a connected batch of `MotionBlock` values. Applications split batches
at opaque operations, dwells and synchronization barriers. Call
`PathPlanner::plan(&blocks, &strategy)` before `MotionPlanner::plan_geometry`.
The first stage chooses positions, the second chooses boundary speeds and
profiles with one shared law. The executor consumes the immutable result.
Calling `plan_sequence` directly always keeps the submitted geometry.

| Block mode | Point protection | Exit speed |
| --- | --- | --- |
| `ExactPath` (default) | Keep both endpoints | May continue on a compatible tangent |
| `ExactStop` | Keep both endpoints | Zero |
| `Blend { tolerance }` | May trim a shared corner with mutual consent | Subject to physical feasibility |

`protect_after()` pins a junction without requesting a stop. `stop_after()`
pins it and forces rest even after a later mode change. Only a pair of
blend-enabled blocks can invite a proposal. Core passes the smaller finite
positive tolerance. `ExactPathStrategy` declines all changes.
`CircularBlendingStrategy` uses only homogeneous Cartesian millimeter lines.
A degenerate turn, incompatible geometry or insufficient precision leaves a
diagnostic and the original corner. Normal tangent checks then govern speed.
A custom policy can additionally force a stop.

The built-in trimmer currently replaces endpoints only on linear arms; it does
not trim an incoming or outgoing curve. Trimmed lines retain the original
affine direction as an axis-ordered local displacement when endpoint
subtraction would change that direction. Their endpoint coordinates remain
the exact represented attachment points, while interior samples and
derivatives use the retained displacement. Construction rejects a retained
direction if its reconstructed endpoint disagrees beyond the documented
coordinate-rounding allowance. Ordinary lines continue to derive direction
from their endpoints. This local displacement is immutable and shared across
geometry clones; it is not a promise of exact-real arithmetic.

`GeometricPlan::programmed` retains original endpoints, feeds and modes.
`segments` exposes the effective paths and feeds. Its `sources` array maps
each movement to a zero-based block or an ordered pair of adjacent indices.
A transition takes the lower feed after conversion to a common time basis.
`diagnostics` is indexed by the incoming programmed block.
`MotionPlan::source` uses the same mapping. Correlate executor events by
the primitive IDs returned in order by `TimedMovementPrimitive::enqueue_plan`.
Exact joint samples belong to the preceding movement.

## Circular construction and tolerance

Let d and e be the incoming and outgoing unit directions. Normalize
e − (d·e)d to obtain the in-plane normal n. Compute the turn θ with atan2
of the perpendicular magnitude and dot product. For h = θ/2, trim
t = R tan h on both sides. Each corner receives at most 45% of the shorter
arm. Even two saturated allocations leave 10% of a shared segment.
Construction is linear in blocks times dimensions and uses no iterative search.

For entry E, phase φ = θu and arc length L = Rθ, evaluate

```text
q(u)   = E + R (d sin φ + n 2 sin²(φ/2))
q'(u)  = L (d cos φ + n sin φ)
q''(u) = L θ (n cos φ − d sin φ)
q'''   = −θ² q'
```

The two local sets are the trimmed finite arms meeting at the corner and
the replacing arc. Their symmetric Hausdorff distance in exact arithmetic is

```text
D = hypot(R,t) − R = R (sec h − 1) = R 2 sin²(h/2) / cos h.
```

For each point on the incoming arm at distance x from entry, the ray from
the center through it meets the first half of the arc at angle atan(x/R).
Its distance is hypot(R,x) − R, increasing to D at the corner. Conversely,
the orthogonal projection of an arc point at angle φ ≤ h lands within
the arm since R sin φ ≤ t. The distance is R(1 − cos φ) ≤ D.
Reflection handles the other half. The nearest point to the corner is the arc
midpoint, attaining D. This covers both directions without a sampling grid.
The implementation budgets coordinate roundoff before solving for the radius,
checks plane conditioning and preserves stored endpoint samples.
A second calculation uses t²/(hypot(R,t)+R), evaluated as scaled ratios.
The represented basis maps the ideal planar fillet into axis space. Its
maximum stretch is bounded by the square root of the largest absolute row
sum of the basis Gram matrix. Multiply the planar distance by that bound
and add the larger of the reconstructed corner and exit errors. This covers
both arm interiors by convexity of the norm under linear interpolation.
The check reserves half the roundoff margin for arithmetic and rejects
a result outside the reported bound. A poorly resolved configuration may fall back to exact
geometry. These are binary64 numerical safeguards, not interval arithmetic.

Tolerance controls commanded geometry only. It does not account for servo
error, machine positioning accuracy, compensation, tool shape or workpiece
accuracy. The numerical comparison allowance is separate from permission.

## Extension obligations

Implement `PathStrategy::transition` to inspect the whole original batch and
return one `CornerAction` for the supplied boundary. The kernel alone edits
the arms. It checks attachment, residual ordering, finite bounds, feed units,
and the tighter permission. Only linear arms are currently trimmable.
A replacement strategy certifies the entire local symmetric distance including
attachment error in the applicable metric. An external implementation can
violate that obligation. Core cannot verify arbitrary mathematical claims.

A sampling-only `Path` can still be timed directly. For planned curves, use
`Geometry::from_curve` with an immutable `ArcLengthPath` and supply analytical
derivatives and whole-interval bounds. Progress must equal normalized traveled
distance. A custom `PathMetric::curve_length` explicitly accepts this parameterization
or rejects it. A custom metric must agree with the strategy's distance semantics.
A chord length is insufficient. Trajectory sampling uses the same geometry.

## Physical projection

The built-in curve projector trusts the extension's whole-interval derivative
bounds after checking finiteness, nonnegativity, and agreement with endpoint
derivatives. It does not independently certify arbitrary user bounds. Curve
jerk limits are rejected when any moving curved axis has a configured finite
jerk limit; no jerk guarantee is provided by the trapezoidal law. The
projection does not search for a globally time-optimal profile. Limits use
axis coordinate units declared by `AxisSpace`, while normalized derivatives
are per unitless path progress. Binary64 arithmetic and external metric/bound
implementations limit certification. Ill-conditioned or unrepresentable
geometry is rejected or falls back to the original exact corner; no global
coordinate-scale guarantee is claimed.

For each axis take global bounds M1 and M2 on absolute first and second
geometric derivatives. For a circle the in-plane amplitude on axis i is
hypot(dᵢ,nᵢ), so multiplying by L and Lθ bounds the two derivatives.
Stationary components contribute no limit. With physical velocity cap W
and the stricter configured acceleration or braking magnitude B, enforce

```text
M1 V ≤ W,     M2 V² ≤ B/2,     M1 A ≤ B/2.
```

Here V and A bound normalized speed and both signed slopes in magnitude.
Thus |q'' u̇² + q' ü| ≤ B. Minimize across axes and apply the feed cap
divided by measured length. Affine projection retains separate acceleration
and braking limits. A smaller radius increases normal acceleration v²/R.
The backward pass propagates the resulting cap into earlier moves.
At nonzero junction speed the physical vectors q' u̇ must agree.
Tangent continuity allows a curvature jump and a change of acceleration.
Finite jerk on a moving curved axis is unsupported. Future jerk-constrained
planning must address curvature continuity and q''' u̇³ + 3q'' u̇ü + q'u⃛.

## Future dialect mapping

No textual interpreter ships here. A future interpreter should record the modal
state on each subsequent block, preserve feed and distance modes, and identify
decimal commands exactly. Map G61 to exact path, G61.1 to exact stop and G64 P
to bounded blending. Require a positive configured default for bare G64.
Reject P0, conflicting modes and unsupported Q. In contrast, the
[LinuxCNC command reference](https://www.linuxcnc.org/docs/html/gcode/g-code.html)
allows unrestricted blending and describes Q-based CAM simplification.
Its [trajectory concepts](https://linuxcnc.org/docs/html/user/user-concepts.html)
also illustrate how short segments and acceleration limit attainable feed.

## Conditioning of trimmed arms

Both interior validation and retained direction recovery choose the moving
component with the largest displacement relative to its endpoint magnitudes.
The denominator has a minimum of the smallest normal binary64 number to
account for fixed subnormal spacing. The full vector still has to pass the
attachment and deviation checks. Each retained displacement must reconstruct
its target within eight machine epsilons times the largest magnitude of that
coordinate's endpoints and displacement, with a one-subnormal-unit floor.
A stationary component must remain stationary and moving components must keep
their sign. Sampling the exact target can differ by roundoff from extrapolating
the interior affine expression. The translated regression covers 0, 1,000,
100,000 and 1,000,000 mm origins. No universal coordinate range follows from
these examples. Local resolution must be adequate for the requested trims.
