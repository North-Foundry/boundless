# Finite motion planning

[Continuous motion](../../crates/boundless-standard/examples/continuous_motion.rs)
is a complete application using the SDK and standard implementations.
[Sequence planning](../../crates/boundless-standard/examples/sequence_planning.rs)
compares both strategies at movement midpoints and block boundaries.

## Geometry and synchronization

A `Trajectory` describes connected geometry. A `MotionBlock` pairs owned
`Geometry` with a feed and local permissions. `MotionBlock::from_path`
continues to adapt borrowed affine paths. Use `Geometry::from_curve` for
a certified arc-length path. See [geometric planning](path-planning.md)
for replacement policies, source mapping and nonlinear projection.

`MotionPlanner::plan_sequence` takes a nonempty slice, one axis configuration,
one `MotionLaw` and one `LookAheadStrategy`. Both traits support dynamic
dispatch. The planner checks exact endpoint connectivity and compatible
ordered spaces, measures once with its configured metric, and checks each
feed unit and the common distance unit. Zero lengths are errors. A custom
metric may define physical travel for mixed linear and rotary coordinates.
The default Euclidean metric rejects mixed units.

On a line each moving axis follows `q = start + delta * u`. The same profile determines
every coordinate, including negative travel. The existing
[normalized projection](motion.md) independently minimizes each derivative
bound over moving axes. A stationary axis contributes no limit. All axes share the single motion law supplied to the planner.

For measured length L and physical boundary speed v, the normalized speed
is v/L. Axis velocity is delta times this derivative. At each joint the
planner compares both vectors of signed delta/L component by component,
allowing two binary64 epsilons relative to the larger magnitude for rounded
division and length measurement. Stationary components must agree exactly.
Subnormal direction components on moving axes force a stop.
Reversals, corners, changes of metric scale and unrepresentable directions
force a stop. A block can also require a stop with `stop_after`. At curve junctions the signed one-sided q′/L components have a relative
budget of 16 epsilons for basis construction, endpoint translation and scaling.
After time quantization, a second check compares the actual physical axis
velocity products within 64 epsilons, covering both endpoint conversions,
the tangent comparison and final products. Neither check has an absolute floor.

## Selection and validation

The planner forms N+1 physical caps in common path units per second.
Interior caps use both adjacent feeds and projected speed limits.
`plan_sequence` fixes both batch ends at rest. The explicit
`plan_sequence_with_boundaries` variant accepts finite nonnegative physical
path velocities and returns a `MotionFragment`; an explicit zero
acceleration requires the law's zero-acceleration guarantee. Nonzero
requests remain unsupported. `MotionFragment` can be sampled and inspected but exposes no
timed movements for execution. `into_closed` succeeds only when both endpoint
velocities are exactly zero. Thus an open continuation is not independently
executable as a closed plan. `ExactStopLookAhead` selects zero everywhere.
`ForwardBackwardLookAhead` propagates admissible entry speeds backward
from the terminal state and admissible exit speeds forward from the initial state.
The two passes cost O(N) for a constant-time law. Preparation costs O(ND)
for D axes, excluding application metric and extension costs.

`PlanningSegment` converts between physical and normalized speeds.
`MotionLaw` extends the existing generator and owns both reachability and
generation. Before either pass, the standard strategy clips both ends
of every segment to its law's normalized `propagation_limit` converted
to physical units. The default domain extends to the projected speed cap.
The SDK cubic example narrows that domain. Outside the trapezoidal domain,
reachability can return `UnsupportedConstraint` even if an explicitly chosen
pair can be generated.

The continuous acceleration-limited bound over one normalized unit is
`min(V, hypot(known, sqrt(2) * sqrt(limit)))` with deceleration backward and
acceleration forward. The standard law reduces this bound for the time grid
as described below and rejects finite jerk. A law without monotone
single-pass reachability can return an unsupported error and use a tailored
strategy. The [S-curve law](s-curve.md) supplies a monotone jerk-aware
envelope for these passes. Its `guarantees_zero_boundary_acceleration()`
returns true. The planner verifies `Some(0.0)` at both ends of each generated
segment, including internal joins and omitted acceleration requests.
For velocity-only laws the default is false and an explicit zero is rejected.
Sequence and geometry fragments retain the original requested states.

A future acceleration-aware law needs generation and reachability over
pairs of speed and acceleration, with a matching strategy. Scalar speed
intervals alone cannot express that feasible set. At a join compare the
one-sided physical vectors `q′ u′` and `q″ (u′)² + q′ u″` on both sides.
At nonzero speed even identical tangential acceleration can leave a normal
acceleration jump at a line/arc junction. At rest the curvature term vanishes
but the tangential terms can still differ. The current trapezoidal contract
permits acceleration jumps and makes no finite jerk promise.

A strategy must return exactly N+1 finite nonnegative speeds within the caps.
Generation checks feasibility of the selected pair. The planner validates
endpoint progress and requires velocity derivatives matching planned physical
speeds within 16 binary64 epsilons relative, allowing for normalization, curve
evaluation and conversion back to path units. Stops must match exactly.
The law remains responsible for all interior bounds and derivative consistency.
The [SDK test](../../crates/boundless-sdk/tests/sequence_extensions.rs) supplies
a separate cubic law and strategy. Geometry, metric, projection and profile
errors retain their structured causes.

`plan_sequence_with_diagnostics` returns the closed plan and observations from
that same planning pass. Each segment record contains requested feed in
physical units per second, its effective physical speed cap, and the normalized
velocity/acceleration/deceleration/jerk constraints passed to the law. Each
boundary records its pre-propagation condition (`Endpoint`, `MandatoryStop`,
`IncompatibleTangents`, `UnrepresentableTangent`, or `Continuous`), physical
cap and selected speed. Reduction flags identify strict reductions reported
by the strategy as law-domain, backward-braking, or forward-acceleration
decisions. `plan_geometry_with_diagnostics` also preserves source attribution.
The ordinary `plan_sequence` and `plan_geometry` APIs do not construct or
return this report. For external strategies, the default observer delegates
to `plan`; their internal reason flags remain false unless they implement the
observer contract. Diagnostics are planning observations, not proof that an
external law or metric honors its claims.

Tangent tests use signed one-sided geometric derivatives and scale-relative
binary64 allowances with no absolute floor. A missing or non-finite tangent
is classified as unrepresentable and forces a stop; opposite signs,
zero/nonzero disagreement, or components outside the stated rounding
allowance are incompatible and also force a stop. The tolerances allow
representation error only and are not user geometry tolerances.

## Nanosecond timing

For the trapezoidal law, zero-to-zero segments retain [conservative dilation](motion.md).
Independent dilation would change a shared velocity by a different factor
on either side of a joint. Instead, the trapezoidal law reserves time during
propagation and fits each curve with its chosen endpoints pinned.

For a unit movement let q be one nanosecond in seconds, a the applicable
slope limit, b the opposite limit, and h = 1/(1/a + 1/b). The standard
propagation bound limits both endpoint speeds to C = min(V, 1/(6q),
cbrt(h/(8q))). This grid cap applies to junctions only. For the known
endpoint s, let U = min(C, hypot(s, sqrt(2a))). The law propagates

```text
min(C, hypot(s, sqrt(2a) * sqrt(1 - 2q U³/a)))
```

This conservative envelope leaves enough area to absorb rounding. Before
clipping U, the derivative of the squared bound with respect to s is
2s(1 - 6qU), which is nonnegative. Clipping U makes the reserve constant.
The backward pass bounds each segment's entry and the forward pass bounds
its exit. Generation still verifies the actual pair.

For faster endpoint v and slower endpoint u, the direct ramp covers
d = (v²-u²)/(2a), leaving D = 1-d. A fastest curve needs at most D/v
extra seconds beyond the direct ramp, since cruising at v is possible.
Rounding adds at most q in exact arithmetic.

- For d ≥ 1/2 the reserve gives D ≥ 2q v³/a. Delaying the ramp at u
  can absorb D(1-u/v) ≥ Da d/v² ≥ qv of area.
- For d < 1/2 a dip below u over D/v seconds can remove h(D/v)²/2
  of area, at least qv by the grid cap. If the dip hits zero, a hold
  removes at least uD/(2v), sufficient for the extra uq.

The analysis is for exact arithmetic. Floating-point construction checks
the actual integrated area and slopes. This policy favors feasible
transitions over speed near the nanosecond scale. It does not guarantee
a globally optimal schedule.

For nonzero boundary conditions, the generator computes the minimum
continuous duration from the direct ramp, remaining distance and capped
peak, then rounds upward. It fits an intermediate plateau with two signed
ramps at the applicable acceleration or deceleration limit. A dip can
absorb excess time, even at equal endpoint speeds. The integrated distance
is monotone in plateau speed. Bisection over ordered nonnegative binary64
values uses at most 64 iterations. The integrated area must equal one
within 16 binary64 epsilons. The same allowance applies relatively to
effective slopes. Boundary inputs may exceed the normalized cap by at
most eight representable steps for round trips. Position and velocity
come from the same ramps, including one-sided endpoint derivatives.

A continuous solution can lack a feasible curve at its rounded duration,
especially at extreme scales. Such pairs fail explicitly. The planner
does not search longer durations or change to a different law. Arithmetic
uses binary64 seconds internally, so adjacent nanoseconds can coincide
in very long profiles. The execution clock retains exact integer budgets.

## Reference calculation

For a segment reaching requested speed V, distance L, entry p, exit q and
positive acceleration and braking magnitudes A and B, the travel time is

```text
L/V + (V-p)^2/(2 A V) + (V-q)^2/(2 B V)
```

This follows by subtracting both ramp distances from L before dividing the
remaining distance by V. For three 100 mm blocks at 100, 50 and 80 mm/s
and A = B = 200 mm/s², the shared speeds are 0, 50, 50 and 0 mm/s.
The first block brakes for its last 18.75 mm. Travel takes 1.3125 + 2 +
1.478125 = 4.790625 s. Stopping every time takes 1.5 + 2.25 + 1.65 = 5.4 s.
These are continuous-time values before nanosecond representation.

## Execution and observation

`MotionPlan::end_times` stores checked cumulative times within the u64
nanosecond range. `sample_at` finds the local elapsed time by binary search,
assigning an exact joint to its preceding block. Each timed movement retains
the original feed, metric length, endpoints, duration and evaluated profile.
Use `boundary_velocities` for junction diagnostics. Exchange traces report only commanded and observed velocities. Interior samples expose only available derivatives.

`TimedMovementPrimitive::enqueue_plan` queues borrowed movements in order.
Keep the plan alive. A started group retains its pending continuations across queue clears. Every activation checks
the actual start. Each invocation uses the normal proposal and validator
path. A tick carries remaining time through completed entries and preserves
ordered events and earlier commits on a later fault. An exact boundary
defers activation until the next tick without adding logical time.
Opaque behaviors and dwells separate batches. A logical pause freezes time
without generating a physical braking curve.

Batch planning sees the entire sequence. [Streaming](streaming.md) shares
segment preparation, physical caps, law bounds and validated fitting with
the batch API. Both check realized signed velocity components across moving
joins. A moving affine component below the normal range must be nonzero
and match exactly on both sides. A lost moving component fails validation.
