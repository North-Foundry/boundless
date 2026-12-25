# Motion geometry, profiles, and planning

Geometry answers where motion happens. `Path` consumes finite geometric progress in the closed interval [0, 1] and writes every coordinate in axis-space order into a caller-provided slice. Implementations keep their axis space and output deterministic for their lifetime. Progress parameterizes geometry and carries no physical distance or timing semantics. The public `validate_path_sample` helper checks progress and the slice dimension. Custom implementations should preserve exact endpoints and return errors for invalid inputs or non-finite results.

`LinearPath` validates that both absolute endpoints belong to compatible axis spaces. It evaluates each component from those endpoints using the same progress across all axes. Stationary components and zero-length paths are valid. Endpoint samples preserve the stored coordinates exactly.

For planner-trimmed affine arms, `Path::local_displacement` may expose the
authoritative axis-ordered local displacement used for interior samples,
derivatives and physical-limit projection. Its finite components must
reconstruct the stored endpoint within the implementation's coordinate
rounding check. Endpoints themselves remain the exact stored positions. This
optional contract is for affine geometry whose subtraction loses direction;
custom implementations returning it must keep sampling, derivative and
projection semantics consistent. It does not change ordinary `LinearPath`
construction or authorize coordinate snapping.

## Online velocity tracking

[`OnlineMotion`](../../crates/boundless-core/src/motion/online_motion.rs) starts
one coordinate at rest at a caller-supplied position. Each `tick` holds a
signed velocity request for a positive `Duration` and returns the endpoint
position, velocity and acceleration. Units are axis units and seconds.
`AxisKinematicLimit` must specify positive finite velocity, acceleration
and jerk bounds V, A and J. A smaller optional deceleration bound reduces
A symmetrically. Only the finite request is saturated to [−V, V].
Invalid inputs and detected numerical errors leave the generator unchanged.

The generator stores the release velocity `b = v + a |a| / (2 J)`. It is
the velocity reached by bringing acceleration to zero at maximum opposing
jerk. The release takes `|a| / J` seconds, so the signed area of its
acceleration triangle is `a |a| / (2 J)`. During that release b stays fixed.
If acceleration points away from the remaining change `target - b`,
first release it. Then ramp
in the direction of that change. For initial acceleration magnitude u,
increasing the magnitude to p takes `(p - u) / J` seconds. The change in
velocity and the change in remaining release area each have magnitude
`(p² - u²) / (2 J)`, so the required peak is `sqrt(u² + J |target - b|)`.
If it exceeds A, ramp to A and hold it until b reaches the target.
Then release acceleration
and coast for any remaining time. Each phase has a single acceleration
sign, so velocity is monotone within it. The release velocity stays between
its previous value and the bounded request, leaving room for the release.

Each call can release the initial acceleration once, ramp up once, hold
once, release once more and coast once. Each stage consumes only the time
left in the tick. There is no loop or additional phase on crossing zero
velocity. This gives a maximum of five phases, independent of tick length.
For a phase lasting h seconds with accelerations a0 and a1, displacement
is `h (v0 + h (2 a0 + a1) / 6)`. Velocity follows from b and a.
Position, velocity and acceleration are continuous in the mathematical
reference. Jerk may switch inside a tick. The sampled acceleration difference
divided by the period measures average jerk. It cannot reveal every switch.

A held request converges in finite time in exact arithmetic. A changed
request can be overshot while nonzero acceleration unwinds. Repeated changes
need not converge. The implementation retains the rounding residual of
small updates to position, release velocity and acceleration. This lets
sub-ulp increments accumulate across ticks. It halves both sides of the
ramp area equation when a sum or difference would overflow. The reported
state is still binary64. Adjacent samples may coincide, and finite
differences amplify rounding at very short periods. Extreme underflow
and unrepresentable states remain numerical limits. The bounds apply
to the generated reference. They do not certify downstream interpolation
or physical tracking. See the [validation commands](testing.md#online-motion).

## Bounded reactive lines

[`ReactiveLinearPath`](../../crates/boundless-core/src/motion/reactive_linear_path.rs)
owns one `LinearPath` and starts at rest at distance zero. It accepts a
positive Euclidean length L in a homogeneous linear or rotary space. Every
moving axis needs velocity, acceleration and jerk limits. For direction
u = displacement / L, project each derivative limit by dividing by |uᵢ|
and taking the minimum over moving axes. The smaller of the projected
acceleration and optional deceleration applies in both directions.
Sample the line at s/L, and multiply scalar velocity and acceleration by u.
Stationary axes keep their references. Construction prepares all storage.

The [bounded tracker](../../crates/boundless-core/src/motion/online_motion/bounded.rs)
uses the same continuous jerk phases as `OnlineMotion`. A velocity bound
alone cannot reserve room to stop. For a state moving toward endpoint E
in direction d, integrate a zero request to rest on a copy, obtaining
the signed braking displacement B. Require d (E − s − B) ≥ 0. A reversal
first ends the current leg at zero velocity and acceleration, then uses
any time remaining for the opposite leg. Within a leg, velocity keeps
its sign, so neither the leg nor its braking continuation can cross a
boundary and return unseen between ticks.

If a complete trial would exhaust the braking reserve, bisect the tick
for the switch from tracking to braking. The zero-length prefix is feasible
by induction. Each accepted prefix has a feasible continuation to rest.
Use at most 160 probes and reject an unresolved switch outside roundoff.
After 96 ordinary midpoints, bisect the ordered positive binary64 encodings
for at most 64 more probes to handle widely separated time scales.
An unrepresentable partial jerk update that changes neither acceleration
nor its residual returns a numerical error without committing the step.
Once on the boundary, finish braking before serving an inward request.
During this brake, evaluate s = E − B from the remaining integral to avoid
drift. Both derivatives evolve through the original transition equations.
At rest B is zero, so the endpoint is exact. Outward commands hold there.

The solve uses binary64 arithmetic. Very small displacements can disappear
in published coordinates. Unrepresentable projections, intermediate states
or unresolved transitions return an error without changing the last sample.
This is a finite line reference, independent of hardware and execution state.

## Reversible polylines

[ReactivePolyline](../../crates/boundless-core/src/motion/reactive_linear_path/polyline.rs)
takes an ordered sequence of `LinearPath` values and one set of axis limits.
The Euclidean trajectory builder checks exact continuity, axis order, length
and cumulative ordering. Each interval must also contain a representable
interior coordinate. Each line uses the same derivative projection as
`ReactiveLinearPath`. Construction prepares every buffer and direction.

The tracker integrates distance locally to preserve short moves following
long runs. The public coordinate is cumulative distance. Binary search
selects a segment by distance even at a self-intersection. Consecutive lines
can share a run when their signed unit directions and projected bounds match
exactly and addition retains the new length to within four relative machine
epsilons. At an internal knot a negative velocity selects the preceding
line and a nonnegative velocity selects the following one.

Each run inherits the bounded line stopping invariant at both ends. At a
turn, including a 180-degree turn, the arriving run holds the exact vertex
at zero velocity and acceleration for any remainder of that tick. A later
request can enter the neighbouring run, hold, or retrace the arriving run.
At either overall endpoint outward requests hold indefinitely. There is no
completion event. A tick performs one bounded solve (at most 160 midpoint
probes), at most one run change, O(log N) segment selection and O(D) axis
work for N segments and D axes, with no cyclic allocation. Coordinate
rounding can hide motion smaller than one unit in the last place. Test
derivatives as well as coordinates to identify rest. An interior sample
that rounds up to the final knot reports the preceding representable
distance. Axis samples and dynamic state still use local travel.

## Reactive circular motion

[CircularArc](../../crates/boundless-core/src/motion/circular_arc.rs) is a
programmed `Path` in an ordered pair of distinct Cartesian axes in a linear
millimeter space. `CircularPath::fillet` needs adjacent lines and represents a
tangent transition. A programmed arc instead takes a center, plane indices,
positive radius, starting angle and signed sweep in radians. A positive
sweep turns from the first axis towards the second. A negative sweep turns
clockwise in that ordered plane. Other axes retain their center coordinates.
One turn is the maximum. Construction rejects nonfinite geometry, a zero
length, indistinguishable partial endpoints and an unrepresentable circle.

[ReactiveCircularPath](../../crates/boundless-core/src/motion/reactive_circular_path.rs)
owns the arc and the same bounded scalar generator as a reactive line.
Distance s ranges from zero to L = r |sweep|. Positive requests advance,
negative requests retrace the same arc, and zero brakes in place. At an
endpoint an outward request holds indefinitely. Even at one complete turn,
s = 0 and s = L remain distinct, with identical Cartesian references.
The controller determines when to end a run. There is no automatic wrapping.

### Continuous derivative bounds

Let U be the outward unit radius, T the signed unit tangent along increasing
distance, and v, a, j the signed scalar derivatives. Then dU/ds = T/r and
dT/ds = −U/r. The physical derivatives are

```text
velocity     = T v
acceleration = T a − U v²/r
jerk         = T (j − v³/r²) − U 3va/r
```

Take V, A, J as the separate minima of both moving axes' velocity,
acceleration and jerk limits. Include the optional deceleration in A.
The inactive coordinates have zero derivatives. For scalar caps u, b, k
the two orthogonal directions bound every component throughout every
constant-jerk phase, including both one-sided values at a switch:

```text
|velocity_i|     ≤ u
|acceleration_i| ≤ hypot(b, u²/r)
|jerk_i|         ≤ hypot(k + u³/r², 3ub/r)
```

The setup uses a fixed envelope. With w = u/r choose

```text
u = min(V, sqrt(A r/2), cbrt(J r²/4))
b = min(sqrt(A² − (u w)²), J/(6w))
k = sqrt(J² − (3 b w)²) − u w²
```

The speed choice reserves at most half the acceleration for curvature and
one quarter of jerk for rotation at cruise. The acceleration choice reserves
at most half the jerk for the radial cross term. The remaining Euclidean
budgets determine positive tangential caps. Inserting these inequalities
gives bounds V, A and J for all travel directions, including braking.
These sufficient bounds assume the scalar tracker's continuous phase
contract. They can underuse strongly asymmetric drives or very short sweeps
because the projection covers every orientation and all scalar extrema
simultaneously. The generic planned nonlinear projector does not accept a
jerk constraint, so this projection is specific to the circle.

Storage and setup are O(D) in the number of axes. A tick performs one
bounded solve with at most 160 midpoint probes, one standard sine/cosine
pair and two moving-axis updates. It leaves stationary references untouched.
Rejected requests and numerical failures preserve the last committed sample.
See [numerical details](mathematics.md#programmed-circular-arcs).

## Mixed reactive travel

Construct `ReactiveGeometricPath::new(elements, &limits)` in a homogeneous
linear millimeter space. All declared axes must match in order, kind and
unit. Joins require exact equality of the represented coordinates. Sample
a preceding arc at progress 1 to obtain the exact next line origin when
roundoff matters. Preparation rejects empty or disconnected paths, invalid
derivative limits and cumulative intervals without a representable interior.

`tick(request, period)` advances signed travel in mm/s. Read `state()`,
`axes()`, `active_element()` and `length()` without copying the path.
`moving_axes()` borrows the ordered union of coordinates with nonzero
line directions or membership in any arc plane. This list is prepared
once and includes returning motion with zero net displacement.
Inside a line block, [polyline rules](#reversible-polylines) apply.
Each arc has its own [envelope](#continuous-derivative-bounds). All joins
involving an arc require complete rest, including tangent and arc-to-arc
joins. The arriving tracker owns the join through any leftover time.
Zero holds there. A subsequent signed request may enter the adjacent
block or return into the arriving one. Outward requests at the path ends
hold indefinitely. Full turns and intersections never trigger wrapping.

Trackers behind the active one are parked at their ends. Those ahead
remain at their starts. This invariant follows from initially placing
all trackers at zero and crossing only after rest. It permits retraction
without reconstructing geometry. An unsuccessful tick preserves the active
block and its references. The block index changes by at most one per tick.
Selection is constant time across blocks and logarithmic within a
collinear run. One bounded solve and O(D + log N) work suffice for D axes
and N elements. Prepared geometry and per-block storage take O(ND) space.

## Temporal profiles

A `MotionProfile` answers how normalized progress evolves over time. It owns a positive finite `Duration` and samples an explicit elapsed time in [zero, duration]:

```rust
fn duration(&self) -> Duration;
fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError>;
```

`ProfileSample` reports normalized progress in [0, 1] and optional first, second, and third temporal derivatives of that progress. Units are reciprocal seconds and its powers. These are derivatives of normalized progress, not physical axis velocities and not physical feed rate. An absent derivative means unavailable or mathematically undefined; it is never interpreted as zero.

Profiles are object-safe and independent of axis names, axis counts, positions, paths, machine configuration, hardware, and wall time. A profile may be implemented in an external crate using only `boundless-sdk`. Reverse and adaptive motion remain possible through cursors and custom primitives; the finite forward profile contract applies only to movements that compose one.

A valid forward profile has positive duration, finite progress, progress zero at elapsed zero, progress one at full duration, non-decreasing progress, and finite derivatives when provided. `TimedMovement` validates the endpoints, rejects elapsed time beyond the duration, and validates every sample returned during execution. Monotonicity remains the profile implementation's responsibility; sampling a finite number of points cannot prove it for arbitrary external profiles.

`ProfileError` distinguishes zero duration, out-of-range elapsed time, non-finite or out-of-range progress, invalid initial or final progress, non-finite derivatives, invalid parameters, insufficient or unsupported generator constraints, infeasible profiles, numerical failure, and unrepresentable durations. Errors are preserved when converted into motion or planning errors.

## Timed movements

`TimedMovement` owns a validated geometric path and a temporal profile. The profile is the single authority for duration. `TimedMovement::with_profile` and `from_boxed_with_profile` compose arbitrary public profiles, while `new`, `from_boxed`, and unconstrained planner output retain the legacy uniform progression law through a crate-private compatibility profile. Core never depends on the standard crate, and there is one public constant-velocity implementation in `boundless-standard`.

Sampling maps elapsed time to profile progress, validates the sample, and delegates geometry to the path. Elapsed zero and the full duration return the stored exact endpoint coordinates. Interior samples preserve the existing output-buffer, dimension, and finiteness checks.

Direct profile composition records the profile's effective duration as duration programming. Planner-constrained output retains its original feed-rate request instead.

`TimedMovement::sample_at` returns a coherent `TimedMovementSample`. Its
position, profile sample, progress, and optional commanded velocity all come
from one temporal profile evaluation. The standard timed-movement primitive
uses this API so a tick samples the profile exactly once. Lightweight accessors
remain available: `progress_at` only samples the profile, `commanded_velocity_at`
does not evaluate geometry, and the buffer-oriented `sample` keeps its existing
contract. Endpoint samples are validated rather than concealed with cached
geometric coordinates.

`profile_sample_at` exposes validated temporal samples. `commanded_velocity_at` derives physical per-axis velocities for affine geometry:

```text
delta_i = target_i - start_i
velocity_i(t) = delta_i * u'(t)
```

The analytical path velocity, when a path length exists, is the measured length times the same normalized derivative. For certified curves the signed axis speed is q′(u) u̇.
`axis_acceleration_at` uses q″(u) u̇² + q′(u) ü when the derivatives exist.
Sampling-only nonlinear geometry and missing derivatives give unavailable diagnostics. `commanded_velocity` reports a constant velocity only when both the path and profile declare uniform progression. Cursors continue to operate on geometric progress and distance; temporal progress is applied exactly once, during timed execution.

## Kinematic constraints and constrained planning

`AxisKinematicLimit` optionally configures finite, strictly positive velocity, acceleration, deceleration, and jerk limits. Units follow the axis coordinate unit per second and its powers: mm/s for a linear millimeter axis or deg/s for a rotary degree axis. Absent values remain unconfigured and never mean zero. `AxisKinematicLimits` binds one entry per axis to an existing `AxisSpace`, supports named builders, and rejects unknown or duplicate axis names and incompatible spaces.

`ProgressConstraints` carries optional normalized derivative limits consumed by profile generators. `project_linear_constraints(start, target, limits)` converts per-axis limits for an affine movement. For axis displacement magnitude abs(delta_i), it computes:

```text
V_i = max_velocity_i / abs(delta_i)
A_i = max_acceleration_i / abs(delta_i)
B_i = max_deceleration_i / abs(delta_i)
J_i = max_jerk_i / abs(delta_i)
```

Each common constraint is the independent minimum across configured, moving axes. Different axes may limit velocity, acceleration, and deceleration. Stationary axes are skipped exactly, without a tolerance, and never divide by zero. Missing limits remain absent. A movement with every axis stationary returns `KinematicError::ZeroLength`. Projection needs no Euclidean mixed-unit length because each limit is divided by displacement in its own coordinate unit; mixed linear and rotary axes therefore project correctly.

`MotionPlanner::plan_linear` is unchanged and remains uniform. `MotionPlanner::plan_linear_constrained` explicitly selects feed-programmed constrained planning:

1. Validate and construct the linear path.
2. Measure its physical length through the configured metric.
3. Check feed and length units and reject zero length.
4. Project per-axis limits onto normalized progress.
5. Convert the requested feed to normalized velocity as feed per second divided by path length.
6. Use the smaller of the requested feed and the projected axis velocity.
7. Pass velocity, acceleration, deceleration, and jerk constraints to the supplied generator.
8. Compose the generated profile with the path and retain requested feed and path length.

The requested feed is an upper bound. Short movements can produce triangular profiles below it. A mixed-unit path still requires a compatible metric for physical feed planning; the projection utility remains independent of that requirement so applications can define their own mixed-axis policy. Constrained fixed-duration planning is not implemented.

## Profile generators

A `MotionProfile` is an already constructed progression. A `MotionProfileGenerator` constructs one from `ProgressConstraints` and returns `Box<dyn MotionProfile>`. Generators are supplied by applications; the kernel never enumerates profile kinds or contains a type switch over them, and it does not certify an external generator's mathematical adherence to the constraints it receives.

`boundless-standard` provides three public profiles and two generators:

- `ConstantVelocityProfile` implements uniform progression with exact endpoints. Interior velocity is constant; transitions from rest are instantaneous, so it is neither acceleration-limited nor jerk-limited.
- `TrapezoidalVelocityProfile` supports nonzero boundary speeds through `with_boundaries`. The original constructor accelerates from rest, optionally cruises, and decelerates to rest. It supports different acceleration and deceleration limits and automatically becomes triangular when the configured peak velocity cannot be reached. Phase boundaries preserve position and velocity continuity; acceleration is discontinuous and jerk is unavailable there. Acceleration and jerk at exact endpoints use documented one-sided semantics, and jerk is unavailable.
- `TrapezoidalProfileGenerator` requires velocity, acceleration, and deceleration constraints and rejects a configured finite jerk constraint rather than ignoring it.

The trapezoidal profile is not jerk-limited. [Batch planning](planning.md) supports nonzero internal boundary velocities with exact stops at sequence ends. [Geometric planning](path-planning.md) handles circular blending and conservative
curve projection. For affine motion, `SCurveMotionLaw` generates an
[analytical S-curve](s-curve.md) with a finite projected jerk limit and zero
boundary acceleration. `TimedMovement::axis_jerk_at` returns the signed affine
products of local displacements and normalized jerk. It returns `None` if
the derivative is unavailable, the geometry is nonlinear, or a product is
unrepresentable. [Streaming](streaming.md) reuses both generators for affine exact paths.
Dynamic feed override and active-motion replanning are future work.

## Numerical construction and duration quantization

For rest-to-rest motion, triangular and trapezoidal construction are explicit branches. The theoretical
triangular peak is calculated from the smaller and larger acceleration limits
as:

```text
m = min(A, B)
M = max(A, B)
r = m / M
V_triangle = sqrt(m) * sqrt(2 / (1 + r))
V_peak = min(V_requested, V_triangle)
```

This avoids measuring phase distances with `V² / (2A)` expressions that can
overflow unnecessarily. A triangular profile has exactly zero cruise time and
exactly zero cruise distance; it never derives a cruise residual by subtracting
rounded acceleration and deceleration distances from one. A trapezoidal
profile computes its cruise distance from the remaining normalized distance and
uses explicit tolerances only for representational residuals. Genuinely
infeasible or non-finite construction returns a structured profile error.

For rest-to-rest profiles, duration is rounded upward to whole nanoseconds
within the existing unsigned 64-bit nanosecond range. To keep the evaluated
progression consistent with that duration, the continuous profile is
temporally dilated:

```text
k = T_effective / T_raw >= 1
u_effective(t) = u_raw(t / k)
```

Effective phase durations scale by `k`, velocity by `1/k`, acceleration and
deceleration by `1/k²`, and jerk by `1/k³`. Geometry is unchanged and
configured bounds are never increased. The initial and final samples remain
exactly zero and one, and the evaluated movement reaches one at the represented
duration rather than before it. Duration conversion rejects values at or above
2^64 nanoseconds explicitly instead of relying on a saturating float-to-integer
cast.

## Physical velocity diagnostics

Uniform and instantaneous affine diagnostics share a numerically robust
displacement calculation. A truly stationary axis and an available normalized
zero velocity both report genuine zero. When direct endpoint subtraction
overflows, the calculation halves both endpoints and doubles the normalized
velocity, choosing a multiplication order that avoids unnecessary intermediate
overflow. A nonzero result that rounds to zero, or a result that overflows, is
reported as unavailable rather than fabricated zero. Path velocity follows the
same policy. Nonlinear geometry without sufficient derivative information
remains unavailable.

For a movement declaring `has_uniform_progress()` and providing a velocity
derivative, uniform and time-dependent diagnostics are derived from the same
immutable duration and agree exactly.

## Generator obligations and runtime validation

The `MotionProfileGenerator` contract is an obligation, not a certificate. A
generator receiving `ProgressConstraints` must respect every supplied velocity,
acceleration, deceleration, and jerk constraint, and must return a structured
unsupported or infeasible error when it cannot. Successful generation does not
independently verify the produced motion.

One `MotionLaw` and one shared normalized progress are used for a coordinated
batch; axes cannot select separate temporal laws. The standard
`ForwardBackwardLookAhead` assumes the supplied law supports its monotone,
single-pass reachability queries. Custom laws and strategies remain trusted
Rust extensions: successful generation does not establish physical-limit
compliance. Finite jerk is not silently discarded: the standard trapezoidal
generator rejects it, and curved projection rejects configured jerk on moving
curved axes.

Kinematic limits are planning inputs. Planning constraints are not a runtime
kinematic validator and do not constrain arbitrary custom primitives that
choose another progression algorithm. Centralized proposal validation and
positional validators remain active, but independent runtime kinematic
validation is future work; see [validation.md](validation.md).

## Planning pipeline

The standard path is:

```text
Path determines where motion happens.
MotionProfile determines how progress evolves over time.
MotionProfileGenerator determines how a profile is constructed.
MotionPlanner combines geometry, constraints, and profile generation.
MotionPrimitive determines executable motion behavior.
MotionExecutor manages execution, validation, and faults.
```

This pipeline is optional. A custom primitive may compose the supplied parts, use only some of them, or implement an entirely different progression algorithm. The kernel does not require standard planning for executable motion.

## Motion programming

`MotionTiming` accepts a `Duration` or validated `FeedRate`. A feed retains the requested value and unit and exposes the corresponding rate per second. Feed values and their per-second equivalents must be finite and positive. Unit conversions stay within the same coordinate family.

Feed planning divides the measured length by the requested rate while retaining binary64 significands and the feed unit's exact seconds basis until integer nanosecond rounding. The resulting duration is rounded upward. A positive move below resolution takes one nanosecond. Unrepresentable durations are rejected. Input and Euclidean length rounding still affect the ratio, and effective velocities use binary64 seconds.

The standard crate provides `EuclideanMetric` for homogeneous millimeter or degree spaces. Core retains `euclidean_linear_length`, the shared measurement used by the planner and direct timed-movement defaults. Applications can pass an explicit measurement policy through `MotionPlanner::with_metric`. A stationary segment needs a positive explicit duration.

## Related motion components

Behavioral execution and its state machine are documented in
[execution.md](execution.md). Native and external primitive contracts are in
[primitives.md](primitives.md). Reusable bidirectional path cursors and
multi-segment trajectories are covered by [cursors.md](cursors.md) and
[trajectories.md](trajectories.md). Mandatory motion checks and custom
validators are documented in [validation.md](validation.md), with structured
fault semantics in [diagnostics.md](diagnostics.md).

## Rounding of affine limits

For each moving axis a fused product residual checks the represented
quotient against the configured physical bound. Tiny budgets are scaled by
an exact power of two to retain the residual sign. A positive residual moves
the normalized cap down one representable value. Programmed feed uses its
represented speed round trip and steps down when the rounded product exceeds
the request. The two checks have different purposes. A physical axis bound
can reduce a nominally equal junction speed by one representable step.
Concrete profile phase fits and endpoint conversions still carry binary64
roundoff. The trapezoidal boundary fit allows 16 machine epsilons of relative
slope error. No exact-real or interval certificate is implied.

## Prepared interpolation

MovementBuffer reserves geometry scratch, position and velocity storage. TimedMovement::sample_into evaluates one profile sample for the requested observations and returns its normalized derivatives.
See [prepared execution](prepared-execution.md) for the full contract.

## Temporary scalar retraction bound

The four reactive paths expose the same inherent operations. Use a distance
in the units of the original path, measured from its permanent origin.

```rust
path.try_set_lower_bound(6.0)?;
let reference = path.tick(-2.0, period)?;
path.clear_lower_bound();
```

For example, at 8 mm on a 10 mm line, 6 mm is a possible lower bound for
a 2 mm retreat. The call checks feasibility without advancing time. Keep
sending negative velocity requests to brake and hold at the bound. A
positive request can depart. Clearing permits travel down to zero again.
Neither call changes the path length or geometry. Both are allocation-free.

* `InvalidLowerBound` rejects a non-finite, negative or future coordinate.
* `InfeasibleLowerBound` rejects a stop outside the remaining braking reserve.
* `Tracking(OnlineMotionError::NumericalFailure)` reports arithmetic or
  representation failure. Every rejected update preserves the old domain.

Lines and arcs update a single bounded tracker. A polyline stores one run
index and its local lower distance. Mixed paths restrict one prepared block
and clear the old block only after successful replacement. Signed travel
follows the original order at crossings, full turns and protected joins.
Setup of a floor costs O(1) on one line or arc and O(log N) on a path of
N elements. Clearing takes O(1). Tick complexity and the number of visited
runs per tick are unchanged. See [the stop proof](mathematics.md#temporary-lower-travel-bound).
The core has no fallback, automatic completion or CNC policy for these calls.

## Standard EDM radial vector geometry

A planar vector orbit uses zero axial offset. A conical vector orbit adds
a signed axial displacement. Both use the same public SDK paths as the
[third-party square fixture](../../crates/boundless-sdk/tests/square_strategy.rs).

`boundless_standard::edm::generate_radial_vectors(&config)` prepares independent
`LinearPath` values in angular order. Each starts at an exact clone of the
supplied position. No line connects adjacent targets. Configure a homogeneous
linear millimeter space, including stationary axes, as for `CircularArc`.
Plane indices are ordered and may be noncontiguous. A distinct optional
axial axis carries the signed offset. All other coordinates remain unchanged.

```rust
use boundless_sdk::AxisSpace;
use boundless_standard::edm::{RadialDirection, RadialVectorConfig, generate_radial_vectors};

let space = AxisSpace::builder().linear("X").linear("Y").linear("Z").build()?;
let mut config = RadialVectorConfig {
    origin: space.position([0., 0., 0.])?,
    plane: [0, 1],
    axial_axis: None,
    axial_offset: 0.,
    radius: 5.,
    count: 8,
    phase: 0.,
    direction: RadialDirection::Counterclockwise,
};
let planar = generate_radial_vectors(&config)?;
config.axial_axis = Some(2);
config.axial_offset = -10.;
let conical = generate_radial_vectors(&config)?;
```

Construction takes expected O(N × D) time and storage for N paths of
dimension D, including a temporary set of represented XY pairs in the
chosen plane. Prepare before execution. The caller supplies motion limits
when constructing a reactive line and decides how to execute the paths.
