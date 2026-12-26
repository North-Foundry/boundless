# Affine jerk-limited motion

`SCurveMotionLaw` implements the existing `MotionLaw` contract with one
normalized unit-distance progress shared by every axis. Its first production
scope is affine line geometry. A finite projected physical jerk limit is
required. Nonlinear finite-jerk planning remains unsupported and is rejected
by the existing curve projector rather than silently dropping the limit.

## Piecewise integration

Each movement contains at most seven phases. The first transition changes the
entry speed to an intermediate or peak speed through signed constant-jerk
ramps and an optional constant-acceleration hold. An optional constant-speed
cruise follows. The final transition reaches the exit speed symmetrically.
Any phase may have zero duration. Pure acceleration, braking, cruise, a dip
below both endpoint speeds and full seven-phase profiles are supported.

For phase initial `(p0,v0,a0)` and constant signed jerk `j`:

```
t2 = t*t; t3 = t2*t
p = p0 + v0*t + a0*t2/2 + j*t3/6
v = v0 + a0*t + j*t2/2
a = a0 + j*t
```

The immutable profile precomputes polynomial anchors and cumulative times.
Sampling selects one phase and evaluates this representation. All seven
durations are finite and validated. Storage does not grow with movement
length. Exact final time returns normalized position one; interior endpoint
conditions are checked during construction.

At a phase boundary the profile reports the following phase's jerk value.
The final sample reports the preceding phase's jerk. Acceleration is
continuous. Jerk may jump between finite values. A transition from speed
`u` to `v` over duration `t` has symmetric acceleration area, so its
distance is `(u+v)t/2`.

For speed change `d>0`, acceleration cap `A` and jerk `J`, put
`j_r=A/J`. If `sqrt(d/J) <= j_r`, the transition is triangular with ramp
time `sqrt(d/J)`. Otherwise its ramp is `A/J` and hold is `d/A-A/J`.
Direction selects acceleration or deceleration independently.

For a signed transition, the two ramp durations are equal. The first ramp
uses jerk `j = (v-u)/(r(r+h))`, the hold has zero jerk, and the release ramp
uses `-j`, where `r` is ramp time and `h` is hold time. Thus the transition
starts and finishes at zero acceleration, and `j r(r+h)=v-u`. Each release uses negative
local time from the transition end. The hold uses the slower end as its
anchor. This evaluates the same cubic without cancelling large velocities
near rest. A terminal coast uses its right endpoint, and a single coast
uses its nearer endpoint. The builder checks integrated area and joins
before sampling. Progress is restricted to [0,1] for binary64 roundoff.

## Boundary states

Every S-curve segment supplies zero acceleration at both endpoints. An omitted
`MotionBoundary.acceleration` is resolved by this law to zero. An explicit
zero is accepted only because the law advertises
`guarantees_zero_boundary_acceleration`. The planner verifies the promise on
both sides of every generated segment. A finite nonzero request returns
`UnsupportedBoundaryAcceleration`. Non-finite requests return
`InvalidBoundaryAcceleration`. Velocity-only external laws keep the default
false capability and therefore reject explicit zero as before.

The zero-acceleration junction rule is a conservative first milestone.
Nonzero boundary velocities remain supported, so compatible moving blocks
can meet without inserting a stop or dwell. A required stop sets the junction
speed to zero; it does not add dwell duration. On many short CAM
blocks, repeatedly returning acceleration to zero can reduce throughput.
Carrying acceleration across joins requires acceleration-state look-ahead.
The planner checks geometric tangent compatibility and realized physical
velocity at joins, but zero normalized acceleration alone does not guarantee
physical acceleration continuity on curved geometry. For a path `q(u)` with
normalized speed `w = du/dt` and acceleration `alpha = d²u/dt²`,

```text
physical velocity     = q'(u) w
physical acceleration = q''(u) w² + q'(u) alpha
```

Each S-curve segment has `alpha=0` at its endpoints, leaving the curvature
term `q''(u)w²`. Position continuity alone permits a tangent change and a velocity jump. A line-to-arc join can therefore have an acceleration jump
at nonzero speed even when tangent and normalized acceleration agree. At a
stop (`w=0`) this curvature term vanishes. Acceleration-aware geometric
blending remains future work. An open `MotionFragment` remains
non-executable until both speeds are exactly zero.

## Physical projection

Unchanged affine projection computes each normalized cap as the minimum of
physical velocity, acceleration, deceleration or jerk divided by each moving
axis displacement magnitude. Signed axis derivatives are the local
displacement times the normalized derivative. A stationary axis imposes no
limit. Negative travel, arbitrary axis names and arbitrary dimensions use
the same shared profile. The feed and projected limits are upper bounds.

`TimedMovement::axis_jerk_at` reports signed affine physical jerk. It
returns unavailable if normalized jerk or a product is unrepresentable, or
if geometry is not affine. It never fabricates zero. The trapezoidal law
continues to report no finite jerk at phase boundaries.

For nonlinear geometry, first velocity is `q'(u)u'` and acceleration is
`q''(u)(u')^2+q'(u)u''`. Physical jerk adds
`q'''(u)(u')^3+3q''(u)u'u''+q'(u)u'''`. The current
`DerivativeBounds` contract contains only first and second geometric bounds,
and line-to-arc joins can remain curvature-discontinuous even at zero
tangential acceleration. Finite jerk on a moving curved axis is therefore
rejected. Curvature-continuous blending and certified third-derivative bounds
are future work.

## Fitting and reachability

For a speed change `d`, acceleration magnitude `A` (or deceleration
magnitude when braking), and jerk limit `J`, the fastest transition has

```text
r = min(sqrt(d/J), A/J)
h = max(d/A - A/J, 0)
T(d) = 2r + h
```

Its distance from speed `u` to `v` is `(u+v)T(|v-u|)/2`. The continuous
candidate raises a peak up to the requested cap while the two transition
distances fit in unit progress; otherwise it solves for the largest feasible
peak. The duration is rounded up to a positive integer number of nanoseconds.
Rest-to-rest profiles use conservative temporal dilation by factor `k`,
scaling velocity by `1/k`, acceleration by `1/k²` and jerk by `1/k³`.

Nonzero endpoints are not dilated independently because that would change
their prescribed speeds. At the rounded duration the generator tries several fits
in order. It lowers the peak at fixed transition times or solves the timed peak
area again, tries a direct transition between endpoint coasts, then fits a lower
plateau (a dip) with two signed transitions. For plateau speed `m`, transition
time `T₁+T₂`, transition area `D₁+D₂`, and represented duration `t`, the
integrated progress is

```text
P(m,t) = D₁(m) + D₂(m) + m * (t - T₁(m) - T₂(m))
```

where each transition area is the mean of its endpoint speeds times its
duration. The solver brackets plateau speeds on a connected feasible
interval, bisects ordered nonnegative binary64 values (at most 63 midpoint
steps), and asks the phase builder to validate the selected value and, where
available, its adjacent bracket value. Split coasts solve the area by
redistributing time between the two endpoint speeds. The builder integrates
the represented phases and accepts unit progress only within
`64 * f64::EPSILON` absolute error; it also checks endpoint velocity,
acceleration, limits, and duration reconciliation with the same 64-epsilon
rounding constant. A bounded search by itself is not a certificate.

At fixed time the derivative with respect to plateau speed equals cruise
time plus half the sum of `T(d)-d T′(d)` for the two legs. Each term is
nonnegative by concavity. If the direct distance is already too large,
the no-cruise dip area is concave in the lower speed. The solver searches
the lower crossing when a dip through zero has enough room. A zero-speed
root uses the rounded transition time directly, avoiding division by a
vanishing plateau speed. This can leave a fraction of a tick at rest.
There is no claim of global optimality over arbitrary controls.

The monotone look-ahead bound includes both the worst direct transition and a
time-grid reserve. Let `s` be the known speed, `v` a candidate faster speed,
`z` the speed gap in `[0,v-s]`, and `A` the directional acceleration limit.
The transition time for gap `z` is `T(z)` above, and its distance is
`(v-z/2)T(z)`. Maximizing over the gap gives the triangular-regime candidate
`z=2v/3`; in the acceleration-saturated regime it gives
`z=v-A²/(2J)`. The code clamps the maximizing gap to `[0,v-s]` and uses the
resulting worst distance `D(s,v)`.

For the grid reserve, put `q=2 ns` and `Amin=min(acceleration,deceleration)`.
A dip of depth `a` over spare time `t` removes at least `at/2` progress;
two equal transition intervals permit a reserve time

```text
R(v) = max(2q, cbrt(32 q v/J), sqrt(8 q v/Amin))
```

The reachable candidate must satisfy `D(s,v) + v R(v) <= 1`. The common
propagation cap is

```text
C = min(V, 1/(2q), fourth_root(J/(32q)), cbrt(Amin/(8q)))
```

which ensures the equal-speed reserve `vR(v)` fits within unit progress. If
the candidate cap fails, the implementation bisects nonnegative binary64
encodings for the greatest passing speed (at most 63 halvings). The backward
pass uses deceleration as `A`; the forward pass uses acceleration. Generation
still checks the actual selected boundary pair. A pair that is continuously
feasible can lack a feasible profile at a representable duration. That request
fails with `InfeasibleProfile`; the planner does not silently lengthen time,
lower a requested endpoint speed, or switch laws. Binary64 integration and
roundoff are design limits, not exact-real or interval certificates.

For a fixed faster speed, increasing the known speed shrinks the search
interval for the maximum. For a fixed known speed, raising the faster speed
enlarges the interval and increases distance at every old gap. Each bound
therefore increases monotonically with the known speed and admits that
speed itself. The backward pass limits braking. A forward reduction of
the exit leaves it at least as fast as the entry, so it needs no braking.
A reduced entry with the old exit is covered by the forward pass or by the
previous braking bound. Mandatory zero caps stay zero.

To see the role of the reserve, let the slower speed be `u`, direct area
`D` and spare time after the direct change `E`. A low-speed coast that
overshoots implies `E > (1-D)/u >= R(v)`. Its excess is at most `u q`
when upward rounding costs at most q, since a direct transition and fast
coast already give a continuous candidate. Lower the plateau by
`h=min(u,J R²/16,Amin R/4)`. Each additional change fits in R/2 by the
transition equations and subadditivity of transition time. Compared with
the low coast, area falls by at least `h E/2 >= u q`. For the longer leg
this uses `d T′(d) <= T(d)`. Continuity supplies an intermediate fit.
The reserve deliberately excludes some feasible pins. A custom strategy
can submit explicit pairs to generation outside the propagation envelope.

Durations use 1 through u64::MAX nanoseconds. At very long times binary64
seconds may alias adjacent ticks or exceed the two-tick rounding budget.
The analytical fit must still pass. Subnormal squared ramp times use a
ratio of square roots. Saturated ramps have a minimum positive normal
duration to avoid division by zero. A pure direct change within eight
epsilons of unit area and relative grid time may be refit on the nearest
tick with the same signed limits. Speed conversion accepts eight adjacent
binary64 values above the cap. No fixed absolute derivative tolerance is
applied. Unsupported magnitudes and failed fits produce structured errors.

The guaranteed physical cap comes from the smallest applicable axis jerk.
There is no law-level default jerk and no global physical jerk value.

## Choosing and switching laws

```rust
use boundless_sdk::prelude::*;
use boundless_standard::{ForwardBackwardLookAhead, SCurveMotionLaw};

let plan = MotionPlanner::new().plan_sequence(
    &blocks, &limits, &SCurveMotionLaw, &ForwardBackwardLookAhead,
)?;
```

`SCurveMotionLaw` requires finite projected velocity, acceleration,
deceleration and jerk limits. `TrapezoidalProfileGenerator` rejects a
configured finite jerk constraint, so switching to it requires explicitly
omitting the axis jerk limits (or otherwise ensuring no finite jerk is
projected). It still requires velocity, acceleration and deceleration limits.
Its acceleration discontinuities remain available for applications whose
geometry and limits permit them.

[The simulation comparison](../../crates/boundless-standard/examples/s_curve_comparison.rs)
drives one connected XYZ program through the production executor and writes
analytical plotting rows for both laws. Its CSV is diagnostic output, not a
new trace version. Performance workloads are described in
[benchmarking](benchmarking.md#jerk-limited-workloads).
