# Affine jerk-limited motion engineering report

The same three 100 mm blocks take **5.077451906 s** with S-curve look-ahead
and **6 s** with S-curve exact stops. Both moving junctions carry 50 mm/s
at zero acceleration. The existing trapezoid remains available where jumps
in acceleration are acceptable.

## Architecture and application

[The complete runnable XYZ application](crates/boundless-sim/examples/s_curve_comparison.rs)
configures a single axis space, distinct physical limits, connected typed
blocks and a shared law. It inspects the chosen speeds, samples the
derivatives at both sides of each join, enqueues the plan as a protected
group on MotionExecutor and drives the executor through boundless-sim.
Run it with `cargo run -p boundless-sim --example s_curve_comparison > /tmp/xyz.csv`.
Its 66,936 data rows include global logical time, movement, phase, progress,
axis position, velocity, acceleration and jerk. Blank trapezoidal jerk
preserves the distinction from zero. The first two blocks are collinear.
The third is a 1 mm return. S-curve continuous/stop durations were
5.459573002/6.006147800 s, versus 5.195250422/5.630153011 s for trapezoidal
motion. The moving junction carries 45 mm/s.

```rust
use boundless_sdk::prelude::*;
use boundless_standard::{ForwardBackwardLookAhead, SCurveMotionLaw, TimedMovementPrimitive};

let plan = MotionPlanner::new().plan_sequence(
    &blocks, &limits, &SCurveMotionLaw, &ForwardBackwardLookAhead,
)?;
let speeds = plan.boundary_velocities();
TimedMovementPrimitive::enqueue_plan(&mut executor, &plan)?;
executor.start()?;
```

The example switches the law argument to TrapezoidalProfileGenerator and
explicitly omits the jerk requirement only for that comparison. It reuses
the same axes, geometry, feeds, other limits, strategies and executor.
Retaining a finite jerk requirement would correctly reject that switch.

Core owns the generic planner, projection, MotionLaw, MotionProfile,
MotionBoundary and execution. The SDK re-exports these contracts. Standard
owns SCurveMotionLaw, SCurveProfile, the trapezoid and the two strategies.
No dependencies or existing required methods changed. External velocity-only
laws inherit `guarantees_zero_boundary_acceleration() == false`. Opting in
requires reporting Some(0) at both ends of every generated profile, even
when requests omit acceleration. The planner checks that promise. Missing
derivatives fail the check. Nonzero acceleration requests remain unsupported.
The [external SDK test](crates/boundless-sdk/tests/zero_acceleration.rs)
supplies an independent law, profile and strategy. No migration is required.

## Mathematics and numerical contract

For normalized speed change d, use the signed direction to select the
acceleration magnitude A or braking magnitude B. With jerk magnitude J, a
ramp of length r and hold h give speed change Jr(r+h). The largest admissible
acceleration at local time t in a transition of length T is bounded by the
minimum of Jt, the directional cap and J(T−t). Integrating that envelope
gives the fastest symmetric transition. Below A²/J use r=√(d/J), h=0.
Above it use r=A/J, h=d/A−r. Replace A by B for braking. Symmetry gives
distance (entry+exit)(2r+h)/2. This is the direct monotone transition
distance. A dip can use less distance.

A rising peak increases both transition distances. Take the cap when it fits
or bisect the feasible peak and fill the remaining area by cruising.
Rest-to-rest dilation scales derivatives by successive inverse powers of
the time scale. For moving pins the fixed-duration area is transition area
plus plateau speed times spare time. Lowering a peak with fixed ramp times
makes area affine. The fallback solves for a new peak, splits coasts around
one direct change or searches a lower plateau, including a separate deep
dip branch. A zero-speed crossing is handled before division by a tiny speed.
Ordered binary64 brackets take at most 63 halvings. Every candidate must
pass analytical checks. No global optimum is asserted.

Seven fixed slots store cumulative times and cubic anchors. Evaluating a
release backwards from its known end avoids cancellation near a stop.
Acceleration varies linearly, so its extrema occur at phase ends. Speed
is monotone within each signed transition. Jerk is constant per phase and
right-sided at joins, left-sided at the terminal instant. Sampling performs
no iteration over roots and allocates nothing. Area and join error are
limited to 64 binary64 epsilons of unit progress. Time and derivative checks
use relative scales. A near-grid pure transition allows eight epsilons of
relative time and unit-area noise before rechecking the fit. Cap conversions
allow eight adjacent floating-point values. An unavailable limit, impossible
grid fit or unrepresentable duration yields a structured error.

The existing backward/forward passes use a conservative maximum direct
distance over all slower speeds from the known speed to the candidate v.
For speed gap z the distance is (v−z/2)T(z). Its maximum is at 2v/3 or
v−A²/(2J), clipped to the interval according to the active regime.
Increasing the known speed shrinks this interval. Increasing v enlarges it
and increases distance. Adding the monotone grid reserve preserves these
properties. The backward pass limits braking and the forward pass limits
acceleration. If the forward pass lowers a junction it still admits at least
the entry speed of that segment. The full reserve proof, quantization
equations and switching policy are in the [law contract](.agents/docs/s-curve.md).

For affine displacement Δ, each configured moving-axis limit divided by
|Δ| contributes to the minimum normalized cap, with feed divided by path
length also bounding speed. Axis derivatives multiply the shared derivatives
by signed Δ. Stationary axes impose no bound. Acceleration and deceleration
describe increasing and decreasing travel speed. Mixed-unit metrics retain
their existing requirements. TimedMovement::axis_jerk_at returns unavailable
for missing jerk, unrepresentable products and nonlinear paths.

## Reference results

Times are seconds. Speeds, acceleration and jerk use mm and seconds. Phase
lists include empty slots. Maxima are rounded observations at phase ends
and interiors, supplemented by independent analytical extrema checks.
All S-curve boundary accelerations are zero. The maxima columns give speed,
positive acceleration, braking magnitude and absolute jerk in that order.

| Case | Entry → exit | Phase times | Total | Maxima |
|---|---|---|---:|---|
| A, 100 mm | 0 → 0 | .1 .4 .1 1.4 .1 .4 .1 | 2.6 | 50 / 100 / 100 / 1000 |
| B, 1 mm | 0 → 0 | .07937005275 0 .07937005275 0 .07937005275 0 .07937005275 | .317480211 | 6.299605 / 79.370052 / 79.370052 / 999.999994 |
| C, 100 mm | 20 → 40 | .1 .685615759 .1 2.792e-10 .1 .485615759 .1 | 1.571231518 | 98.561576 / 100 / 100 / 1000 |
| E, XYZ, X component | 0 → 0 | .1 .673173797 .1 0 .125 .493539038 .125 | 1.616712835 | 123.707807 / 160 / 200 / 1600 |
| G, open 100 mm | 20 → 15 | .2 0 .2 1.134375 .2 .025 .2 | 1.959375 | 60 / 200 / 200 / 1000 |

A uses 15 mm on each transition and 70 mm in cruise. B follows
4∛(1/2000) before grid dilation. C uses V=100, A=B=100 and J=1000.
With normalized peak p, summing the saturated areas gives p²+0.1p−1.07=0.
The continuous time is 2p−0.4. The 5 mm request fails because the direct
change already needs 9 mm and a deeper dip cannot fit either.

### D. Three connected feeds

The feeds 6000, 3000 and 4800 mm/min become 100, 50 and 80 mm/s.
For each peak, subtract the two mean-speed transition distances from
100 mm and divide by peak speed for cruise. In the last continuous
S-curve block the first change takes 2√(30/1000) s and braking takes
0.6 s. The resulting continuous time rounds up to 1.614951906 s.
Trapezoid phases are acceleration, cruise and braking. Their one-sided
endpoint accelerations are +200 and −200 except for the uniform middle
block, where both are zero. Jerk is undefined at acceleration jumps.

| Law and strategy | Speeds | Block 1 phases | Block 2 phases | Block 3 phases | Total |
|---|---|---|---|---|---:|
| Trapezoid stop | 0 0 0 0 | .5 .5 .5 | .25 1.75 .25 | .4 .85 .4 | 5.4 |
| Trapezoid continuous | 0 50 50 0 | .5 .5625 .25 | 0 2 0 | .15 .928125 .4 | 4.790625 |
| S-curve stop | 0 0 0 0 | .2 .3 .2 .3 .2 .3 .2 | .2 .05 .2 1.55 .2 .05 .2 | .2 .2 .2 .65 .2 .2 .2 | 6 |
| S-curve continuous | 0 50 50 0 | .2 .3 .2 .3125 .2 .05 .2 | 0 0 0 2 0 0 0 | .173205081 0 .173205081 .668541744 .2 .2 .2 | 5.077451906 |

All four runs reach 100 mm/s, 200 mm/s² acceleration and braking.
Both S-curve runs reach 1000 mm/s³. The uniform middle block has zero
acceleration. The last continuous S-curve block peaks at 173.205080 mm/s²
while accelerating. The [four-plan test](crates/boundless-standard/tests/s_curve_planning/scenarios.rs)
asserts actual integer durations and junction speeds.

### E through H

E uses displacements 100, 50 and 25. X/Y/Z limits (V,A,B,J) are
(200,300,250,2000), (100,80,120,800) and (50,40,50,400).
The shared projected tuple is (2,1.6,2,16). Y and Z constrain acceleration
and jerk, Z constrains braking. Y maxima are 61.853904 / 80 / 100 / 800,
Z maxima are 30.926952 / 40 / 50 / 400. Each position was checked against
its displacement times progress at 4,001 timestamps.

F selected 0, 0, 80, 0, 0, 0 mm/s. The explicit stop, reversal and
right-angle turn each have zero speed on both sides. The five blocks
take 1.225, .925, .925, .934846923 and 1.225 s. The first and last use
(.2 .2 .2 .025 .2 .2 .2). The connected pair uses (.2 .2 .2 .325 0 0 0)
and its time reverse. The 25 mm return uses (.2 .067423461 .2 0 .2
.067423461 .2) and reaches 53.484692 mm/s. Overall maxima are
80 / 200 / 200 / 1000. A separate oblique turn from (50,0) toward
(80,40) also stopped at zero speed and acceleration.

G preserves the requested explicit zero accelerations and both speeds.
Conversion to a closed execution plan returns OpenBoundary. Requesting
3 mm/s² returns UnsupportedBoundaryAcceleration. H uses a 0.1 mm circular
blend tolerance on a right angle. Planning returns
`ProfileError::UnsupportedConstraint { parameter: "jerk" }` before execution.

## Release measurements

macOS 27.2.1, aarch64-apple-darwin, 12 logical processors, Rust 1.99.0.
These are local smoke runs with --worktree --no-save, including uncommitted
work at measurement time. The baseline was measured before implementation
on 481f7c4. These observations are unsuitable for hard real-time guarantees
or a historical regression threshold. The timer resolution was 41 ns with
about 27 ns read overhead. A zero median means below timer resolution.
Use batched throughput for small operations. A dash means unavailable.
Large plans have one latency sample and no meaningful tail distribution.
Allocation columns are maximum counts and bytes per operation from a
separate allocation pass. The [methodology](.agents/docs/benchmarking.md#jerk-limited-workloads)
gives the commands. Temporary parameter variants supplied the block and
axis sweeps. The 100-block named continuous and exact-stop rows use XYZ.

| Case | n | Median ns | p99 ns | Max ns | Alloc | Bytes | Ops/s |
|---|---:|---:|---:|---:|---:|---:|---:|
| execution_tick | 5 | 333 | — | 334 | 6 | 198 | 3156566 |
| execution_transition | 5 | 667 | — | 1042 | 14 | 666 | 1538935 |
| generation_full | 1000 | 166 | 167 | 209 | 1 | 416 | 6332481 |
| generation_nonzero | 1000 | 166 | 167 | 292 | 1 | 416 | 6349166 |
| generation_quantized | 1000 | 167 | 208 | 250 | 1 | 416 | 6258096 |
| generation_reduced | 1000 | 125 | 167 | 209 | 1 | 416 | 6823982 |
| generation_rest_trapezoidal | 1000 | 42 | 84 | 84 | 1 | 120 | 21978022 |
| generation_short | 1000 | 1416 | 1541 | 1583 | 1 | 416 | 686931 |
| plan_continuous | 5 | 267917 | — | 268625 | 705 | 96816 | 3732 |
| plan_exact_stop | 5 | 177750 | — | 179500 | 705 | 96816 | 5634 |
| reach_at_cap | 1000 | 0 | 42 | 84 | 0 | 0 | 97172286 |
| reach_backward | 1000 | 1459 | 1542 | 1584 | 0 | 0 | 678081 |
| reach_forward | 1000 | 1458 | 1584 | 1625 | 0 | 0 | 682226 |
| reach_forward_trapezoidal | 1000 | 41 | 42 | 42 | 0 | 0 | 74085050 |
| sample_acceleration | 1000 | 0 | 42 | 42 | 0 | 0 | 137912012 |
| sample_jerk | 1000 | 41 | 42 | 84 | 0 | 0 | 141203050 |
| sample_phase_boundary | 1000 | 41 | 42 | 83 | 0 | 0 | 68965517 |
| sample_position | 1000 | 0 | 42 | 84 | 0 | 0 | 148148148 |
| sample_velocity | 1000 | 0 | 42 | 125 | 0 | 0 | 153869826 |
| continuous_s_curve_12axis_1000 | 1 | 2945208 | — | 2945208 | 9005 | 1448016 | 326 |
| continuous_s_curve_3axis_1000 | 1 | 2620875 | — | 2620875 | 7005 | 968016 | 381 |
| continuous_s_curve_6axis_1000 | 1 | 2762458 | — | 2762458 | 8005 | 1128016 | 363 |
| continuous_trapezoidal_12axis_1000 | 1 | 1736917 | — | 1736917 | 9005 | 1152016 | 573 |
| continuous_trapezoidal_1axis_1000 | 1 | 1222916 | — | 1222916 | 7005 | 608016 | 806 |
| continuous_trapezoidal_3axis_1000 | 1 | 1315875 | — | 1315875 | 7005 | 672016 | 764 |
| continuous_trapezoidal_6axis_1000 | 1 | 1423667 | — | 1423667 | 8005 | 832016 | 693 |
| plan_exact_stop_100000_1 | 1 | 182345209 | — | 182345209 | 700005 | 90400016 | 6 |
| plan_exact_stop_10000_1 | 1 | 17504167 | — | 17504167 | 70005 | 9040016 | 57 |
| plan_exact_stop_1000_1 | 1 | 1748250 | — | 1748250 | 7005 | 904016 | 581 |
| plan_exact_stop_10_1 | 1 | 17959 | — | 17959 | 75 | 9056 | 56338 |
| plan_forward_backward_100000_1 | 1 | 265583209 | — | 265583209 | 700005 | 90400016 | 4 |
| plan_forward_backward_10000_1 | 1 | 26802375 | — | 26802375 | 70005 | 9040016 | 38 |
| plan_forward_backward_1000_1 | 1 | 2661625 | — | 2661625 | 7005 | 904016 | 377 |
| plan_forward_backward_10_1 | 1 | 45166 | — | 45166 | 75 | 9056 | 22346 |
| s_curve_exact_stop_1axis_100 | 1 | 175917 | — | 175917 | 705 | 90416 | 5693 |
| s_curve_forward_backward_1axis_100 | 1 | 321750 | — | 321750 | 705 | 90416 | 2876 |
| s_curve_reach_forward_fast | 1000 | 1459 | 1584 | 1625 | 0 | 0 | 684306 |
| s_curve_reach_forward_slow | 1000 | 1458 | 1834 | 13083 | 0 | 0 | 667835 |

One boxed S-curve occupies 416 requested bytes versus 120 for a trapezoid.
The 296-byte difference accounts for 29.6 MB at 100,000 blocks. The
ordinary executor tick and junction crossing retain their existing six
and fourteen allocations. Scalar sampling and reachability allocate zero.
The short no-cruise root costs about 8.5 times the full capped case by
median. For 100,000 blocks the S-curve takes 182 ms at exact stop and
266 ms with propagation, versus 40 and 137 ms for the final trapezoid.
Most of this extra cost is in generation and directional searches.
These are planning costs. Execution fixtures are built and queued before
timing. Three to twelve axes increased the 1,000-block continuous S-curve
observation from 2.62 to 2.95 ms.

### Existing trapezoidal workloads before and after

Each timing cell shows median / p99 / observed maximum in ns. The existing
sequence definitions report one sample except the ten steady ticks.
Generation, acceleration sampling and steady cruise use 1,000 observations
for the separate profile and execution workloads. Allocation figures are
per operation. A single sample can reflect setup noise or a scheduler
interruption. The baseline and final runs were separate local sessions.

| Existing case | Before | After | Before alloc / bytes | After alloc / bytes |
|---|---:|---:|---:|---:|
| steady_trapezoidal_cruise_3 | 416 / 500 / 12416 | 291 / 334 / 375 | 6 / 198 | 6 / 198 |
| execution_steady_10_3 | 541 / — / 1917 | 292 / — / 583 | 6 / 198 | 6 / 198 |
| execution_transition_10_3 | 2750 / — / 2750 | 2791 / — / 2791 | 14 / 666 | 14 / 666 |
| generate_nonzero | 5208 / — / 5208 | 3375 / — / 3375 | 1 / 120 | 1 / 120 |
| plan_baseline_1_3 | 14000 / — / 14000 | 18708 / — / 18708 | 7 / 328 | 7 / 328 |
| plan_exact_stop_100000_1 | 61959209 / — / 61959209 | 39964917 / — / 39964917 | 700005 / 60800016 | 700005 / 60800016 |
| plan_exact_stop_10000_1 | 9102833 / — / 9102833 | 3597916 / — / 3597916 | 70005 / 6080016 | 70005 / 6080016 |
| plan_exact_stop_1000_1 | 589750 / — / 589750 | 369958 / — / 369958 | 7005 / 608016 | 7005 / 608016 |
| plan_exact_stop_100_1 | 74166 / — / 74166 | 45042 / — / 45042 | 705 / 60816 | 705 / 60816 |
| plan_exact_stop_10_1 | 28833 / — / 28833 | 15042 / — / 15042 | 75 / 6096 | 75 / 6096 |
| plan_forward_backward_100000_1 | 217048750 / — / 217048750 | 136602458 / — / 136602458 | 700005 / 60800016 | 700005 / 60800016 |
| plan_forward_backward_10000_1 | 18890416 / — / 18890416 | 12982750 / — / 12982750 | 70005 / 6080016 | 70005 / 6080016 |
| plan_forward_backward_1000_1 | 1931042 / — / 1931042 | 1350458 / — / 1350458 | 7005 / 608016 | 7005 / 608016 |
| plan_forward_backward_1000_12 | 2712708 / — / 2712708 | 1810291 / — / 1810291 | 9005 / 1152016 | 9005 / 1152016 |
| plan_forward_backward_1000_3 | 2005958 / — / 2005958 | 1390167 / — / 1390167 | 7005 / 672016 | 7005 / 672016 |
| plan_forward_backward_1000_6 | 2222333 / — / 2222333 | 1494291 / — / 1494291 | 8005 / 832016 | 8005 / 832016 |
| plan_forward_backward_100_1 | 221500 / — / 221500 | 147209 / — / 147209 | 705 / 60816 | 705 / 60816 |
| plan_forward_backward_10_1 | 34334 / — / 34334 | 23666 / — / 23666 | 75 / 6096 | 75 / 6096 |
| trapezoidal_accel | 41 / 42 / 208 | 0 / 42 / 42 | 0 / 0 | 0 / 0 |
| boundless-trapezoidal-generate | 83 / 84 / 125 | 42 / 84 / 208 | 1 / 120 | 1 / 120 |

The one-block planning observation rose from 14.0 to 18.7 µs and the
single transition tick from 2.75 to 2.79 µs. The longer batch observations
decreased. No existing allocation count or requested size changed. These
short smoke runs cannot isolate a systematic speed change. The matched
trapezoid reachability comparison uses a new workload ID, so the table
compares laws on the final implementation for that operation.

## Independent work and integration

The runtime offered Luna and Sol. Terra was unavailable. The investigation
used separate instances for mathematical derivation, planning architecture,
quantization counterexamples, baseline and planning tests, and benchmark
implementation. Luna covered transition math, numerical references,
execution and planning scenarios. Sol covered the architecture investigation
and finite-duration fitting. Separate work covered analytical integration
tests, workload registration, measurement definitions and documentation.
The initial agents encountered a usage limit. A second round completed
independent reachability and fitting reviews, signed-axis tests, documentation
and benchmark variants. I owned the shared capability, final phase storage,
reachability implementation, integration, regression fixes, simulation,
measurements and final verification.

The planner review checked the monotone envelope and propagation of zero
pins. The fitting review independently constructed a family with speeds
x² and y² and jerk (x³+y³)². Two triangular transitions through zero have
exactly unit area. Before correction, one ulp caused rejections or a
four-second spurious cruise. The review also exposed a vanishing A/J ramp.
The minimized cases now run in [the seeded and numerical tests](crates/boundless-standard/tests/s_curve_math/properties.rs).
After the fixes I reran the independent probes. All 4,250 dyadic cases
matched the first grid duration. A separate 30,000-case search found
no strict earlier or rejected feasible witness through 128 ns. This is
bounded evidence. An additional 59 ms regression covers direct-transition
roundoff in both directions. The original C reference used rounded decimal
constants and was replaced by the quadratic above.

## Verification

The starting workspace run passed 588 tests with one ignored. Final checks
on the implementation passed as follows.

| Command | Outcome |
|---|---|
| `cargo fmt --all -- --check` | Clean |
| `cargo clippy --workspace --all-targets -- -D warnings` | Clean |
| `cargo test --workspace` | 629 passed, one ignored |
| `cargo check --workspace --all-targets --all-features --locked` | Passed |
| `cargo clippy --workspace --all-targets --all-features --locked -- -D warnings` | Passed |
| `cargo test --workspace --all-targets --all-features --locked` | 627 passed, one ignored |
| `cargo test --workspace --doc --all-features --locked` | Two passed |
| `cargo build --workspace --all-features --locked` | Passed |
| `cargo test -p boundless-standard --lib --test s_curve_math --test s_curve_planning` | 53 passed, including 2,000 seeded physical cases, asymmetric reach, protected execution, pause/resume and 1,000 connected blocks |
| `cargo test -p boundless-sdk --test zero_acceleration --test sequence_extensions` | 13 passed |
| `cargo test --release -p boundless-standard --test cam_stress -- --include-ignored --nocapture --test-threads=1` | Both passed, including 100,000 blocks |
| `cargo test -p boundless-benchmark` | 105 passed |
| `cargo build --release -p boundless-benchmark` and `cargo run --release -p boundless-benchmark -- list` | Passed, 278 local definitions including existing untracked inputs |
| `cargo run --release -p boundless-benchmark -- run --profile smoke --worktree --no-save` | Passed during integration. Final targeted runs measured all 38 timing and 38 allocation cases plus 20 existing workloads |
| `cargo run -p boundless-sim --example contour_comparison` and `s_curve_comparison` | Both passed. Verified row count, zero boundary acceleration and blank trapezoid jerk |
| `cargo run -p boundless-cli -- simulate linear --axes X,Y,Z --from 0,0,0 --to 10,20,30 --duration-ms 2000 --cycle-us 1000 --output /tmp/sc-linear.csv` | 2,001 samples, origin through XYZ 10/20/30 at 2 s |

The simulation examples feed_programming, mixed_programming, rotary_feed,
sequential_movements, custom_path and multidimensional_axes ran in a
temporary output directory. Checked trace counts, zero stationary velocity,
degree units, unavailable custom derivatives and five-axis midpoint.
Cargo still reports the pre-existing profiled_linear_movement example name
collision between crates. Package-specific example runs avoid that ambiguity.

## Git and limitations

Local main started at
`481f7c4c6834092d38c347d8de212e9253e07fae66de502fee44a8df3861ccdd`.
The implementation history is f0b2bc7 (core and SDK), f8d0ad6 (standard),
bb159aa (invariants and execution), 0b31dd2 (simulation), 4d4acd6
(benchmark workloads and authored source definitions) and 1df8bed
(oblique turns), followed by the documentation commit containing this
report. The 90 initial untracked status entries belong to existing local
work, including viewer files and kinematics definitions. Generated scaling
variants, measurements and traces stayed outside the commits. No push.

Zero acceleration at every temporal join can slow short CAM sequences.
Nonzero acceleration pins and acceleration-state optimization are deferred.
The conservative propagation reserve can exclude otherwise feasible pairs.
Very long durations can alias neighboring ticks in binary64, and extreme
inputs can produce structured failures. Finite normalized jerk does not
certify curved physical motion. At nonzero speed a curvature jump causes
an acceleration jump even with tangent continuity. Future work requires
curvature-continuous joins and conservative third geometric derivative
bounds. Pause remains logical. Hardware scheduling, physical feed hold
and controlled stopping remain outside this implementation.
