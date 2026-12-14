# Incremental adaptive streaming look-ahead

14 December 2026 · Boundless · affine exact paths

## What changed

A host can feed resolved blocks into a bounded, single-threaded session while
one prepared executor follows an already fitted continuation to rest. The
session can replace the revisable suffix between interpolation calls. The
active movement never changes. The [host contract](.agents/docs/streaming.md)
and [runnable simulation](crates/boundless-sim/examples/streaming.rs) cover
startup, backpressure, temporary starvation, synchronization and final drain.

The measurements below show three practical trade-offs.

- With 10,000 three-axis S-curve blocks, a 64-block window and groups of eight,
  adaptive planning took **74.75 ms** versus **246.62 ms** for repeated finite
  planning. First publication took **92 µs**. A single offline plan still took
  only **28.04 ms** median, with the entire input already available.
- With overlapping windows of 64, eight-block admission and trapezoidal
  motion, retained requested heap peaked at **71,926 bytes** at every tested
  program size from 1,000 through 1,000,000. The benchmark generated input by
  index. Every measured prepared streaming tick had zero heap traffic.
- A short horizon can cost substantial travel time. The 16-block adaptive
  long-range fixture took **4.52 times** the unrestricted trapezoidal batch
  duration. Prefix certification is conditional. No timing here establishes
  a worst-case execution time or physical machine safety.

## Baseline and architecture

The starting revision was
`41719ecea6c6c5feed7e6240f952458b49e3e1b38f89ba73072c7f321fea3900`.
Before the production changes, the existing worker measured the finite planner
and the offline example ran against the original sources. The original source
was also rebuilt separately for paired checks. The archived batch example uses
only the pre-existing SDK. No comparison depends on calling new streaming APIs
on an old revision.

The original `MotionPlanner` accepted a complete sequence of `MotionBlock`s.
It measured geometry, projected constraints, computed physical caps, ran the
strategy, fitted every profile and assembled a `MotionPlan` with cumulative
times. `MotionBoundary` required endpoint velocities. Open `MotionFragment`s
were planning results. The standard forward/backward pass clipped both sides
of each segment to the law domain and used the selected law in both directions.
Exact stop assigned zero throughout. The finite pipeline already did linear
work for one offline job. Repeating it on overlapping windows discarded the
geometry, domain, backward state and fits at each append. Jerk-limited
reachability includes a bounded search and complete S-curve fitting adds
phase construction and quantization. Retaining full plans would also retain
cold geometry, cumulative timing and unrelated profiles.

`PrimitiveQueue` owned boxed primitives with increasing IDs and protected
groups. Prepared execution captured pending names, reserved events, proposals
and retirements, and deferred destruction. Normal queue mutation invalidated
that preparation. Clearing and re-enqueuing the plan would lose identities,
break preparation and risk disconnecting active motion from its stopping suffix.

The implementation keeps these responsibilities in the existing crates.

| Subsystem | Role |
| --- | --- |
| [Core planning stages](crates/boundless-core/src/motion/planning/stages.rs) | Share connectivity, measurement, projection, local restrictions, junction analysis, normalized fitting and realized endpoint validation with finite planning. |
| [Core stream](crates/boundless-core/src/motion/planning/streaming) | Own admission, bounded rings, selection, counters, policy calls, staging, publication and retirement. |
| [Standard propagation](crates/boundless-standard/src/streaming/propagation.rs) | Maintain independent backward and forward state, prove barriers and implement incremental exact stops. |
| [Law contracts](crates/boundless-core/src/motion/planning/look_ahead.rs) | Share physical conversion, domain and directional operations. Default extensions decline reuse and proofs. |
| [Core execution](crates/boundless-core/src/motion/execution) | Stage ungrouped suffixes, keep prepared names synchronized and run ordinary timed playback through the existing executor. |
| SDK and standard policies | Re-export extension contracts, provide `FixedWindow` and `AdaptiveWindow`, and leave host scheduling outside the kernel. |

There is no second executor, new crate, internal parallelism, explicit SIMD,
architecture-specific planner branch or change of scalar type. Batch remains
available as an independent traversal of the same mathematical operations.
The standard strategy is selected once per session through the extension
contract. No core check depends on the concrete strategy or law type.

## State, admission and service

Let W be the configured capacity and D the axis count. Session configuration,
including law behavior, limits, metric, coordinate space and strategy, must
remain immutable. Each accepted source has a unique, checked, increasing u64
ID. The current base follows from the next ID and outstanding count. Membership
in that source slot implies identical geometry, measured length, projection,
feed and law configuration. No ID is used as a global cache key.

The block ring holds cold geometry and feed. Measured `PlanningSegment`s hold
length and projected constraints. Compact numeric storage holds the raw caps,
the independent selected speeds and a standard entry of three f64 values
(domain, clipped cap and backward speed). The hot traversal still reads
projected constraints when invoking a law. It does not walk fitted profiles
or diagnostics. Only the mutable window needs directional state. The accepted
ring stores primitive IDs, both requested speeds, realized normalized
derivatives, the fitted movement and its cumulative end time. One preceding
source remains available after retirement for the next splice.

`push` checks the slot, state, affine geometry, position, dimensions, unit and
adjacent junction. It prepares the new block once and replaces the provisional
terminal cap with a connected cap when appropriate. No velocity sweep or fit
occurs on push. Ring-end bookkeeping is O(1), with O(D) ordinary geometry
work. The input is moved by value. Check capacity first or retain the source
upstream for retry. A failed admission consumes no ID.

`update` first reclaims and pins execution, then selects the mutable velocities
without fitting. Multiple pushes move the terminal condition once per update.
`stage` fits only when publication is due. Repeated staging of the same live
candidate is idempotent. A rejected generation may require restaging.
`publish` applies a single-use candidate. `service` combines these last two
calls. No-change service still reclaims completed resources. Calls use logical
time, with no background producer, implicit sleep or wall-clock delay.

`FixedWindow` counts newly admitted blocks. `AdaptiveWindow` requests motion
at or below the commitment horizon, coalesces a full buffer when new work is
at least as numerous as published work, and below the target considers proof
coverage and the sum of new lengths divided by local speeds. That estimate
omits acceleration, jerk and stops. Only already fitted remaining duration is
exact. The policy freezes complete movements covering the commit horizon.
A full buffer with no executable motion forces a publication attempt. So do
starvation, synchronization and permanent closure with unpublished work.
The host must call service and reclaim, signal absence of input and handle
errors. A synchronization barrier requires a drain and explicit resume.
Queue completion alone says nothing about permanent input closure.

## Incremental recurrence and equivalence

Number mutable segments from 0 to n−1. Use physical speeds. Let Cᵢ be
the geometric and feed cap at boundary i clipped to every incident law domain.
The initial required pin is p. The known terminal speed is zero. Let Eᵢ(x)
be the shared `reachable_entry` conversion for segment i at exit x and Xᵢ(x)
the corresponding `reachable_exit` operation. The finite reference computes

```text
B[n] = 0
B[i] = min(C[i], E[i](B[i+1]))       for i descending
require B[0] = p
F[0] = p
F[i+1] = min(B[i+1], X[i](F[i]))     for i ascending
```

A newly appended segment supplies its domain and the adjoining clipped cap.
The old terminal is now an interior boundary. The reverse sweep recomputes
from the new tail through the newly affected entries. At the first previously
retained entry with the same represented B value, every earlier unchanged
segment has the same successor input as before. Induction therefore permits
stopping there. A changed head pin is handled separately, even on early exit.
A lower pin within the stored backward bound clips exactly. If raising the
pin could expose a previously clipped answer, the head bound is recomputed.

The forward sweep starts one segment before the earliest affected backward
boundary. If the head changed, it starts there first. Once an unchanged
forward output is reached in the clean gap it can jump to the dirty suffix.
The suffix is evaluated through the new tail. Both passes assign freshly
computed values. Comparing `to_bits()` avoids an approximate fixed point.
Appending can raise a speed when the former stop is released. Activation of
an older published stop can lower a speculative selection. A failed selector
clears the selection and forces a reset on retry.

This argument uses equal inputs to deterministic functions, independent of
monotonicity. For successful calls it gives the same represented velocities as
a fresh finite solve **with the same pin, blocks and terminal condition**.
Cost is proportional to the new and affected region including the dirty
suffix, with O(W) selection in the worst case. A custom finite strategy can
require linearization and full-window work. Its own complexity remains its
responsibility. Standard incremental removal drains only the ring prefix.

## Stable prefix proof

An unknown extension can impose a stop, a lower feed or a corner at the
present tail. For successful extensions its backward speed there is in
[0,U], where U is the last local cap clipped to its domain, or zero at an
explicit stop. U is an upper bound. Requiring it as an exact terminal speed
could make an otherwise feasible problem fail.

If represented directional maps were nondecreasing throughout their domains,
propagating lower and upper terminal envelopes through minima would bound
all backward values by induction. A fixed initial pin and nondecreasing
forward maps would then bound the forward outputs. Equality of both inputs
to a segment would be sufficient. Rounded reserves, grid clipping and binary
search decisions complicate such a global monotonicity claim. This
implementation uses a narrower sufficient proof that also applies where that
claim is unresolved.

For a segment j let Lⱼ bound every successful Eⱼ(x) from below over its domain.
If Cⱼ ≤ Lⱼ then **every** successor, including both extreme envelopes, yields
Bⱼ = Cⱼ. A zero cap qualifies independently. The entire backward prefix now
has identical inputs, and the same pin gives identical forward outputs through
boundary j. This proves segments [0,j), excluding segment j whose exit can
still vary. A mandatory terminal stop proves the entire known window. The
furthest such barrier is retained, shifted on removal and reset on rebuild.
Exact-stop selection proves all its zeros for deterministic laws. No second
planner, optimistic profile, extra per-segment envelope array or empirical
stability streak is needed. A valid but weaker proof can miss stable segments.

### Represented lower bounds

- **Trapezoid.** In normalized units let G be the grid cap and A the braking
  limit. The reserve uses the shared operation order for 2q v³/A with
  q = 1 ns and v ≤ G. Evaluating it at G bounds the actual reserve from
  above. For a finite reserve R in [0,1), the second leg
  √2 √A √(1−R) bounds the actual second leg from below. Successful reachability
  checks that the returned hypotenuse is at least its second leg. Clipping
  the floor and answer to G preserves order, including the direct cap branch.
  An invalid proof returns zero.
- **S-curve.** At grid cap G the tested gap z is in [0,G]. In the actual
  transition calculation the ramp is at most r = max(A/J, MIN_POSITIVE)
  and the hold is at most G/A. The distance coefficient G−z/2 is at most G.
  The implementation widens the products and sums for G(2r+G/A) with
  `next_up`, adds the identical computed G × reserve_time(G), and widens
  the final sum. A finite result ≤ 1 proves the direct cap test for every
  legal exit, so the floor is G. Otherwise it is zero. This argument does
  not depend on global monotonicity of the binary search.
- **Units and rounding.** The same positive measured length converts bounds
  and reachable results. Multiplication saturated to the largest finite f64
  is order preserving. The one-step downward correction when division back
  would exceed the input cannot invert distinct rounded products. At equal
  products increasing the input can only remove the correction. Failed
  conversions provide no positive proof. Moving components cannot silently
  round to zero.

Unchanged source inputs and **both** selected speeds reproduce the same
deterministic fit, duration quantization and endpoint derivatives. The
S-curve contract additionally requires exact zero one-sided acceleration.
The trapezoidal law permits acceleration jumps. No nonzero acceleration
state or general jerk-continuous join is asserted. A proof assumes successful
future fits under the same fixed initial state. It cannot certify a different
history after a conservative commitment. It never authorizes publication by
itself. The standard laws and the independent review agreed on these bounds.
Global binary64 monotonicity and a tighter general S-curve floor remain open.

## Executable continuation and failure model

1. Reclamation observes completed entries and the active identity, then freezes
   their **published** exits plus the policy horizon. A speculative solution
   cannot advance the accepted proof count or change the execution pin.
   Retired entries release their source slots outside the tick.
2. Staging preserves the longest unchanged published prefix. Both boundary
   inputs are compared by bit pattern within the immutable source slot.
   Unchanged later fits can share their `Rc<TimedMovement>` even when their
   queue identities must be renewed after the first changed slot. A law
   without deterministic reuse refits the revisable portion. Cumulative
   end times are checked after any change in duration.
3. Before publication the candidate verifies represented positions, the
   physical pin, post-quantization derivatives, signed velocity vectors
   and the final zero speed. A moving affine component must remain nonzero.
   Normal products use the existing relative junction budget, subnormal
   affine products require exact agreement. Earlier tangent, unit and axis
   checks remain in force. Both batch and streaming now perform this check
   on affine joins. A previous zero exit and a validated zero entry give
   zero vectors. Any promised endpoint acceleration is checked on both fits.
4. Only one private candidate can exist. A push, signal, tick or pin change
   revokes it. Publication checks the committed offset, first replaced source,
   total source extent, active ID and pending count. Exclusive ownership and
   append-only source order fix all intermediate identities, axis definitions
   and metric. There is no import path for a foreign candidate. The executor
   rejects faulted or unprepared states and protected suffixes.
5. The transaction preflights IDs and storage for the queue, names, movement
   references, displaced entries and identifiers. It stages the replacement
   entries before removing old ones. The prepared name deque and pre-reserved
   publication ring are then updated without any further reservation.
   Displaced entries retain their last profile references until metadata
   agrees. Retained IDs and active elapsed time survive. Only an idle or
   completed executor is started. Paused execution stays paused.
6. The ordinary prepared executor handles activation, proposals, validators,
   logical time and events. It uses shared `ExecutionContext::advance_movement`
   for both borrowed and stream-owned timed motion. A tick invalidates pending
   work with a flag. It never fits, drops a candidate, traverses the planning
   window or takes a lock. The caller handles bounded outcomes and reclaims
   between calls. Ordinary public queue mutation still invalidates preparation.

A returned admission, selection, fitting, splice, stale-generation, ID or
reservation error leaves the previous executable continuation available.
A bad admitted block is retained for retry. There is no edit or skip command
for a permanently invalid pending source. The host can drain the accepted
stop and reconstruct a session. A runtime validator fault is terminal and
can prevent reaching that stop. The stopping invariant describes the accepted
mathematical plan under its configured law. It provides no hardware guarantee.

The rollback guarantee covers **recoverable errors**. Stable Rust's ordinary
`Box::new`, `Rc::new`, cloning and user-provided generators can abort on
process-wide allocation failure. Explicit container reservations use
fallible allocation. A test injects a null reservation result before swap,
checks the old stop and checks the next ID on retry. General recovery from
allocator aborts, panics or arbitrary extension misbehavior is unsupported.
A host requiring process-level OOM survival needs an end-to-end fallible
profile, geometry and primitive allocation contract.

### Resource bounds

The session bounds outstanding sources by W, with W+1 boundary slots.
At most W accepted movements and one candidate of at most W fits coexist.
Staging may temporarily hold O(W) additional IDs, references, boxed queue
entries, names and displaced entries. The old suffix stays live through the
swap. Retirement has a separate configured count and prepared workspace
dimensions follow the axis count and event/proposal capacities. Standard
profiles have bounded size. For these laws the retained and temporary storage
is O(WD) plus the configured executor workspace, a preceding block and fixed
metadata. VecDeque growth can reserve slack. W is a logical limit rather
than an exact byte budget. No program-length list or execution log is kept.
Further bounds on custom metrics, strategies, validators and profiles are
obligations of those extensions. The stream is exclusively owned and uses
single-threaded reference counting. Concurrent publication is deferred.

## Measurements

### Method and reproduction

[Build and run instructions](crates/boundless-benchmark/examples/streaming_compare/README.md)
include an archived baseline, the two release examples, matrix runner and
CSV reconstruction. [Batch observations](testing/benchmarks/streaming/batch.csv)
contain 22 matched before/after cases. [Streaming observations](testing/benchmarks/streaming/results.csv)
contain 211 paired timing and heap cases, including all phase percentiles
reported in the comparison. The worker definition is
[publication.bldb](testing/benchmarks/streaming/publication.bldb).

- Host was macOS 27.2.1, arm64, 12 logical CPUs, Rust/Cargo 1.99.0, LLVM
  23.1.1, release profile, locked dependencies and no custom Rust flags.
  The final comparison binary included the publication and vector corrections
  committed in `f500310`. Its SHA-256 was
  `a0e1a10049c2a7b994f3f5a1ddad3bc81afaf7a4fa9e8986be9a4f1268210ac4`.
  No CPU isolation or hard real-time scheduler was used.
- The representative sweep has 48 cases × four variants × two modes.
  It spans 1, 3, 6, 12, 32 and 64 moving axes, both laws, 1,000 and
  10,000 blocks, capacities 16, 64, 256, 1,024 and 4,096 and micro-batches
  1, 8, 32, 128 and 256. The sparse sweep includes collinear travel, short
  CAM-like corners, varying feeds, stops every eight blocks and long-range
  braking. Scaling adds 32 runs with capacity and batch size 16. Six more
  runs extend the overlapping 64/8 case. All **422 processes** succeeded.
  Timing and heap observations agreed on trajectories and work counters.
- The offline fixture is materialized before planning. Startup is its first
  plan call. Two warmups precede 101 repetitions at 1,000 blocks or 21 at
  10,000. CSV CPU totals cover all warm repetitions. Each streaming timing
  row covers one program. The input generator retains only a micro-batch.
  The host fills until pressure, drains up to one batch and repeats, then
  signals finish and drains. No million-block reference was materialized.
  Empty duration ratios indicate a missing matching offline reference.
- Streaming startup includes setup, generation and first publication. Planning
  wall and calling-thread CPU include admission and staging, excluding input
  generation, queue publication, interpolation and explicit reclamation.
  Publication is reported separately. The naive reference fits a fresh open
  fragment after each ingestion and sums the durations of consumed prefixes.
  It has no publication or execution and its directional counts follow the
  finite loops. Its startup is the first fit. Comparing these scopes favors
  the naive reference on execution overhead. CPU probes include clock cost.
- Timing uses nearest-rank percentiles from at most 8,192 deterministic
  samples per phase. P95 requires 20 observations and P99 requires 100.
  Totals and maxima use all observations. Measured maxima are observations
  on this host. Single-run differences, especially small ones, include noise.
- Heap counts track requested bytes on the measured thread, including input,
  staging, publication and teardown in streaming. Reallocation is counted as
  a release and a new request and also reported separately. Retained peaks
  are sampled at operation boundaries. Peak live growth includes the inside
  of operations. Maximum transient bytes are the largest operation peak
  above its return state, including temporary setup or teardown storage.
  These numbers exclude fragmentation, allocator-internal copies, process
  RSS and measurement buffers. All streaming lifetimes balanced to zero.

### Offline baseline and regressions

The following measurements describe the initial streaming implementation.
See the [subsequent paired investigation](#affine-join-follow-up) for the
optimized traversal and its comparison with the pre-streaming planner.

Median wall time in ms for selected finite plans follows. All matched
trajectory durations agreed exactly. In all 20 allocation pairs at 1,000
blocks the plan heap counters were identical. A three-axis plan used 7,005
allocations. Returned requested bytes were 576,008 for trapezoidal and
872,008 for S-curve, with 88,008 additional peak bytes for either.

| Law | Blocks | Axes | Before | After |
| --- | ---: | ---: | ---: | ---: |
| Trapezoidal | 1,000 | 3 | 1.294 | 1.292 |
| Trapezoidal | 1,000 | 32 | 2.227 | 2.629 |
| Trapezoidal | 1,000 | 64 | 3.065 | 3.561 |
| S-curve | 1,000 | 3 | 2.771 | 2.818 |
| S-curve | 1,000 | 64 | 4.666 | 5.109 |
| Trapezoidal | 10,000 | 3 | 13.109 | 13.144 |
| S-curve | 10,000 | 3 | 28.047 | 28.039 |

Across the 20 smaller cases the median after/before ratio was 1.016.
The largest increase was **18.0%** at 32 axes for trapezoidal motion.
Trapezoidal 64-axis time rose 16.2% and S-curve 64-axis time rose 9.5%.
An intermediate build before the shared realized-vector pass took 2.220
and 2.992 ms on the 32- and 64-axis trapezoidal cases. The added O(D)
check is the main identified source of this regression. It catches moving
axis products lost to underflow, including where both rounded products
would otherwise compare equal. Retaining it avoids accepting a batch join
that the streaming transaction must reject. Fusing this check with existing
per-axis traversal deserves future measurement. Other changes included a
10.8% decrease for the S-curve feed case. No general offline speedup is
claimed.

### Affine join follow-up

The original 18% observation compared separate runs. To isolate the cause,
I alternated the archived pre-streaming planner (`41719ec`), the initial
streaming implementation (`5d62997`) and a diagnostic build of that same
implementation with the post-fit vector check limited to curved joins.
The diagnostic build existed only in a disposable copy. It would miss lost
moving axes on lines and is unsuitable for production.

With 1,000 collinear trapezoidal blocks, six rounds of 31 measured plans per
build yielded the following medians of run medians. At 32 axes the three
times were 3.201, 3.548 and 3.194 ms. At 64 axes they were 4.307, 5.063
and 4.345 ms. The slowdown reproduced at 10.8% and 17.6% respectively.
Removing the new affine check in isolation accounted for nearly all the
difference. The exact percentage varies between runs.

The two necessary passes share the same source of signed derivatives.
Previously both passes selected a geometry representation and retrieved
endpoints for each side of each axis. A simple inline hint helped only
partially. In an exploratory 32-axis trial it reduced 3.595 ms to 3.366 ms.
The retained change selects ordinary endpoint lines once per pass per
junction and traverses their coordinate slices together. Trimmed lines
keep their authoritative displacement. Curves keep their one-sided
derivatives. The first pass still checks tangents. The second still checks
every realized velocity product after quantization. Equal affine products
on moving axes pass only when finite and nonzero, including equal
subnormals. Unequal products still require two normal values within the
existing 64-epsilon tolerance. A scalar-only check would lose this guarantee.
No cache, new allocation, API change or change to the executor was needed.

A separate comparison of all three production versions used the same
release harness, alternating order through all six permutations. Each
case ran in a fresh process per version per round. Each process measured
25 warm calls. The table shows medians of the six run medians in ms.
Percent changes compare times within this series. Absolute times should
not be mixed with the earlier series.

| Law | Axes | Pre-streaming | Initial streaming | Optimized | Change from initial streaming | Change from pre-streaming |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Trapezoidal | 3 | 1.854 | 1.896 | 1.825 | −3.8% | −1.6% |
| Trapezoidal | 12 | 2.327 | 2.431 | 2.287 | −5.9% | −1.7% |
| Trapezoidal | 32 | 3.245 | 3.582 | 3.121 | −12.9% | −3.8% |
| Trapezoidal | 64 | 4.339 | 5.033 | 4.075 | −19.0% | −6.1% |
| S-curve | 32 | 5.280 | 5.625 | 5.191 | −7.7% | −1.7% |
| S-curve | 64 | 6.591 | 7.308 | 6.327 | −13.4% | −4.0% |

In all six rounds at both 32 and 64 axes, the optimized collinear cases
beat both references for both laws. At 32 axes the optimized trapezoidal
P95 fell from 3.728 to 3.258 ms and at 64 axes from 5.270 to 4.227 ms.
The [12-case comparison](testing/benchmarks/streaming/affine_joins.csv)
also includes changing feeds, CAM corners, long-range braking and stops.
Every paired trajectory duration and every separately measured plan heap
counter agreed exactly. At 32 axes the trapezoidal plan retained 1,504,008
bytes with 10,005 allocations across all versions. A 0.12% increase versus
pre-streaming on the 12-axis S-curve case is within observed variation.
These are finite planning measurements on one machine. The following section measures streaming separately on these revisions.

To reproduce, build the [offline harness](crates/boundless-benchmark/examples/streaming_compare/README.md#reproduce-the-report-tables)
against each revision. For each CSV case run
`streaming_baseline timing 1000 AXES LAW WORKLOAD 25 batch` once per
permutation and `streaming_baseline allocations 1000 AXES LAW WORKLOAD 1 batch`
once per version. The CSV records medians of the run medians, run P95s and
per-plan mean thread CPU times, all in ns. Wins count rounds with a lower
median. The additional 32- and 64-axis historical worker definitions under
`testing/benchmarks/motion_sequence` include plan destruction and use a
different machine fixture. They support ongoing regression checks separately.

The follow-up passed the workspace checks, 705 all-target tests, both
doctests, the core and standard release suites, the release CAM stress
suite including 100,000 blocks, and both new historical worker definitions.
The dedicated tests cover 64- and 65-epsilon comparisons, subnormal and
lost products, overflow, retained displacements and last-axis mismatches.

### Streaming after the affine join optimization

The [paired streaming results](testing/benchmarks/streaming/affine_streaming.csv)
compare `5d62997` before the junction change with `f2534bb` after it.
Both release binaries came from separate Git archives with the locked
dependency graph, Rust 1.99.0 and the same benchmark source on this arm64
Mac. The original streaming matrix further below remains a historical record.

#### Method

- Run `cargo build --locked --release -p boundless-benchmark --example streaming_compare`
  in each checkout. Use separate target directories. Run one fresh process
  at a time, alternating which revision goes first on each successive pair
  for a given case. Each CSV row specifies the arguments to
  `streaming_compare timing VARIANT BLOCKS AXES LAW WORKLOAD CAPACITY MICROBATCH`.
  Use the default adaptive horizons of 2 s and 50 ms. Repeat with
  `allocations` once per revision outside timing.
- The [matrix](testing/benchmarks/streaming/run_matrix.py) supplies 48
  representative cases. Compare all three production policies on those
  inputs. The finite recomputation model has no executor and is excluded.
  Add four adaptive 10,000-block cases at 32 and 64 axes with 64 slots and
  groups of eight. Each of these 148 configurations has six timing pairs.
  The scaling and overlap profiles add 19 configurations with two pairs
  each, a smaller sample for the long runs.
- For each row, compare the two medians of the complete program timings.
  Percentage changes are 100 × (after / before − 1). Negative time changes indicate
  savings. Throughput change uses the reciprocal ratio. Faster pairs count
  strict individual planning wins. When aggregating cases, weight each
  configuration equally and take the median percentage change.
- Planning wall time covers block preparation plus staging. CPU covers
  those same operations on the calling thread. Combined time sums planning,
  publication, explicit reclamation and four timed executor probes per
  movement. Exclude fixture setup, input generation, teardown, untimed host
  logic and verification. The probes include a skip through the middle of
  a move. The sum describes this benchmark schedule. A controller interpolating
  every millisecond would have a different cost profile. Startup overlaps other phases.
  Per-update and steady tick percentiles are medians of run percentiles.
  Blank cells indicate too few observations.

#### Adaptive results

These are collinear workloads. Times are planning wall times in ms. The
window column gives capacity and input group size. The machine fixture moves
all axes, so changing the dimension also changes the measured path length.
Compare the two revisions within a row.

| Law | Axes | Blocks | Window | Before | After | Planning | Blocks/s | Combined | Faster pairs |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Trapezoidal | 3 | 1,000 | 64/1 | 2.464 | 2.428 | −1.4% | +1.5% | −1.2% | 4/6 |
| S-curve | 3 | 1,000 | 64/1 | 49.588 | 50.569 | +2.0% | −1.9% | +2.2% | 2/6 |
| Trapezoidal | 32 | 1,000 | 64/1 | 4.133 | 3.554 | −14.0% | +16.3% | −10.1% | 6/6 |
| S-curve | 32 | 1,000 | 64/1 | 6.033 | 5.600 | −7.2% | +7.7% | −5.2% | 6/6 |
| Trapezoidal | 64 | 1,000 | 64/1 | 5.539 | 4.555 | −17.8% | +21.6% | −11.3% | 6/6 |
| S-curve | 64 | 1,000 | 64/1 | 7.740 | 6.618 | −14.5% | +17.0% | −11.0% | 6/6 |
| Trapezoidal | 3 | 10,000 | 64/8 | 22.136 | 21.641 | −2.2% | +2.3% | −1.2% | 4/6 |
| S-curve | 3 | 10,000 | 64/8 | 106.060 | 104.799 | −1.2% | +1.2% | −1.1% | 3/6 |
| Trapezoidal | 32 | 10,000 | 64/8 | 38.661 | 34.203 | −11.5% | +13.0% | −7.5% | 6/6 |
| S-curve | 32 | 10,000 | 64/8 | 58.277 | 53.128 | −8.8% | +9.7% | −7.1% | 6/6 |
| Trapezoidal | 64 | 10,000 | 64/8 | 53.543 | 43.655 | −18.5% | +22.7% | −12.2% | 6/6 |
| S-curve | 64 | 10,000 | 64/8 | 75.321 | 65.660 | −12.8% | +14.7% | −9.5% | 6/6 |

At 32 and 64 axes all 48 adaptive pairs favored the new traversal. For
10,000 trapezoidal blocks on 64 axes, preparation fell from 21.75 to
18.00 ms and staging from 31.69 to 25.65 ms. The four executor probes
together took 25.40 ms in both versions. Publication took roughly 0.5 ms.
The median P99 update latency for the 1,000-block adaptive high-axis cases
fell by 5.1–17.4%. The interpolation algorithm is unchanged. The P99 measurements
are observations on this host.

Across the original 48 configurations per policy, median planning time fell
0.45% for adaptive, 0.85% for immediate incremental and 0.40% for immediate
certified publication. Combined times fell 0.35%, 0.58% and 0.41%.
Thirty-eight of the 48 fixtures use three axes. For these, adaptive
preparation took a median 5.3% of the original planning time. Preparation
improved 5.4%, staging was nearly unchanged and the net median planning
change was −0.37%. Only 23 of those 38 cases improved. The measured
three-axis differences are too small and variable to claim a general
speedup. The gain at high axis counts is much more consistent.

#### Rechecks and scale

The two largest initial increases in adaptive planning time among the
representative cases were on three-axis S-curves. For 1,000 blocks with
changing feeds at 256/32 the initial +3.6% became +0.8% in 24 additional
pairs. For 1,000 collinear blocks at 64/1, +2.0% became −0.1% with 12 wins
in 24 pairs. The CSV keeps these rechecks in separate `repeat` rows, excluded
from the original aggregates. The initial two pairs at one million blocks
showed mixed or slower results for the overlapping adaptive and whole-window
incremental trapezoidal runs. Both were extended to six pairs.

With one million three-axis blocks, the 64/8 adaptive trapezoidal run went
from 2.150 to 2.122 s of planning (−1.3%, five of six pairs faster).
Combined measured time fell 1.1%. Retained and peak live requested bytes
remained 71,926 and 77,366. The 16/16 immediate trapezoidal run went from
2.007 to 1.993 s (−0.7%, four of six faster). The other million-block
16/16 cases ranged from +0.1% to +1.25% on two pairs apiece. Draining
the entire window differs from running with overlapping continuations.

There were 167 distinct configurations and two independent rechecks.
All 2,302 measured processes agreed within their respective configurations
on trajectory duration, work counters and source progress. Paired heap
measurements matched across revisions, including per-phase allocation
counts, retained bytes and peaks. All 48,440,000 allocation-mode tick
probes recorded zero heap activity. The results describe these fixtures
on one host. No production code was changed during this comparison.

### Recomputed versus incremental windows

Three axes, 10,000 collinear S-curve blocks, W = 64. Time columns use ms
except startup and P99 in µs. Fixed uses immediate publication. Proof adds
certification to the same policy. Adaptive uses 2 s target and 50 ms commit.

| Policy | Input group | Plan wall | CPU | First µs | P99 µs | Visits | Fits | Publications | Publish ms | Travel / batch |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Recompute | 1 | 1,956.41 | 1,954.81 | 30.0 | 241.1 | 1,275,968 | 637,984 | — | — | 1 |
| Fixed | 1 | 508.59 | 510.04 | 46.6 | 72.1 | 269,780 | 129,856 | 10,000 | 15.119 | 1 |
| Proof | 1 | 508.66 | 510.86 | 42.3 | 71.6 | 269,780 | 129,856 | 10,000 | 14.876 | 1 |
| Adaptive | 1 | 347.20 | 349.22 | 35.9 | 133.2 | 269,756 | 13,732 | 313 | 0.865 | 1.00054 |
| Recompute | 8 | 246.62 | 246.47 | 69.0 | 246.2 | 159,552 | 79,776 | — | — | 1 |
| Fixed | 8 | 89.69 | 89.98 | 77.2 | 95.5 | 51,210 | 24,976 | 1,250 | 2.081 | 1 |
| Proof | 8 | 88.02 | 88.28 | 71.1 | 95.0 | 51,210 | 24,976 | 1,250 | 2.029 | 1 |
| Adaptive | 8 | 74.75 | 75.00 | 92.1 | 161.4 | 51,208 | 13,736 | 313 | 0.705 | 1 |

The eight-block adaptive case ran at 133,787 blocks per planning wall
second with 49,966 directional calls and 5,306 reused fits. Its update
median was 33.04 µs, P95 145.75 µs, maximum observed 325.88 µs.
Coalescing improves aggregate time but can increase the update tail.
This remains slower overall than a single offline solve. For the same
case the offline first plan took 28.58 ms. At W = 4,096 and batch 256
the adaptive S-curve plan took 31.21 ms with five publications and a
10.80 ms maximum observed update. Larger buffers trade latency and memory
for look-ahead.

Across the 24 representative cases per law, median ratios of recomputation
wall time to immediate incremental wall time were 7.12 for trapezoidal
motion and 6.72 for S-curves. Against adaptive they were 8.50 and 6.84.
The smallest immediate incremental speedup was only 1.01. On the
one-axis S-curve case, immediate publication still fitted 59,156 profiles
for 1,000 blocks. Long dependency chains can invalidate nearly the entire
window. Adaptive itself cost up to 8.8% more planning wall time than fixed
trapezoidal publication in this sweep. The naive model also used less
retained memory because it held no live executable queue. For 64/8
S-curves it retained 68,486 bytes versus 100,662 adaptive.

All 48 recomputed, immediate and proof-enabled cases agreed on trajectory
duration within each case. Immediate matched the unrestricted duration in
42 of 48 cases and adaptive in 20. The 16/1 long-range durations relative
to batch were 3.37 and 3.35 for immediate trapezoidal and S-curve, rising
to 4.52 and 4.48 for adaptive. The 64/8 adaptive cases reduced the ratios
to 2.19 and 2.17. A time preference cannot recover missing braking distance
or reverse an already committed stop. Select capacity and refill behavior
against the machine and workload.

### Certification and memory

Isolating proof on the same fixed policy gave a median wall-time ratio
of **1.018** for trapezoidal motion (range 0.957–1.066) and **1.008**
for S-curves (0.967–1.048). CPU medians were 1.016 and 1.008. The
preliminary 2–5% estimate does not describe the sweep. Peak retained bytes
were identical in each pair. The scalar barrier exists in either mode.
Thirteen trapezoidal and six S-curve cases certified at least one segment.
The three-axis collinear 64/8 cases had no proof. With a stop every eight
blocks, both adaptive 64/8 laws certified all 1,000 and fitted exactly
1,000 profiles. Conservative commitments count freezing without an accepted
proof, including end-of-input if no barrier was proved. These counts do
not imply that every conservative decision changed travel time.

| Adaptive million-block case | Wall s | CPU s | Blocks/s | First µs | Retained B | Peak live B | Transient B | Allocations / reallocations / releases |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| Trapezoidal 16/16 | 1.425 | 1.440 | 701,572 | 60.2 | 19,862 | 21,142 | 8,728 | 11,437,547 / 125,000 / 11,437,547 |
| S-curve 16/16 | 4.194 | 4.200 | 238,464 | 111.5 | 24,598 | 25,878 | 8,728 | 11,437,547 / 125,000 / 11,437,547 |
| Trapezoidal 64/8 | 1.516 | 1.547 | 659,437 | 62.6 | 71,926 | 77,366 | 28,312 | 11,906,282 / 125,002 / 11,906,282 |

The 16/16 runs drain entire windows to rest. They measure bounded storage
and throughput under that schedule. The overlapping 64/8 run keeps future
work live. At 1,000, 10,000, 100,000 and 1,000,000 blocks it had the same
retained and peak live bytes. At one million it issued 31,250 publications,
generated 1,062,498 profiles, reused 843,701, visited 2,624,989 entries
and made 2,499,996 directional calls. Update median/P95/P99/max were
1.83/44.13/51.42/814.79 µs. Total publication was 33.49 ms. Heap traffic
is substantial outside ticks even when retained memory is flat.

### Prepared execution regression checks

The comparison activates a prepared stream with zero budget, measures an
interior cycle, advances through the middle and completes the movement.
Interior and completion cycles use min(1 ms, duration/8). In the overlapping
million-block run, steady median/P99 were 125/209 ns and boundary P99 was
209 ns. Allocation-mode probes checked each of the four phases for zero
requests, reallocations and releases. An integration test also reads borrowed
events, velocities, completion positions and a validator fault under the
counting allocator.

For existing hot paths I generated definitions with
`python3 testing/benchmarks/generate_prepared_execution.py <directory>`,
selected the four `cycle_*_prepared` cases below and used
`boundless-benchmark run <selected-directory> --worktree --no-save --json`
with the respective original and current release workers in their own
checkouts. The definitions specify 128 warmup operations, 2,048 iterations,
seven repetitions, batch size 128, a 1 ms logical tick and 250 µs execution
budget. Values are medians across five paired runs of each worker's
throughput mean, in ns per operation.

| Existing case | Original | Final |
| --- | ---: | ---: |
| 3-axis linear boundary | 374.5 | 373.6 |
| 3-axis S-curve phase | 251.0 | 231.1 |
| 12-axis steady | 283.9 | 261.2 |
| 3-axis steady | 184.9 | 181.4 |

An earlier exploratory series exposed a regression from adding a queue enum
and a dispatch branch. The three-run enum median for a linear boundary was
311.6 ns against 253.4 ns original in that series. Restoring boxed trait
dispatch gave 250.6 ns. The S-curve phase remained 175.4 versus 166.8 ns
in that earlier series. This increase did not recur in the final paired
runs. Absolute operating speeds varied substantially between sessions.
Only paired observations support the conclusion that these cases showed
no repeatable material prepared regression. They cannot exclude regressions
on other targets. The chosen design pays one box per inserted primitive
outside interpolation. The new historical publication workload measured
429,625 ns median and a maximum 739 allocation requests per operation,
including setup, input cloning, incremental selection and final publication.

### Layout and reachability experiments

Before the final head-pin optimization I compared three builds in a disposable
copy. The hybrid baseline kept the projected segment ring and a separate
24-byte numeric entry. A packed alternative added a cloned `PlanningSegment`
to each numeric entry for direct traversal. A cache alternative added an
exact last forward input and result, skipping the law call on equal bits.
The backward sweep already exits on unchanged predecessor state. For each
three-axis fixed-policy case, I rotated the build order across five timing
trials plus one heap trial and checked that travel durations agreed. Median
planning wall times in ms follow. The alternatives were removed from the
production tree.

| Law, workload, blocks, W/group | Hybrid | Packed | Forward cache |
| --- | ---: | ---: | ---: |
| Trapezoidal collinear 5,000 64/1 | 21.406 | 21.669 | 21.583 |
| S-curve collinear 5,000 64/1 | 266.818 | 283.111 | 262.524 |
| Trapezoidal collinear 10,000 4,096/128 | 14.528 | 14.492 | 14.398 |
| S-curve collinear 10,000 4,096/128 | 33.784 | 34.381 | 34.256 |
| Trapezoidal long-range 1,000 64/1 | 62.216 | 62.191 | 62.482 |
| S-curve long-range 1,000 64/1 | 301.815 | 301.258 | 296.979 |

At W = 4,096 the packed copy added 393,216 bytes and the cache added
65,536. In the 5,000-block test the cache reduced directional calls from
34,930 to 29,931 for trapezoidal and 134,780 to 129,715 for S-curve.
The time differences did not justify either extra copy. This comparison
tests one packed design and one cache. It does not settle every possible
SoA layout. The selected implementation retains clipped domains and separate
directional state, skips unchanged dependencies and avoids a global cache.
No timing of a removed experimental build is presented as a final result.

## Verification and remaining scope

The initial streaming implementation passed the following checks locally
on macOS with the locked graph.

- `cargo fmt --all -- --check`, workspace all-target/all-feature check,
  Clippy with warnings denied, debug and release builds and tests. Each
  all-target run passed 702 tests with one ignored stress test. Both workspace
  doctests passed.
  Strict rustdoc with warnings denied also passed.
- The release CAM suite with `--include-ignored --nocapture --test-threads=1`
  passed both tests including 100,000 blocks. Benchmark-specific tests
  passed 125 cases. Debug and release worker lists and smoke runs succeeded,
  with 279 measured and passed workloads per smoke run. The dedicated
  streaming worker also passed its regular measurement and correctness run.
- [Differential tests](crates/boundless-standard/tests/streaming_differential.rs)
  cover increasing velocities, one-ULP feeds, asymmetric slopes, finite jerk,
  short and long moves, stops, reversal and adversarial future extensions.
  [Window tests](crates/boundless-standard/tests/streaming_window.rs)
  compare exact pins and quantized end times over 200 wrap cycles per law,
  force falling velocities, check external selection, rejected writes,
  retry, minimum workspace sizes, reused fits and subnormal joins.
  [Execution tests](crates/boundless-standard/tests/streaming_execution)
  cover active and committed identity, stale and failed replacement, fault
  events, partial capacity, allocation failure, starvation and synchronization.
  Private queue tests check ID exhaustion, preparation and group protection.
- Independent reviews examined the law floors, conversion, early exits,
  publication and prepared execution. They exposed insufficient terminal
  event space, speculative proof accounting, faulted admission, subnormal
  vector disagreement and premature release of displaced profiles. These
  findings led to the constructor guard, separate accepted proof count,
  admission guard, shared vector checks and deferred last-owner destruction.
- The CLI linear trace contained exactly 2,001 samples from 0 to 2,000,000,000
  ns, X/Y/Z from 0/0/0 to 10/20/30. CSV and metadata agreed across all
  seven traces. Mixed programming had zero interior stationary velocity,
  rotary units were degrees and degrees/s, the custom SDK path had empty
  velocity fields and the five-axis midpoint matched. Contour, prepared
  interpolation and law comparisons ran successfully. The streaming example
  starved at 31, synchronized at 65 and finished 100 movements at X = 25 mm
  in 4.026704717 logical seconds.

The [project verification guide](.agents/docs/testing.md) lists the commands.
Linux and Windows were not run locally. Host scheduling, physical safety,
replanning the active segment, concurrent handoff, mixed-unit defaults,
streamed curves and blending, feed override, hardware and interpreter
semantics remain outside this implementation. Future work should prioritize
allocation fallibility and tighter proven barriers on long S-curve chains.
