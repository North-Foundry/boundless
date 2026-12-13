# Prepared interpolation engineering report

## Executive summary

The original executor allocated for proposals, velocity, snapshots and lifecycle
records. It also destroyed completed movements in the tick. The reproduced
S-curve tick made six allocator requests and the transition made fourteen.
The new prepared interface reserves storage in the existing executor, borrows
observations and moves completed work into a bounded retirement list.

**The complete measured standard prepared calls made zero allocations,
reallocations and deallocations**, including activation, phase and segment
changes, protected groups, final completion, standard limit rejection and
capacity stops. The paired XYZ uniform tick median was 208 ns, the linear
boundary 375 ns and two boundaries in one tick 500 ns. The validated 12-axis
case regressed. The full distributions, release methodology and limits appear
below. No physical deadline or machine safety guarantee follows from these
measurements.

The existing owned API remains available without migration. Geometry,
projection and the single shared motion law stay upstream of interpolation.
No hardware, scheduling or new motion law was added.

## Starting point and measurement boundary

Local main began at `cb052dc614f105cb7c6ec216fd96dbb7c011abaa7e89db7a2829de4d9b7a99f9`.
There were no tracked edits. The 90 untracked status entries were
`.DS_Store`, `viewer/` and 88 kinematics benchmark definitions.
The baseline `cargo test --workspace` passed. Cargo warned about the
existing duplicate example target `profiled_linear_movement` in sim and
standard. No existing test failure was observed.

Release worker on macOS 27.2.1, Darwin 27.2.0, aarch64-apple-darwin,
12 logical processors, Rust 1.99.0. The baseline binary came from a clean
local copy at that revision. We used the two `testing/benchmarks/s_curve/execution_*.bldb`
definitions with 100 warmups and 2,000 iterations each in a temporary
directory. All other fields stayed unchanged, including batch size one.
Run `boundless-benchmark run DIR --worktree --no-save --mode MODE --json`
with latency, throughput and allocations in separate passes. The worker
uses independent ten-movement XYZ fixtures, preactivated 1 ns into a move
or 0.5 ms before the join, and retains each returned step for verification.
The requested logical tick is 1 ms. The fixture pool and cache footprint
differ from the five observations in SCURVE_REPORT.md. Do not compare their
medians as a code change.

| Original operation | min ns | median | p95 | p99 | p99.9 | max | ops/s | alloc / realloc / free | requested / freed B |
|---|---:|---:|---:|---:|---:|---:|---:|---|---|
| S-curve tick | 416 | 750 | 875 | 959 | 2541 | 2750 | 1294249 | 6 / 0 / 4 | 198 / 160 |
| S-curve transition | 875 | 1375 | 1750 | 3000 | 9333 | 13291 | 803969 | 14 / 0 / 17 | 666 / 1174 |

Separate default-profile runs with 70,000 samples measured zero allocations
for constant scalar sampling and forward S-curve reachability, one 416 B
box for full S-curve generation, and six requests totaling 198 B for a
trapezoid cruise tick. The cruise workload releases the return value inside
measurement and recorded six frees. The distinct linear-to-linear workload
includes activation-time planning and recorded 21 requests for 1,265 B.
It is not the preplanned S-curve transition.

### Attribution of the original owned path

Per-operation request counts below follow the original call graph on this
64-bit target. Sizes describe requested layouts, excluding allocator
overhead. The sums reproduce the measured totals above.

| Owner and purpose | Bytes each | Tick | Transition | Prepared treatment |
|---|---:|---:|---:|---|
| TimedMovement geometry output or exact endpoint position copy | 24 | 1 | 2 | reusable checked scratch and position |
| Physical axis velocity temporary, three optional f64 values | 48 | 1 | 2 | write reusable components |
| CommandedVelocity shared slice including Arc header | 64 | 1 | 2 | reserve before interpolation |
| ActivePrimitive validated target clone | 24 | 1 | 2 | copy accepted coordinates in place |
| Completion position in lifecycle record | 24 | 0 | 1 | reserved event-indexed position |
| ExecutionEvent vector initial four slots | 256 | 0 | 1 | bounded compact records |
| Activation name and start-event copy | 14 | 0 | 2 | capture name before activation and correlate by ID |
| ExecutionSnapshot commanded position | 24 | 1 | 1 | borrow executor state |
| ExecutionSnapshot active name | 14 | 1 | 1 | borrow active metadata |
| **Total** | | **6** | **14** | |

Profile evaluation itself uses no heap storage. Axis definitions are shared.
Owned position copies increment their axis-space reference count and copy the
coordinate vector. Snapshot velocity clones originally shared an Arc. End
of scope releases the geometry proposal, temporary velocity, prior command
and replaced diagnostics. At a join the first primitive, owned movement,
path, profile, name and their nested storage also become eligible for
destruction. Which release is final depends on other owners. FIFO removal
does not shrink the deque. Validation cost depends on the number of submitted
waypoints, axes and registered callbacks. The original loop bounded only
zero-time completions, leaving positive-time crossings dependent on the queue.

## What changed in execution

The [prepared contract](.agents/docs/prepared-execution.md) specifies all
resource outcomes and lifetimes. `MotionExecutor::advance` drives both public
tick methods. The ordinary path moves the accepted target out of a proposal
instead of cloning it. That removes one 24 B request per accepted XYZ movement
invocation. The prepared path reduces every allocation row above to zero
inside the tick. The workspace holds checked waypoint positions, a movement
sample and scratch coordinates, alternating diagnostic buffers, compact events,
a reserved position per event index, pending names and terminal fault storage.
Preparation also creates standard validator templates and the typed sampling
error slot. Storage scales with configured axes, proposal and event counts,
queue metadata and retirement slots. Reserving worst-case events for a very
long program has a real memory cost. Smaller budgets trade space for resumable
stops.

A single profile evaluation drives progress, geometry and requested velocity.
Exact endpoints are copied from validated positions. The checked point copy
validates before mutation. Physical components preserve sign, stationary zero
and unavailable derivatives. `sample_into` returns the normalized profile
sample with optional velocity, acceleration and jerk. The execution step
publishes active progress and optional physical velocity. Suppressing velocity
still performs fallible geometry checks. No extra derivative is invented at
completion.

### Public API

This complete example was compiled and executed against the workspace SDK
and standard crate. It demonstrates an owned step, an active prepared step,
an exact completion position and the unused part of a final budget.

```rust
use boundless_sdk::prelude::*;
use boundless_standard::TimedMovementPrimitive;
use std::time::Duration;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").build()?;
    let start = axes.position([0.0])?;
    let target = axes.position([2.0])?;
    let cycle = Duration::from_millis(1);
    let path = LinearPath::new(start.clone(), target.clone())?;
    let movement = TimedMovement::new(path, 2 * cycle)?;

    let mut owned = MotionExecutor::new(start.clone())?;
    owned.enqueue(TimedMovementPrimitive::borrowed(&movement))?;
    owned.start()?;
    let first = owned.tick(cycle)?;
    assert_eq!(first.snapshot().commanded_position().as_slice(), &[1.0]);
    assert_eq!(owned.tick(cycle)?.snapshot().commanded_position(), &target);

    let mut executor = MotionExecutor::new(start)?;
    let id = executor.enqueue(TimedMovementPrimitive::borrowed(&movement))?;
    executor.prepare(ExecutionCapacities {
        events: 3, proposals: 1, retirements: 1, transitions: 1, velocity: true,
    })?;
    executor.start()?;
    let first = executor.tick_prepared(cycle)?;
    assert_eq!(first.outcome(), PreparedOutcome::Complete);
    assert_eq!(first.active_primitive(), Some(id));
    assert_eq!(first.commanded_position().as_slice(), &[1.0]);
    assert_eq!(first.commanded_velocity().unwrap().axis_velocities(), &[Some(1000.0)]);
    let last = executor.tick_prepared(2 * cycle)?;
    assert_eq!(last.outcome(), PreparedOutcome::Complete);
    assert_eq!(last.state(), ExecutionState::Completed);
    assert_eq!(last.completion_position(0), Some(&target));
    assert_eq!(last.remaining_time(), cycle);
    assert_eq!(executor.reclaim_retired(), 1);
    Ok(())
}
```

For the production planning sequence see
[prepared_interpolation.rs](crates/boundless-sim/examples/prepared_interpolation.rs).
It plans connected XYZ motion under independent physical limits, selects one
law for the coordinated plan, and compares each prepared command and velocity
with the ordinary simulator. Use the IDs returned by `enqueue_plan` as an
index into `MotionPlan::source`. This keeps block and blend provenance available
without duplicating source text in events. The borrowed view prevents further
mutation, including reclamation, until its last use. Process all events before
then. Use an explicit owned snapshot outside the cycle if retention is needed.

### Admission, time and failure

- `prepare` checks active and pending opt-ins and captures pending names.
  `TimedMovementPrimitive` and `Dwell` qualify. `LinearMovement` plans at
  activation and is rejected by ID. Successful enqueue, reset or owned tick
  invalidates preparation. A paused tick preserves time. Idle, completed and
  faulted states reject the call.
- For N remaining primitives, including active work, reserve N retirements,
  N transitions and 2N + 1 events to permit draining them in one call. Reserve
  the longest ordered proposal chain, one for standard movement. Zero counts
  are valid. Each invocation needs room for a possible start, one completion
  or fault and, if last, execution completion. A retirement slot and transition
  allowance must also remain. This can stop even a primitive that would have
  kept running. Empty running queues need only the terminal event.
- `EventCapacity`, `RetirementCapacity` and `TransitionLimit` stop before
  the next invocation. Inspect the ordered prefix and explicitly resubmit
  remaining logical time after consuming events, reclaiming or enlarging
  limits as needed. Zero-time completions count against the transition bound.
  The owned API retains its 1,024 zero-time guard. No wall clock is read.
  Requested time always equals consumed plus remaining time.
- Each invocation permits one proposal and one diagnostic submission.
  Rejection is retained even if ignored. The executor checks time, coordinate
  definitions and the complete ordered chain, calls validators in registration
  order, and runs completion finalization before commitment. A failed
  invocation publishes neither candidate motion nor candidate diagnostics.
  A proposal beyond capacity is terminal because private primitive state may
  already have changed. `Faulted` preserves the accepted prefix, fault event,
  primitive ID, time and cause where available. Reset is explicit. The owned
  interface exposes the partial step via `ExecutionError::Faulted`.
- Atomic group insertion and protection use the existing queue. Clearing
  pending work keeps the started group's continuation even at a partial stop.
  Completed and failed entries retain their boxes, names and owned movement
  resources until `reclaim_retired` or workspace release. The diagnostic
  buffers are recycled. Reclamation clears the retirement list without
  shrinking it. A borrowed movement's plan remains caller-owned.

### Extension obligations

[The external SDK tests](crates/boundless-sdk/tests/prepared_extensions.rs)
implement a path, profile, prepared primitive and validator. `ExtensionPrimitive`
advances by the lesser of remaining and available time, submits
`context.command_movement(&self.movement, self.elapsed)` and reports the
exact consumption. `ExtensionValidator` prepares outside the loop and forwards
prepared checks to its ordinary target rule. Its rejection constructs a rich
application fault and can allocate. `DiagnosticPrimitive` borrows an existing
position and report. The [external Hermite law](crates/boundless-sdk/tests/sequence_extensions.rs)
checks reusable samples against owned samples at both ends and mid-movement
with a nonzero junction speed.

Rust protects position internals, borrowed observation lifetimes and read-only
lifecycle contexts. Preparation checks declared primitive support and reserves
storage. Runtime checks enforce proposal size, axis compatibility, diagnostic
shape, progress, time and validation. The default prepared validator calls the
existing rule. Capability declarations cannot prove callback behavior. Audit
profiles, paths, lifecycle hooks, validators, user errors and destructors.
Owned submissions can release storage during a tick. Cloning, formatting,
materializing compact primitive diagnostics and arbitrary external callbacks
can allocate. Keep custom unit owners alive until retirement. When directly
reusing a sample buffer after dropping a custom-unit movement, call
`MovementBuffer::clear_velocity` outside the cycle to release any final shared
owner before reuse.

## Release measurements

### Original fixtures on the final owned API

The following two operations use the original S-curve definitions and retain
their returned steps, matching the baseline scope above.

| Operation | min ns | median | p95 | p99 | p99.9 | max | ops/s | alloc / realloc / free | bytes allocated / reallocated / freed |
|---|---:|---:|---:|---:|---:|---:|---:|---|---|
| `execution_tick` | 375 | 750 | 1083 | 1292 | 10167 | 12709 | 1040741 | 5 / 0 / 3 | 174 / 0 / 136 |
| `execution_transition` | 875 | 1333 | 1750 | 6459 | 22292 | 23250 | 603259 | 12 / 0 / 15 | 618 / 0 / 1166 |

The original and final steady medians were both 750 ns. Transition medians
were 1,375 and 1,333 ns. The final p99s rose from 959 to 1,292 ns and from
3,000 to 6,459 ns respectively. Throughput fell about 20% and 25% in these
passes. Five further alternating original/final latency passes gave these
medians across runs, in ns.

| Retained S-curve operation | Original median | Final median | Original p99 | Final p99 |
|---|---:|---:|---:|---:|
| Tick | 750 | 834 | 1125 | 1875 |
| Transition | 1292 | 1375 | 3334 | 2041 |

This is a possible owned-path regression despite fewer allocations. Transition
p99 varied from 1,583 to 7,667 ns on the final build. The larger shared
execution state, fixture locality and host variation merit profiling. The
experiments do not isolate their contributions. The benchmark worker
correctly rejected an initial attempt to run the old binary from a newer
checkout. All accepted original measurements ran from the matching revision.

### Paired workloads

The new suite uses the existing release worker. Generate temporary definitions
and run the three modes separately.

```sh
dir=$(mktemp -d)
python3 testing/benchmarks/generate_prepared_execution.py "$dir/definitions"
cargo build --release -p boundless-benchmark
for mode in latency throughput allocations
do
    target/release/boundless-benchmark run "$dir/definitions" --worktree \
        --no-save --mode "$mode" --json > "$dir/$mode.json"
done
```

All 79 definitions passed all three modes. Each row represents seven repetitions
of 128 warmups and 2,048 observations, or 14,336 measured calls per mode.
Latency times individual calls. Throughput uses batches of 128. Clock resolution
was 41 ns and observed timer overhead about 43 ns. A zero minimum reflects
timer granularity. Treat individual low nanosecond differences cautiously.
The configured comparison threshold was 250 µs and the logical cycle 1 ms.
The host had no benchmark-specific scheduling or affinity controls.

Sampling cycles through 32 interior times. Executor fixtures are independent
and preactivated except for first activation. The operation includes the public
tick, result accounting and destruction of owned return values. Full event,
diagnostic, fault and endpoint verification uses an untimed probe, with
accounting checked for every measured fixture. Separate deterministic
allocation tests also read the borrowed observations inside the counted
region. Neither fixture setup nor executor teardown is charged to a tick.
Reclamation is a distinct operation after a completed tick.

The thread-local system allocator counts successful requests, including
zeroed allocations. A successful reallocation counts in both allocation and
free totals, with the new size also in the reallocation subset. Bytes are
requested layouts. The counters exclude other threads, stack use, resident
memory, allocator bookkeeping and any private allocator bypassing the
instrumented system path. No timing threshold gates allocation tests.

| XYZ operation | Owned median ns | Prepared median ns | Prepared p99 ns | Prepared median / 1 ms | Prepared p99 / 1 ms |
|---|---:|---:|---:|---:|---:|
| Uniform tick | 333 | 208 | 291 | 0.0208% | 0.0291% |
| Uniform with position limits | 334 | 250 | 541 | 0.0250% | 0.0541% |
| S-curve phase crossing | 417 | 250 | 375 | 0.0250% | 0.0375% |
| Linear boundary | 792 | 375 | 625 | 0.0375% | 0.0625% |
| Line to arc | 875 | 417 | 709 | 0.0417% | 0.0709% |
| Arc to line | 917 | 416 | 542 | 0.0416% | 0.0542% |
| Group boundary | 792 | 375 | 625 | 0.0375% | 0.0625% |
| Two boundaries | 1208 | 500 | 709 | 0.0500% | 0.0709% |
| Final completion | 459 | 208 | 375 | 0.0208% | 0.0375% |

Prepared uniform medians for 1, 3, 6 and 12 axes were 167, 208, 209 and
291 ns. Disabling velocity reduced the XYZ median to 167 ns. With 12 axes
and limit validation, prepared execution took **583 ns median versus 458 ns
owned**, p99 875 versus 791 ns, and 1.60 versus 2.13 million operations/s.
Validation remains enabled. The XYZ validated
p99 also rose from 459 to 541 ns despite the lower median. Some p99.9 values
and maxima rose even where p99 fell. These are local observations.

A follow-up isolated 12-axis validation while holding the measured count
at 14,336. At 2,176 independent executors per repetition the owned/prepared
medians were 458/500 ns and p99s 833/709 ns. With 136 executors per repetition
(8 warmups, 128 measured, 112 repetitions), medians were 417/292 ns and
p99s 542/417 ns. The adverse median repeats with the larger pool and reverses
with the smaller one. This is consistent with sensitivity to working-set size,
but does not prove a specific cache mechanism. Preparation retains per-axis
typed fault templates and event positions for each executor. We accept the
extra footprint for bounded behavior and verified heap-free fault reporting.
Profile those reservations before deploying many simultaneous executors.
The larger-pool results remain in the main table.

Of 44 prepared rows, 42 had zero heap counts and bytes. A deliberately
allocating external error used four requests for 332 B. Draining one retired
owned movement released ten allocations totaling 574 B, at a median of
167 ns. The standard limit failure and all four capacity cases had zero
heap activity. The owned uniform fixture caches velocity and drops its
return value inside timing. Compare it with the paired prepared fixture
rather than the historical retained S-curve results.

### Full measurement matrix

The number in each workload name is axis count. Times are ns. Counts and
bytes are per operation. The two exceptional prepared rows above are included.

| Operation | min ns | median | p95 | p99 | p99.9 | max | ops/s | alloc / realloc / free | bytes allocated / reallocated / freed |
|---|---:|---:|---:|---:|---:|---:|---:|---|---|
| `cycle_activation_3_owned` | 334 | 417 | 500 | 583 | 5125 | 33667 | 2192298 | 6 / 0 / 5 | 346 / 0 / 332 |
| `cycle_activation_3_prepared` | 125 | 209 | 291 | 333 | 458 | 16083 | 4587152 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_arc_to_line_3_owned` | 833 | 917 | 1125 | 1209 | 11041 | 15083 | 1029454 | 10 / 0 / 23 | 506 / 0 / 1354 |
| `cycle_arc_to_line_3_prepared` | 333 | 416 | 500 | 542 | 5042 | 16042 | 2378841 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_completion_3_owned` | 375 | 500 | 542 | 625 | 5125 | 16750 | 2090111 | 4 / 0 / 14 | 328 / 0 / 902 |
| `cycle_completion_3_prepared` | 125 | 208 | 292 | 375 | 1333 | 10125 | 4920341 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_custom_3_owned` | 250 | 334 | 458 | 584 | 5292 | 43292 | 3059437 | 5 / 0 / 5 | 180 / 0 / 180 |
| `cycle_custom_3_prepared` | 83 | 167 | 209 | 250 | 333 | 15333 | 6849093 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_event_capacity_3_prepared` | 125 | 208 | 292 | 375 | 2417 | 10042 | 4732976 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_fault_reporting_3_owned` | 458 | 542 | 667 | 750 | 4083 | 15708 | 1754955 | 11 / 0 / 13 | 1200 / 0 / 1328 |
| `cycle_fault_reporting_3_prepared` | 125 | 208 | 250 | 333 | 1792 | 13583 | 4277285 | 4 / 0 / 0 | 332 / 0 / 0 |
| `cycle_final_completion_3_owned` | 375 | 459 | 542 | 625 | 833 | 13750 | 2002190 | 4 / 0 / 14 | 328 / 0 / 902 |
| `cycle_final_completion_3_prepared` | 125 | 208 | 292 | 375 | 3333 | 10541 | 4726200 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_group_boundary_3_owned` | 666 | 792 | 1000 | 1750 | 10958 | 25250 | 1220462 | 8 / 0 / 17 | 394 / 0 / 954 |
| `cycle_group_boundary_3_prepared` | 250 | 375 | 500 | 625 | 5583 | 20292 | 2587274 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_line_to_arc_3_owned` | 750 | 875 | 1000 | 1333 | 11875 | 28666 | 1114473 | 10 / 0 / 18 | 506 / 0 / 1002 |
| `cycle_line_to_arc_3_prepared` | 333 | 417 | 542 | 709 | 6792 | 21875 | 2427584 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_linear_boundary_3_owned` | 666 | 792 | 958 | 1250 | 11834 | 28000 | 1260095 | 8 / 0 / 17 | 394 / 0 / 954 |
| `cycle_linear_boundary_3_prepared` | 291 | 375 | 459 | 625 | 7625 | 19375 | 2716842 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_multiple_3_owned` | 1083 | 1208 | 1500 | 5250 | 14084 | 25125 | 798630 | 12 / 0 / 30 | 470 / 0 / 1590 |
| `cycle_multiple_3_prepared` | 416 | 500 | 625 | 709 | 8667 | 14333 | 1986695 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_proposal_capacity_3_prepared` | 125 | 167 | 209 | 292 | 4625 | 20375 | 6199461 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_reclaim_3_prepared` | 83 | 167 | 292 | 459 | 959 | 13791 | 4324748 | 0 / 0 / 10 | 0 / 0 / 574 |
| `cycle_retirement_capacity_3_prepared` | 125 | 209 | 333 | 375 | 500 | 13375 | 4724063 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_s_curve_phase_3_owned` | 292 | 417 | 500 | 583 | 8834 | 15916 | 2342755 | 5 / 0 / 5 | 174 / 0 / 174 |
| `cycle_s_curve_phase_3_prepared` | 125 | 250 | 292 | 375 | 3542 | 12625 | 4073017 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_steady_12_owned` | 292 | 417 | 583 | 667 | 6208 | 25375 | 2196026 | 3 / 0 / 3 | 206 / 0 / 206 |
| `cycle_steady_12_prepared` | 167 | 291 | 416 | 459 | 1667 | 15917 | 3571164 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_steady_12_prepared_no_velocity` | 167 | 291 | 375 | 417 | 4583 | 16083 | 3560304 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_steady_1_owned` | 208 | 333 | 375 | 417 | 3166 | 20709 | 3266409 | 3 / 0 / 3 | 30 / 0 / 30 |
| `cycle_steady_1_prepared` | 84 | 167 | 209 | 292 | 375 | 14333 | 5842900 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_steady_1_prepared_no_velocity` | 125 | 167 | 250 | 292 | 4208 | 16000 | 5934281 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_steady_3_owned` | 250 | 333 | 375 | 417 | 5083 | 14375 | 3103416 | 3 / 0 / 3 | 62 / 0 / 62 |
| `cycle_steady_3_prepared` | 125 | 208 | 250 | 291 | 333 | 12500 | 5184255 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_steady_3_prepared_no_velocity` | 125 | 167 | 250 | 292 | 375 | 10541 | 5163101 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_steady_6_owned` | 291 | 334 | 458 | 541 | 5417 | 14083 | 2682362 | 3 / 0 / 3 | 110 / 0 / 110 |
| `cycle_steady_6_prepared` | 166 | 209 | 250 | 292 | 4917 | 22292 | 4627001 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_steady_6_prepared_no_velocity` | 125 | 208 | 250 | 291 | 5542 | 16708 | 4844407 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_transition_limit_3_prepared` | 125 | 208 | 292 | 333 | 417 | 10833 | 4629057 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_validated_12_owned` | 333 | 458 | 625 | 791 | 8917 | 20875 | 2129069 | 3 / 0 / 3 | 206 / 0 / 206 |
| `cycle_validated_12_prepared` | 291 | 583 | 750 | 875 | 5333 | 18334 | 1601034 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_validated_1_owned` | 250 | 333 | 375 | 417 | 2959 | 14750 | 3195657 | 3 / 0 / 3 | 30 / 0 / 30 |
| `cycle_validated_1_prepared` | 125 | 208 | 250 | 291 | 4833 | 10416 | 5123431 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_validated_3_owned` | 250 | 334 | 417 | 459 | 6417 | 14042 | 2992125 | 3 / 0 / 3 | 62 / 0 / 62 |
| `cycle_validated_3_prepared` | 166 | 250 | 375 | 541 | 5250 | 25041 | 4474866 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_validated_6_owned` | 291 | 375 | 459 | 542 | 6042 | 23125 | 2738621 | 3 / 0 / 3 | 110 / 0 / 110 |
| `cycle_validated_6_prepared` | 208 | 333 | 458 | 542 | 8333 | 27083 | 3394879 | 0 / 0 / 0 | 0 / 0 / 0 |
| `cycle_validation_failure_3_owned` | 1041 | 1125 | 1375 | 2375 | 12875 | 31375 | 829491 | 18 / 2 / 21 | 1225 / 54 / 1457 |
| `cycle_validation_failure_3_prepared` | 208 | 334 | 500 | 625 | 4750 | 18584 | 2946458 | 0 / 0 / 0 | 0 / 0 / 0 |
| `sampling_circular_12_owned` | 291 | 375 | 458 | 500 | 5542 | 17667 | 2586265 | 3 / 0 / 3 | 496 / 0 / 496 |
| `sampling_circular_12_prepared` | 166 | 250 | 292 | 333 | 417 | 8750 | 4139411 | 0 / 0 / 0 | 0 / 0 / 0 |
| `sampling_circular_3_owned` | 125 | 208 | 250 | 250 | 334 | 5542 | 4347920 | 3 / 0 / 3 | 136 / 0 / 136 |
| `sampling_circular_3_prepared` | 42 | 125 | 125 | 125 | 208 | 12625 | 9873843 | 0 / 0 / 0 | 0 / 0 / 0 |
| `sampling_circular_6_owned` | 208 | 250 | 292 | 375 | 417 | 4792 | 3688709 | 3 / 0 / 3 | 256 / 0 / 256 |
| `sampling_circular_6_prepared` | 83 | 166 | 167 | 208 | 250 | 8833 | 6887616 | 0 / 0 / 0 | 0 / 0 / 0 |
| `sampling_s_curve_12_owned` | 208 | 292 | 292 | 375 | 4625 | 13834 | 3519327 | 3 / 0 / 3 | 496 / 0 / 496 |
| `sampling_s_curve_12_prepared` | 41 | 166 | 167 | 209 | 291 | 13625 | 6014472 | 0 / 0 / 0 | 0 / 0 / 0 |
| `sampling_s_curve_1_owned` | 83 | 167 | 208 | 209 | 292 | 333 | 5402678 | 3 / 0 / 3 | 56 / 0 / 56 |
| `sampling_s_curve_1_prepared` | 0 | 42 | 84 | 84 | 166 | 167 | 17053856 | 0 / 0 / 0 | 0 / 0 / 0 |
| `sampling_s_curve_3_owned` | 125 | 208 | 209 | 291 | 333 | 10792 | 4768794 | 3 / 0 / 3 | 136 / 0 / 136 |
| `sampling_s_curve_3_prepared` | 41 | 83 | 84 | 125 | 3875 | 12500 | 11391619 | 0 / 0 / 0 | 0 / 0 / 0 |
| `sampling_s_curve_6_owned` | 166 | 209 | 250 | 292 | 334 | 12958 | 4248179 | 3 / 0 / 3 | 256 / 0 / 256 |
| `sampling_s_curve_6_prepared` | 41 | 84 | 125 | 125 | 209 | 14000 | 8848924 | 0 / 0 / 0 | 0 / 0 / 0 |
| `sampling_trapezoidal_12_owned` | 208 | 291 | 292 | 375 | 417 | 11375 | 3485851 | 3 / 0 / 3 | 496 / 0 / 496 |
| `sampling_trapezoidal_12_prepared` | 83 | 166 | 167 | 209 | 292 | 17083 | 5857104 | 0 / 0 / 0 | 0 / 0 / 0 |
| `sampling_trapezoidal_1_owned` | 83 | 167 | 208 | 209 | 5041 | 13125 | 5818978 | 3 / 0 / 3 | 56 / 0 / 56 |
| `sampling_trapezoidal_1_prepared` | 0 | 42 | 84 | 84 | 167 | 10000 | 15992593 | 0 / 0 / 0 | 0 / 0 / 0 |
| `sampling_trapezoidal_3_owned` | 125 | 208 | 209 | 250 | 333 | 9667 | 4866339 | 3 / 0 / 3 | 136 / 0 / 136 |
| `sampling_trapezoidal_3_prepared` | 41 | 83 | 84 | 125 | 208 | 14000 | 11506412 | 0 / 0 / 0 | 0 / 0 / 0 |
| `sampling_trapezoidal_6_owned` | 125 | 209 | 250 | 292 | 334 | 13500 | 4247168 | 3 / 0 / 3 | 256 / 0 / 256 |
| `sampling_trapezoidal_6_prepared` | 42 | 84 | 125 | 166 | 250 | 10083 | 8878627 | 0 / 0 / 0 | 0 / 0 / 0 |
| `sampling_uniform_12_owned` | 83 | 167 | 167 | 250 | 625 | 38667 | 6192641 | 1 / 0 / 1 | 96 / 0 / 96 |
| `sampling_uniform_12_prepared` | 83 | 125 | 167 | 209 | 4750 | 15792 | 7032750 | 0 / 0 / 0 | 0 / 0 / 0 |
| `sampling_uniform_1_owned` | 41 | 83 | 125 | 125 | 209 | 19000 | 11434132 | 1 / 0 / 1 | 8 / 0 / 8 |
| `sampling_uniform_1_prepared` | 0 | 42 | 84 | 84 | 167 | 9291 | 18465280 | 0 / 0 / 0 | 0 / 0 / 0 |
| `sampling_uniform_3_owned` | 41 | 125 | 125 | 167 | 250 | 9584 | 10098534 | 1 / 0 / 1 | 24 / 0 / 24 |
| `sampling_uniform_3_prepared` | 0 | 83 | 84 | 84 | 167 | 9958 | 12911395 | 0 / 0 / 0 | 0 / 0 / 0 |
| `sampling_uniform_6_owned` | 42 | 125 | 125 | 167 | 250 | 15000 | 7980934 | 1 / 0 / 1 | 48 / 0 / 48 |
| `sampling_uniform_6_prepared` | 41 | 83 | 125 | 125 | 209 | 9417 | 10750398 | 0 / 0 / 0 | 0 / 0 / 0 |

## Independent review and integration

The runtime offered Luna and Sol. Terra was unavailable, so
`gpt-6.2-sol` handled its architectural and numerical review assignments.
Luna was `gpt-6-luna`. Responsibilities were divided by file and subsystem.

| Assignment | Contribution |
|---|---|
| Luna, Sartre | Position and sampling audit, reusable point and movement storage, physical velocity and numerical tests |
| Sol, Epicurus | Executor audit, active invocation, transactional context, reusable proposals, diagnostics and compact errors |
| Luna, Kepler | Baseline investigation, prepared validator templates and SDK extension fixtures |
| Sol, Pascal | Native workload registry, sampling and execution fixtures, matrix generator and verification probes |
| Luna, Harvey | Thread-local allocation assertions and owned/prepared partition comparisons |
| Independent Luna reviews | Executor commitment, ordered events, partial time and capacity tests, plus separate benchmark scope and activation review |
| Independent Sol review | Extreme-scale circular and affine derivatives, custom-unit last-owner release, endpoint and allocation probes |
| Luna, Averroes and Dewey | Independent custom-unit release and derivative regression suites |

Usage limits interrupted early follow-up assignments. Fresh reviewers completed
the cross-checks. The executor reviewer found no commitment or continuation
defect. The benchmark reviewer requested an isolated activation check, now
covered by a zero-budget call that verifies the start event. The numerical
reviewer found a circular third-derivative overflow that made success depend
on the velocity switch. Projecting onto the axis first avoids the spurious
overflow. Unrepresentable optional third derivatives remain unavailable.
Genuine derivative errors reject all modes. Affine acceleration now uses
overflow-aware scaling to preserve zero on an extreme displacement.

The reviewer also reproduced two frees when a direct buffer replaced the last
owner of a custom unit. Explicit clearing moves these releases outside sampling.
The prepared executor clears references before reclamation. Tests cover a
custom unit, reclamation, dwell and a following millimeter line. Integration
also preserved typed sampling causes in preallocated storage, restricted paused
velocity observations after repreparation, exercised the existing Hermite law
and added checks for instantaneous chains and faults after partial progress.

The principal agent set the contracts and budgets, integrated the shared
executor and standard primitives, reviewed the implementation and benchmark
scope, ran the baseline and release comparisons, and verified the complete
workspace, simulation, documentation and history.

## Verification

The following commands passed. The ordinary workspace run reported 673
passes and one ignored stress case. The all-targets run reported 671 passes
and the same ignored case. Both documentation tests passed separately.
The release stress invocation explicitly included the ignored case.

```sh
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cargo check --workspace --all-targets --all-features --locked
cargo clippy --workspace --all-targets --all-features --locked -- -D warnings
cargo test --workspace --all-targets --all-features --locked
cargo test --workspace --doc --all-features --locked
cargo build --workspace --all-features --locked
cargo test -p boundless-benchmark
cargo build --release -p boundless-benchmark
cargo run --release -p boundless-benchmark -- list
cargo run --release -p boundless-benchmark -- run --profile smoke --worktree --no-save
cargo test --release -p boundless-standard --test cam_stress -- --include-ignored --nocapture --test-threads=1
cargo run -p boundless-sim --example prepared_interpolation
cargo build -p boundless-sim --examples
cargo test -p boundless-benchmark --test prepared_unit_release --test prepared_allocation --test prepared_workloads \
    -p boundless-standard --test prepared_derivatives --test prepared_capacity --test prepared_equivalence \
    --test group_integrity --test s_curve_math --test s_curve_planning --test contour \
    -p boundless-sdk --test zero_acceleration --test sequence_extensions --test prepared_extensions \
    -p boundless-core --test reusable_sampling
```

An initial Clippy objection to a redundant test result wrapper was fixed.
A stale local Cargo check artifact lacked `clear_velocity`. Both a clean
target check and a refreshed default-target check passed. The existing
duplicate example name warning remains. No required verification is pending.

The dedicated run passed 99 tests. These included 12 complete-cycle allocation
tests, three custom-unit ownership tests, four workload checks and six capacity
tests. The SDK rejection test checks ignored empty and duplicate submissions,
invalid diagnostics, invalid time and failed finalization. Abort observes the
prior position and clock. The axis matrix includes 1, 3, 6, 12 and 32. Deterministic motion tests
compare a single large budget, 1 ms partitions, variable partitions and exact
joins. Boundary observations and final state are comparable across partitions.
Invocation-dependent custom feedback is outside that equivalence claim.
The release CAM suite passed both tests through 100,000 programmed blocks.

Prepared XYZ reached exactly [30, 40, 10] mm after 2,599 S-curve cycles or
2,397 blended trapezoid cycles. The CLI linear trace from [0, 0, 0] to
[10, 20, 30] contained 2,001 samples from 0 to 2,000,000,000 ns at 1 ms.
The feed, mixed timing, rotary, sequential, custom path, multidimensional,
contour comparison and S-curve comparison examples ran in scratch storage.
Inspection confirmed stationary zero velocity, angular units, empty custom
path velocity fields and five-axis interpolation.

## Real-time boundary and next milestone

The transition bound T limits accepted completions and invocations, including
zero-time work. With V validators and P proposed positions the built-in checks
inspect at most T × V × (P + 1) positions, each with a configured number of
axes. Coordinate copies and derivative evaluation scale with those axes.
Application callback complexity, dynamic metadata comparisons, arbitrary
destructors and external synchronization still require independent bounds.
The ordinary prepared loop requires no application mutex. Shared unit and
cause ownership can use atomic reference counting. Rich diagnostic
materialization can initialize a OnceLock. Allocator locks during setup or
cleanup, cache misses, page faults and preemption remain system concerns.

The measured fractions of 1 ms cover kernel calls on one development host.
The maximum observed latency is a sample statistic. No worst-case latency,
guaranteed spare capacity or hard real-time qualification has been established.
A future runtime adds scheduling, deadline handling and setpoint transfer.
Fieldbus round trips, operating-system jitter, physical drive behavior and
feedback were outside the experiment. No physical safety claim is made.

Next, build a hardware-independent cyclic runtime and Hardware Abstraction
Layer with a virtual backend. Exercise setpoint delivery, delayed cycles,
explicit deadline and resource policies, and off-cycle reclamation before
connecting physical drives. Preserve explicit logical time and plan ownership.

## Local history

The follow-up [execution performance report](EXECUTION_PERFORMANCE_REPORT.md)
reproduces the twelve-axis large-pool regression, isolates its cold fault
reservation effect, and records the compact validator implementation. The
historical measurements above are retained unchanged.

```text
b74dfd6 docs(execution): record complete tick and transition baselines
9e86fe5 feat(math): copy validated coordinates into existing point storage
cab6d1a feat(motion): reuse checked movement and velocity storage
ec06905 feat(execution): share bounded prepared and owned interpolation
8371b20 test(execution): enforce prepared resource and motion invariants
7a40e2b test(sdk): exercise prepared extensions and external motion laws
3242050 feat(sim): demonstrate prepared XYZ interpolation
5656845 feat(benchmark): measure prepared sampling and execution costs
cac71d3 test(sdk): verify rollback on invalid prepared callbacks
docs(execution): specify prepared interpolation and report results
```

The last line identifies the commit containing this report. All commits
are local on main. The final tracked tree is clean. The original 90 untracked
entries remain. No generated definitions, databases, viewers, traces or
profiling outputs were added. No history was rewritten or pushed.
