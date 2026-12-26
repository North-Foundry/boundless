# Prepared execution

Use `MotionExecutor::tick` for an owned step and `snapshot` for a retained
copy. Both may allocate. For bounded interpolation, finish geometry, constraint
projection, look-ahead, profile fitting and queue construction first. Then call
`prepare` and `tick_prepared`. Both ticks use `MotionExecutor::advance` and the
same FIFO, lifecycle, time, validation, commitment and group protection rules.
See the [compiled simulation](../../crates/boundless-standard/examples/prepared_interpolation.rs)
and [measurement report](../../EXECUTION_REPORT.md).

## Both interfaces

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

## Reservation and ownership

Preparation derives dimensions from the committed position. No fixed axis
limit applies. It checks every active and pending primitive's
`supports_prepared` capability, captures pending names, prepares validators and
reserves executor-owned storage. It returns `UnsupportedPrimitive(id)` for
unprepared behavior or `Capacity` on failed explicit vector reservations.
Ordinary setup allocations still depend on sufficient process memory.
The initial position is checked at construction. Movement compatibility and
continuity are checked at activation and proposal compatibility at submission.

For a finite queue of N entries including active work, the following limits
suffice to drain it in one call when the primitives can finish in that budget.

| Field | Scope | Sufficient reservation |
|---|---|---|
| `events` | Ordered records per call and corresponding position slots | 2N + 1 |
| `proposals` | Waypoints per invocation, excluding the committed start | 1 for timed movement, 0 for dwell, largest complete chain for custom work |
| `retirements` | Completed or failed entries retained between drains | N |
| `transitions` | Completions per call, including zero-time completions | N |
| `velocity` | Request physical velocity when available | Boolean, independent of progress |

Zero is valid for each count. Before touching an entry the executor needs space
for a possible start if inactive, a completion or fault, and terminal completion
if last. It also needs a transition and retirement slot, even if the entry might
remain running. An empty running queue needs only a terminal event slot.
This conservative check avoids speculative execution or loss of events.
With T transitions there are at most T invocations, each submitting at most
P waypoints to V validators. Each validator runs at most once per invocation
and can inspect the complete chain. Built-in limit checks scan at most P + 1
positions per invocation. Axis count, axis metadata, primitive names, policy
and callback work also affect cost.

## Outcomes and continuation

`tick_prepared` accepts running or paused executors. Other states return
`InvalidState`. A missing workspace returns `NotPrepared`. Neither advances time.
A returned step borrows the executor until its last use. Read all required
observations before the next mutable operation. Each call resets the event
count. Retain the IDs from `TimedMovementPrimitive::enqueue_plan` and use
the matching movement index with `MotionPlan::source` to resolve block or
blend provenance. Compact events carry identity where applicable and logical
time. `completion_position(event_index)` borrows the exact boundary command.
Active name, elapsed time, progress and optional velocity describe active work
only. A terminal step has no active diagnostics.

| Outcome | Caller action |
|---|---|
| `Complete` | Inspect state and unused time. A pause consumes nothing. A drained queue may leave time unused. |
| `EventCapacity` | Consume the emitted prefix. Retry with remaining time after the buffer resets, or reprepare if one invocation cannot fit. |
| `RetirementCapacity` | Reclaim retired entries outside interpolation or increase capacity through preparation. |
| `TransitionLimit` | Carry remaining time to a new call or reprepare with a larger bound. |
| `Faulted` | Inspect `fault()` and the fault event. Reset before reuse. |

For every step, consumed plus remaining equals the supplied duration.
Logical time advances only by accepted consumption. A running invocation must
consume the entire offered duration. A positive budget ending exactly at a
boundary leaves the next activation for the next call. Zero-time motion cannot
change coordinates. Prepared calls use the transition limit in place of the
owned tick's 1,024 zero-time completion guard. No clock, catch-up, deadline or
physical stopping policy runs here.

`clear_pending` retains the queued suffix of a started group, including between
members after a capacity stop. Pause and resume preserve active state.
Successful enqueue, reset and the owned tick invalidate preparation. Repreparing
between calls can change limits and release prior retired work. Reset preserves
the last committed position, time and next ID. Clearing, resetting, repreparing,
reclaiming or dropping the executor can run destructors. Keep them outside
interpolation. `reclaim_retired` destroys completed and failed entries including
owned movements and names, keeps vector capacity, and returns the count.
Borrowed plans remain owned by their callers.

## Proposals, sampling and faults

One invocation can submit one nonempty ordered chain and one diagnostic
report. Invalid or duplicate submissions are latched even if ignored. Excess
waypoints cause terminal `boundless.execution.proposal_capacity` because a
callback may have advanced its private state. No truncated chain is accepted.
The executor checks time, all positions and diagnostics, invokes validators in
registration order, and finalizes a completion before committing the target.
Rejection keeps the accepted prefix, aborts against the prior position, retires
the failing primitive, and attaches identity and logical time to its fault.
Position limits preserve the typed cause and axis details via one prebuilt
single-use violation and a separate incompatible-space diagnostic. The
violation reserves the longest bounded axis name and optional custom unit
during preparation. A rejection fills axis identity, boundary, value, bound,
name and unit without allocating. Custom-unit buffers are moved into the fault
only for a custom-unit rejection and are restored by the next preparation.
Prepared sampling failures use fixed categories and text and retain the
first underlying MotionError in a reserved shared slot. Formatting and explicit rich
`PrimitiveError::diagnostic` materialization can allocate.

`MovementBuffer::new` allocates scratch, checked position and velocity storage.
`TimedMovement::sample_into` evaluates one profile sample, returns that sample
including optional derivatives, and writes position and requested physical
velocity. Exact endpoints bypass interior geometry. Failed sampling hides stale
velocity and preserves the prior position. Unknown derivatives remain absent.
Suppressing velocity publication still performs fallible displacement and
curve derivative checks so that diagnostic selection cannot bypass rejection.
Dwell reports known zero axis velocity when selected. The executor exposes
progress and velocity, while acceleration and jerk remain profile observations.

When directly reusing a MovementBuffer, keep the source movement alive until
its custom path unit has been replaced, or call `clear_velocity()` outside
interpolation before reuse. Otherwise replacing the last shared unit can
free its string and reference-counted allocation. The executor clears these
references while the movement is retained, before deferred reclamation.

## Verified scope and trust

The counted standard paths include preplanned `TimedMovementPrimitive` with
first-party linear and circular geometry and supported uniform, trapezoidal and
S-curve timing, plus `Dwell`. The measured ticks, transitions, completion,
borrowed reads, standard limit fault and resource stops have zero allocations,
reallocations and deallocations. Prepared diagnostic storage is recycled and
retired entries keep movement resources alive. `LinearMovement` plans at
activation and is rejected. Planning, preparation, owned output, cloning,
formatting and cleanup may allocate or release memory.

The compiler enforces lifetimes and read-only lifecycle contexts. Capability
opt-in defaults to false. It cannot certify external primitives, paths, profiles,
validators, error payloads or destructors. Keep their work bounded and avoid
allocation, blocking and final-owner releases. Use `command_position_ref`,
`command_positions_ref`, `command_movement`, `report_stationary` and
`report_diagnostics_ref`. Retain custom unit owners through retirement. Owned
submissions can release their backing storage immediately. Validator
`prepare` runs outside the cycle. The default `validate_prepared` delegates
to `validate`. Test each extension with its actual allocator and runtime.
A zero count on the measurement thread establishes no physical deadline.

## Stream-owned workspaces

[StreamingPlanner](streaming.md) takes an empty idle executor and reserves
the workspace once. It requires at least three event slots and one proposal,
retirement and transition slot. An ordinary executor may still use smaller
capacities. Only the private validated suffix transaction may replace future
stream entries and their prepared names between ticks. Normal queue edits
still invalidate preparation. Reclaim outside the borrowed step lifetime.
