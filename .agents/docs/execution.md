# Motion execution

`MotionExecutor<'a>` is the deterministic, synchronous execution kernel. It
owns the FIFO of pending primitives, one active primitive, the last committed
position, a logical `Duration` clock, its validation pipeline, lifecycle state,
and any retained motion fault. Caller-supplied time budgets drive the executor synchronously.

## Construction and queue

`MotionExecutor::new(initial_position)` creates an executor without additional
validators. Use `MotionExecutor::builder()` to provide an initial position and
validators. Build validates the initial position before returning an idle
executor.

`enqueue` accepts native or application-defined `MotionPrimitive` values;
`enqueue_boxed` accepts a boxed primitive. `enqueue_group` appends an entire finite sequence atomically and returns
its IDs in order. Before activation, `clear_pending` can remove the whole group.
Once started, its pending suffix survives a clear, even between ticks at an
exact boundary or while paused. Other pending work is removed. Explicit
reset still aborts and discards all work. Identifiers are assigned in queue order and remain
monotonic across reset. The executor and its validators share a lifetime with
borrowed primitives, so extensions need not be `'static`, `Send`, or `Sync`.

`TimedMovementPrimitive::enqueue_plan` queues the movements of a closed
`MotionPlan` as one protected execution group. Clearing other pending work
cannot split that group's remaining suffix after it starts. A
`MotionFragment` with nonzero endpoint velocity cannot be converted to
`MotionPlan` and has no API exposing its movements for this enqueue path.
Group protection preserves queue integrity; it does not itself verify that
two separately planned fragments have matching physical states.

## Lifecycle

The states are `Idle`, `Running`, `Paused`, `Completed`, and `Faulted`.

| State | Behavior |
| --- | --- |
| `Idle` | Accepts queued work; `start()` enables activation on a later tick. |
| `Running` | A tick may initialize, invoke, complete, and advance through queued primitives. |
| `Paused` | `tick(budget)` is a no-op and returns the entire budget as remaining time. `resume()` preserves active primitive state. |
| `Completed` | The queue drained. New work may be queued and started. |
| `Faulted` | The active invocation failed. The executor retains the fault until reset. The failed tick returns a partial step. |

`pause` is an idealized software pause. `reset` is rejected while running. In
other states it aborts any active primitive, clears active and pending work and
the retained fault, and returns to idle. It retains the last committed
position, logical clock, and next primitive identifier.

## Prepared execution

After queue construction, prepare(ExecutionCapacities) reserves executor-owned
event, proposal, diagnostic, name, and retirement storage.
tick_prepared(Duration) then uses that storage and returns a borrowed
PreparedStep. It shares this executor loop and authoritative semantics with
tick. The owned tick continues to allocate and releases a prepared workspace.
See [prepared-execution.md](prepared-execution.md) for the contract, resource
outcomes, events, and exact guarantees.

## Time budgets

Call `tick(Duration)` to supply logical time. A running primitive must consume
the full positive budget when it remains active; a completing primitive may
consume less and return unused time to the executor. The executor carries that
time through subsequent completed primitives in the same tick.

An explicit `tick(Duration::ZERO)` can activate and drive zero-time work. When
a positive budget is consumed exactly at a primitive boundary, the next
primitive is not activated until a later tick. To bound zero-time completion
chains, an owned tick stops after 1,024 zero-time completions and reports remaining
time in its `ExecutionStep`.

Time uses `Duration` and checked arithmetic. The executor does not promise
real-time scheduling or physical timing accuracy.

## Snapshots, events, and failures

`ExecutionSnapshot` reports committed state: logical time, lifecycle state,
position, active primitive identity and name, elapsed primitive time, pending
count, and available progress or velocity diagnostics. Unknown diagnostics
remain unavailable instead of being reported as zero.

`ExecutionStep` contains the final snapshot for that tick, ordered lifecycle
events, consumed time, and remaining time. Several primitive completions may
occur in one step. If a later invocation faults, `ExecutionError::Faulted`
retains a partial `ExecutionStep` with earlier committed transitions and the
exact time accounting. The failed invocation's candidate position and time
are discarded; arbitrary internal state in third-party code cannot be rolled
back. Faulted work is not automatically retried.

For machine simulation, use the production CNC with the virtual bus described in
[simulation.md](simulation.md).

## Example

This complete example enqueues a native linear primitive and advances it with
an explicit duration. Run the longer mixed sequence with
`cargo run -p boundless-standard --example primitive_execution`.

```rust
use std::time::Duration;
use boundless_sdk::prelude::*;

/**
 * Run a standard linear motion through the public SDK.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("slide").build()?;
    let mut executor = MotionExecutor::new(axes.position([0.0])?)?;
    executor.enqueue(
        boundless_standard::primitives::LinearMovement::builder()
            .axis("slide", 4.0)
            .timing(Duration::from_secs(1))
            .build()?,
    )?;
    executor.start()?;
    let step = executor.tick(Duration::from_secs(1))?;
    assert_eq!(step.snapshot().commanded_position().coordinate("slide")?, 4.0);
    Ok(())
}
```

## Tick partitioning

For deterministic time-driven movements with the same accepted proposals
and no intervening queue or lifecycle changes, splitting the available
logical time preserves the final commanded position, active identity,
executor state, consumed logical time, and ordered start and completion
identities with their logical timestamps. Compare cumulative consumption
and any unspent budget. At an exact boundary a subsequent tick can activate
the successor without consuming time. Compare equivalent activation points
and exclude extra zero-budget calls. Intermediate samples, per-tick event
batches and validator call counts can differ. This property does not extend
to feedback-dependent primitives or validators whose decisions depend on
which intermediate proposals they see.

## Streaming ownership

An exclusive [streaming session](streaming.md) can publish a validated
rest-ending suffix between ticks. The existing active primitive and frozen
queue prefix retain their identities. An empty queue can mean starvation
or synchronization. Check input state and drain reclamation before treating
a program as complete.

## Process I/O during execution

The CNC worker continues HAL exchanges during pause. It samples mapped output
versions before exchange and confirms only successful transfers. Instruction
waits suspend cooperatively during pause; stop and fault cancel waits and
revoke authority. Accepted writes may already have physical effects.
See [process mapping](process-mapping.md) for admission and observation timing.
