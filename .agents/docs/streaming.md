# Incremental affine streaming

For the producer, queue and source handoffs above this planner, see
[streaming mixed operations](mixed-operations.md).

Use the [simulation example](../../crates/boundless-standard/examples/streaming.rs)
for a complete host loop and the [report](../../STREAMING_LOOK_AHEAD_REPORT.md)
for the propagation proof, numerical limits and cost measurements.

## Ownership and calls

Create `StreamingPlanner` with an empty idle `MotionExecutor`, immutable
planner and metric, kinematic limits, motion law, strategy, policy and
`StreamingConfig`. Use connected linear blocks in the same axis space and
metric unit throughout. Geometry is exact. Blending permissions never
authorize geometry changes in this session. Keep all extension configuration
stable, including interior state that affects mathematical answers.

1. Check `remaining_capacity()` before moving a block into `push`. Successful
   pushes assign a monotone source ID, prepare the segment and join, and
   reopen starved input. A rejected push consumes no slot or ID. The argument
   is passed by value. Keep the upstream source until admission succeeds.
2. Push any available micro-batch. `update` selects physical velocities only.
   After it succeeds, `velocities()[0]` is pinned at the entrance to source
   slot `committed()`. The returned certified length starts at that same slot.
   A later input or tick can invalidate the selection.
3. Call `service` outside interpolation, including when input runs low.
   It stages and publishes when required. For separate control, call
   `stage` then `publish` after a true result. Only one candidate can exist.
   Ticks, input edits and commitment changes invalidate it. Retry by staging
   again. Failure leaves the previous queue usable. A permanently invalid
   admitted block can require draining and replacing the session.
4. While running, call `tick_prepared` with a logical budget. Observe the
   borrowed result, consume events and check faults. Drop the borrow and
   call `reclaim` outside the tick. Carry unused time across capacity yields.
   A fault is terminal. A completed queue can receive more work.
5. Signal temporary absence with `starve`, a stop barrier with `synchronize`,
   or permanent closure with `finish`. Service after signaling. Resume a
   synchronized source with `resume_input` only after a full drain. A starved
   source may resume sooner. Only `is_complete` indicates a finished, reclaimed
   program. Logical pause and resume leave the active profile unchanged.

## State and limits

Outstanding slots include unreclaimed completions, active and frozen motion,
a revisable published suffix, and unpublished blocks. `source_id` is stable.
`primitive_id` can change after replacement. `movement` borrows the accepted
fit. `published` counts all accepted slots still held. Retirements release
slots in order and retain one previous endpoint for splice validation.
Use at least three event slots and one slot each for proposals, transitions
and retirements. See [prepared execution](prepared-execution.md).

`FixedWindow` uses a count of unpublished blocks. `AdaptiveWindow` uses
remaining fitted time, a travel estimate, proof length, pressure and whole
movement commitment. Full windows without executable work and explicit
input signals force publication. All accepted queues terminate at rest.
A conservative commitment can differ from unrestricted offline planning.

## Extension obligations

Finite strategies receive the mutable window and both required boundaries.
Incremental strategies get ring views, a retained prefix and a removal count.
Reset on zero retained length, including after failure. Write through
`BoundarySelection::set`, report directional work through `record_work`, and
prove the entire returned prefix for all admissible appends or return zero.
See the [SDK](sdk.md#streaming-extensions) for opt-ins. Custom callbacks
must bound their own allocations and execution. Time preferences and prefix
proofs never replace validation of an executable stop.
