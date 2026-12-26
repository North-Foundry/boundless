# Public reactive traversal sequences

## Build and activate

Use the [SDK contracts](../../crates/boundless-sdk/src/traversal.rs) for
geometry, attempt settings and owned observations. A strategy creates
`TraversalSequence { items }` in its chosen order. Each `TraversalItem`
combines one `TraversalPath` with a `TraversalConfig`. A one-item sequence
provides timed traversal with the same retry rules. A timeout does not
terminate the sequence. A stalled item may be retried indefinitely.

Pass the sequence, SDK `AxisKinematicLimits` and an application-specific
`FnOnce(AxisOwnership) -> bool` to `MotionConfig::traversals`. The
[public controller builder](../../crates/boundless-cnc/src/controller/builder.rs)
initializes the bus, binds geometry against stationary feedback and validates
the whole configuration before starting the worker. The callback certifies
direct millimeter mapping and mechanical independence from held slots for
the union of claimed axes. It may borrow startup data. Rejecting the union
returns `Error::Configuration` and releases the bus. No callback runs per tick.

Use one common axis space and origin. Machine IDs determine mapping, so the
machine and geometry orders can differ. The existing line and polyline
trackers reserve all mapped coordinates. Arcs claim their plane and mixed
paths claim their moving union. Unclaimed axes hold the initial reference.
Per-axis limits must satisfy the tracker and cannot exceed machine velocity,
acceleration (including deceleration) or jerk limits.

Call `Controller::start()` or `play()` once. Pause freezes the attempt clock
including braking. Resume or play continues the same attempt. Stop and fault
preserve confirmed flags and inhibit further selection. Prepare a fresh
controller after stop or completion. Program selection, downloads, initial
velocity overrides, software streaming and a second process velocity binding
are unavailable in this mode.

## Path and attempt boundaries

- `Line`, `Polyline`, `Arc` and `Mixed` use the existing core trackers.
  Their continuity and required internal stops are preserved.
- Each independent item must return to the common origin and confirm rest
  before the next item starts. There is no blending between items.
- All entries select the same zero-based numerical HAL channel. A valid
  normalized request in [-1, 1] from exchange N controls the command sent
  at N+1. The positive and negative scales are independent mm/s magnitudes.
  Zero commands controlled braking. Invalid running input causes controlled
  fault braking, including during return. Input never activates motion.
- Reactive ticks include reverse travel, zero demand and stalls. Automatic
  returns, periodic servicing, settlement, dwell and pause do not consume
  the reactive budget. See [attempt timing](platform.md#timed-reactive-traversal)
  and [periodic retraction](platform.md#periodic-retraction-and-dwell).
- A settled endpoint success removes the item from the queue. A settled
  timeout rotates it behind all remaining items. The last success leaves
  the machine at the origin. A future selection policy could choose among
  pending indices only at this settled boundary, with prevalidated state
  and a bounded decision cost. No caller code runs on transitions today.

## Observations

`Controller::traversal_status()` also observes the latest traversal started
in a [mixed program](mixed-operations.md). It returns `None` before the first
such traversal and for modes without traversal support.
For a sequence it returns an owned snapshot in declaration order. The
active index is zero-based. The item outcome is provisional during return.
Use the confirmed completion flags, count and last settled outcome together
with the CNC lifecycle in the registry. A stopped or faulted item can remain
active in the snapshot. A separate registry read can observe a different
report. Intermediate phases can be skipped.

[Publication](../../crates/boundless-cnc/src/cycle/reactive/observation.rs)
uses the existing report channel. On each valid exchange the worker records
only the current item and, at a handoff, its successor. A preallocated batch
keeps one latest update per changed index. If a send fails the worker keeps
the batch for retry. Pool capacity covers the report queue, actor, current
batch and replacement. Storage scales linearly with sequence length for a
fixed queue capacity. Recording and transferring a batch take constant work
on the worker. The actor applies changes in order before acknowledging a
command. The reader lock and snapshot copy are confined to actor and caller.
A failed bus exchange cannot publish an unexchanged reference.

## Executable examples

- [Square with arbitrary order and bidirectional compound path](../../crates/boundless-cnc/tests/traversals.rs)
  uses the SDK, CNC and virtual drives without standard strategies.
- [Standard radial strategy](../../crates/boundless-cnc/tests/radial_traversals.rs)
  runs through exactly the same API. The simulation crate depends on CNC
  only for tests. Standard needs no private controller access.
- [Lifecycle and faults](../../crates/boundless-cnc/tests/traversal_lifecycle.rs)
  and [observed retry stress](../../crates/boundless-cnc/tests/traversal_publication.rs)
  exercise public configuration, publication and cyclic heap accounting.

The [future conical orbit and G2001 design](conical-orbit.md) is deferred.
