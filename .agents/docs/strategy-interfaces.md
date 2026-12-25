# Step 8D.4B: external strategy interfaces

## Scope and current boundary

This is an implementation plan. Standard EDM exposes
`boundless_standard::edm::{RadialVectorConfig, RadialDirection, RadialVectorError, generate_radial_vectors}`;
geometry is obtained through `boundless_sdk`. The generator produces independent
`LinearPath` values. Applications can generate their own destinations and use
the same geometry constructors without depending on the standard crate.

The SDK exports `LinearPath`, `CircularArc`, `PathElement`, the reactive
geometry trackers and `AxisKinematicLimits`. CNC already has private
`ReactivePath::{on_line,on_polyline,on_arc,on_geometric_path}`, `MappedPath`,
`TimedTraversalConfig`, `ReactiveTraversalSequence::new` and associated
status types in `cycle/reactive`. Their constructors require the private
startup `Sample`, machine axes, period and a compatibility check. The sequence
implements private `MotionExecution` as well as public `MotionSource`.
`MotionSource` alone cannot start, pause, stop or publish sequence status.
`ControllerBuilder` currently selects planned, single-axis reactive or
composite motion; it cannot select a traversal sequence.

## Proposed public surface

Add a small owned configuration API in `boundless-cnc`, with documented
public types and reexports at the crate root:

- `TraversalPath`: line (`LinearPath`), polyline (owned nonempty linear
  segments), arc (`CircularArc`), and mixed (owned `PathElement` sequence).
  These variants describe supported geometric primitives, never application
  strategies. Provide constructors accepting the SDK types; validate geometry
  using the existing reactive constructors and supplied axis limits.
- `TraversalConfig`: public configuration corresponding to the existing
  `TimedTraversalConfig` fields: numeric process channel, maximum attempt
  duration, maximum advance and retract velocities, return velocity and
  optional periodic configuration. Expose `PeriodicRetractionConfig` with
  destination (origin or distance), infeasible policy (fault or return to
  origin), interval, dwell and return velocity. Keep these plain values
  separate from mutable traversal state.
- `TraversalItem`: pair one owned `TraversalPath` with its `TraversalConfig`.
  Add `MotionConfig::traversals(items, limits, mechanically_compatible)`
  accepting an owned nonempty list, SDK `AxisKinematicLimits`, and a setup-only
  `FnOnce(AxisOwnership) -> bool`. The caller certifies direct Cartesian
  millimeter mapping and independence of the union from held axes. The
  callback runs once after structural validation and before worker launch;
  it is never called during a cycle. Do not retain borrowed paths or status.
- Expose read-only owned `TraversalSequenceStatus` and per-item snapshots:
  active index, completed count, last outcome, completion flag, attempt count,
  phase, outcome, elapsed times and optional retraction details. Map private
  state to these values rather than exposing references into worker storage.
  Publish through the controller registry's existing snapshot mechanism
  (or a controller read method backed by that mechanism). Specify availability
  and freshness; preserve the final snapshot after completion or fault.
  Do not require callers to borrow mutable status across worker lifetime.

Use existing controller play/pause/resume/stop commands for this mode, with
unit start input. Reject velocity update commands and incompatible program
selection for this mode; the configured process channel is the sole live
velocity authority. A missing or invalid required input follows the existing
controlled braking and fault path. Keep other motion modes unchanged.

## Preparation and ownership

Convert owned configuration to private mapped trackers after bus initialization
provides the stationary command and feedback. Resolve SDK axis names to unique
machine slots exactly as `MappedPath::bind` does; check finite coordinates,
units, axis bounds, dimensions and direct mapping. Check the initial point of
every path against the same commanded origin and settled feedback. Require
consistent machine mapping, period and process channel across entries. Derive
ownership from the union of moving slots, including all arc planes and all
mixed segments; reserve held slots without granting command authority.
Validate the compatibility callback and all timing/velocity/retraction
parameters with the existing checks. Reject the entire configuration on any
failure before launching the worker; shut down the initialized bus on failure.

The sequence owns its prepared trackers and status for the worker lifetime.
Replace the private borrowed status storage with owned storage or a private
adapter that permits snapshots without self-references. Keep mutable worker
state, samples, action channels, synchronization and `MotionExecution` private.
Do not allocate or run user geometry construction in the cyclic path.
Controller publication may copy snapshots outside the cycle; use bounded
preallocated handoff and preserve the existing nonblocking worker contract.

## Lifecycle

Start only from the accepted settled reference. Advance under the required
external input until endpoint or attempt timeout; return along the same path
to the common origin, confirm feedback settlement, and mark success only for
an endpoint reached. Rotate timed-out items to the back and skip completed
items. Complete only after all successes and settlement. Preserve existing
periodic return, dwell and infeasible retraction behavior. Pause and stop
brake through the existing lifecycle; resume retains progress and queue order.
A fault never marks an item complete. Keep timeout accounting, settling timeout,
axis ownership and fault propagation consistent with the existing worker.

## Acceptance

1. An external integration crate using only public CNC and SDK APIs builds a
   square of destinations from one origin, without the standard crate or
   changes to core. A second example passes standard radial vectors unchanged
   through the same configuration. The square is a fixture, not a standard
   strategy.
2. Exercise line, arc and mixed geometry; reject mismatched origins, unknown
   axes, incompatible units, empty sequences, invalid parameters and rejected
   machine compatibility before cyclic execution.
3. Drive deterministic cycles through timeout, retry, success, periodic
   retraction, dwell, pause/resume, stop, missing input and settlement failure.
   Check ordered attempts, completion flags and published terminal status.
4. Check dependency direction: core and CNC build without standard; no EDM
   types enter CNC. Verify existing controller modes and sequence behavior
   remain compatible and check cyclic allocation boundaries.

## Interface decisions for implementation

The proposed builder entry point is
`MotionConfig::traversals(items: Vec<TraversalItem>, limits: AxisKinematicLimits,
compatible: impl FnOnce(AxisOwnership) -> bool + 'a) -> MotionConfig<'a>`.
Use the existing startup lifetime for the check only; consume it before
`Controller::launch` requires a `Send + 'static` execution. Path variants may
be public owned values; build the private trackers only once at startup.
Translate the public configuration into the existing traversal configuration
without changing scalar motion algorithms. Return `Error::Configuration` for
invalid setup, matching current controller construction.

Expose sequence observations as typed owned data from a controller accessor
such as `Controller::traversal_status() -> Option<TraversalSequenceStatus>`.
Return `None` for other modes. Update the published snapshot alongside the
corresponding exchanged command and execution state; a read can lag the worker.
Use the actor/publication boundary to own the copy, with preallocated per-item
storage or bounded handoff on the worker side. No references into cyclic state
escape. Keep fault and lifecycle state visible through the existing registry.
