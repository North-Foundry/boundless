# Motion primitives

A `MotionPrimitive` defines one stateful motion behavior. Native primitives and
application-defined primitives use the same public trait and pass through the
same executor and validation pipeline. The executor does not dispatch by
primitive name or type.

## Lifecycle contract

The trait provides `name`, `initialize`, `tick`, `finalize`, and `abort`:

- `initialize` runs once when a queued primitive activates. It can inspect the
  committed position and axis space, resolve deferred targets, and initialize
  paths or cursors. It does not consume time or publish motion.
- `tick` receives mutable primitive state, a controlled `ExecutionContext`,
  and the available `Duration`. It may submit one position proposal or one
  ordered waypoint chain and return `PrimitiveResult`.
- `finalize` runs once after a completing proposal passes validation. Its
  read-only context contains the validated candidate position. A finalization
  error discards that invocation's candidate and consumed time.
- `abort` observes the last committed position and logical time after active
  execution fails or a paused primitive is reset. It is distinct from
  successful finalization.

Hooks have defaults where no action is required. A primitive must not mutate
executor state, bypass validators, modify the queue, or publish coordinates
outside the proposal channel.

## Proposals and accounting

`ExecutionContext::command_position` submits a target. Use
`command_positions(Vec<Position>)` for a piecewise-linear chain; the committed
start is implied and the final position is the target. A primitive may submit
only once per invocation. Diagnostics can be attached with
`command_position_with_diagnostics` or reported once through
`report_diagnostics`.

`PrimitiveResult::running(consumed_time)` must consume the entire positive
budget. `PrimitiveResult::completed(consumed_time)` may leave time unused or
complete at zero time. Neither result may consume more time than was offered.
Nonstationary zero-time proposals are rejected. A primitive error, invalid
accounting result, or validation failure does not commit its staged position.
The executor cannot roll back arbitrary state held inside a third-party
primitive.

## Built-in primitives

The standard crate provides `LinearMovement` at
`boundless_standard::primitives::LinearMovement` and at its crate root. It
resolves named partial targets at activation and delegates planning to the
existing `MotionPlanner`. Its builder supports `.axis(name, value)`,
`.target(AxisTarget::new(name, value))`, `.targets(...)`,
`.distance_mode(...)`, and the `.incremental()` convenience method. Absolute
coordinates are the default. Incremental values are added to the committed
position at activation. Duration and feed timing are supported.

Constrained feed programming is enabled explicitly with
`.kinematic_limits(AxisKinematicLimits)` together with
`.profile_generator(generator)`. Both must be supplied, and the timing must be
a `FeedRate`. The primitive then calls
`MotionPlanner::plan_linear_constrained` and stores the resulting timed
movement in the same execution infrastructure. It does not duplicate profile
math or write positions outside the executor proposal channel. The standard
`TrapezoidalProfileGenerator` is one possible generator; application
implementations are accepted through the public contract.

`TimedMovementPrimitive` at the same module adapts an existing `TimedMovement`
to the core primitive contract. `Dwell` holds the current position for a
positive duration and reports zero interior axis velocity. Both are also
re-exported at the standard crate root. The timed primitive reports
instantaneous commanded velocities when the composed profile supplies a
velocity derivative, so non-uniform movements expose time-dependent
diagnostics rather than a fabricated constant value.

The complete [standard_only.rs](../../crates/boundless-standard/examples/standard_only.rs)
example uses SDK contracts and standard implementations without the simulator.

`TimedMovementPrimitive::enqueue_plan` appends every movement from a
`MotionPlan` as one atomic queue group, borrowing the plan and returning the
primitive IDs in movement order. Clear pending work before starting to remove
the group. Once started, the pending suffix of that group is protected from
`clear_pending`, including at an exact movement boundary and while paused;
unrelated pending work can still be cleared. Reset explicitly aborts active
work and discards the entire queue. This preserves an already-started planned
sequence from accidental partial clearing, but does not make execution
transactional across primitive failures or provide a physical safety guarantee.

## Prepared capability

MotionPrimitive::supports_prepared() defaults to false. A true declaration
allows preparation to admit the primitive into the bounded executor, but it
is a trusted capability statement rather than a machine-checked proof.
Prepared hooks must use reusable submissions such as command_position_ref,
command_positions_ref, report_diagnostics_ref, command_movement, and
report_stationary when those represent the intended behavior. They must not
plan, format, grow storage, block, or destroy large application state inside
the cycle.

The standard TimedMovementPrimitive and Dwell support this contract.
LinearMovement does not because activation may construct a plan and profile.
Prepared validation calls MotionValidator::prepare once during executor
preparation, then validate_prepared during proposal acceptance. The default
validate_prepared delegates to validate. Custom callbacks remain responsible
for their own allocation and work bounds.

See [prepared-execution.md](prepared-execution.md) for reserved capacities,
events, continuation, trust boundaries, and verified standard behavior.

## External primitive example

An external primitive is trusted Rust code compiled into the host process
and runs with that process's privileges. The kernel cannot guarantee that it terminates,
meets a timing requirement, or avoids panics. The complete adaptive example
implements `MotionPrimitive`, owns a reusable `PathCursor`, and changes signed
velocity without special executor behavior:

- [adaptive_movement.rs](../../crates/boundless-standard/examples/adaptive_movement.rs)
- [adaptive_contour_movement.rs](../../crates/boundless-standard/examples/adaptive_contour_movement.rs)

Run the examples from the workspace root.

```bash
cargo run -p boundless-standard --example adaptive_movement
cargo run -p boundless-standard --example adaptive_contour_movement
```

The contour example traverses multiple segments and reports crossed corners
through one active primitive; it does not enqueue a primitive per segment.

See [execution.md](execution.md) for queueing, lifetime, state, and fault
semantics, and [validation.md](validation.md) for mandatory proposal checks.
