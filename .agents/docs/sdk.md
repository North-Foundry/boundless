# SDK

`boundless-sdk` is the public extension API over `boundless-core` and
`boundless-math`. Import `boundless_sdk::prelude::*` for axis spaces, paths,
temporal profiles, kinematic constraints, planning, execution, validation
contracts, diagnostics, and reusable cursors.
The SDK has no simulation feature and does not depend on the standard
implementations.

Define an `AxisSpace` with its builder and construct absolute coordinates
using `space.position([...])`. Use
`MotionPlanner::new().plan_linear(start, target, timing)` with a `Duration` or
validated `FeedRate`, then call `sample(elapsed, buffer)`, `progress_at`, or
`position_at` on the resulting `TimedMovement`. The direct `LinearPath::new`
and `TimedMovement::new` APIs accept explicit duration.

## Profiles and kinematic planning

Compose geometry with an application profile through
`TimedMovement::with_profile(path, profile)`. Implement `MotionProfile` with a
positive duration and a validated `ProfileSample`. Optional derivatives may be
omitted when they are unavailable; `None` never means zero.

For constrained linear planning, configure per-axis limits and supply a
generator. The planner does not know which profile kind the generator
produces:

```rust
let limits = AxisKinematicLimits::builder(axes.clone())
    .axis(
        "X",
        AxisKinematicLimit::default()
            .with_velocity(120.0)?
            .with_acceleration(1500.0)?
            .with_deceleration(1500.0)?,
    )
    .build()?;
let constraints = project_linear_constraints(
    &axes.position([0.0, 0.0])?,
    &axes.position([120.0, 60.0])?,
    &limits,
)?;
assert_eq!(constraints.max_velocity(), Some(1.0));
```

`MotionPlanner::plan_linear_constrained` accepts the requested feed, limits,
and any `MotionProfileGenerator` implementation. Applications can implement
the generator contract directly and return their own boxed profile.

For connected feed-programmed sequences, create `MotionBlock` values
and call `MotionPlanner::plan_sequence` with axis limits, a `MotionLaw`, and a
`LookAheadStrategy`. The standard crate supplies `ExactStopLookAhead`
and `ForwardBackwardLookAhead`. `MotionPlan` provides
the ordered movements, physical boundary velocities, cumulative end times,
and total duration. Sequence plans start and end at rest, and each movement
retains its programmed feed and geometry. See [batch planning](planning.md)
and the [external cubic example](../../crates/boundless-sdk/tests/sequence_extensions.rs).

For explicit endpoint states use
`plan_sequence_with_boundaries`; it returns a `MotionFragment` that supports
sampling and metadata inspection. Only a fragment with exactly zero velocity
at both ends converts to an executable `MotionPlan`. An external law can implement
`fn guarantees_zero_boundary_acceleration(&self) -> bool { true }`
if it supplies zero one-sided acceleration at both ends of every segment.
The [SDK test](../../crates/boundless-sdk/tests/zero_acceleration.rs)
shows the required samples and rejection of missing guarantees. Existing
laws need no changes. Nonzero acceleration requests remain unsupported. The optional
`plan_sequence_with_diagnostics` and `plan_geometry_with_diagnostics` APIs
return planning-time cap, junction-classification and look-ahead reduction
observations; see [batch planning](planning.md) for what external strategies
can report.

Use `TimedMovement::sample_at(elapsed)` to obtain a coherent
`TimedMovementSample` with position, profile sample, progress, and optional
commanded velocity from one profile evaluation. The standard timed-movement
primitive uses this API. Individual accessors remain available when only
progress or diagnostics are needed.

External geometry implements `Path::axis_space` and `Path::sample`. It must
write all finite coordinates in axis order with exact endpoints. Use
`validate_path_sample` for progress and dimension validation. See
[motion.md](motion.md) for details.

For [contour planning](path-planning.md), pass a `PathStrategy` to
`PathPlanner::plan`, then pass its result to `MotionPlanner::plan_geometry`.
The [complete example](../../crates/boundless-standard/examples/contour.rs)
uses `CircularBlendingStrategy`. Custom curves implement `ArcLengthPath`.
The SDK exposes `Path::local_displacement` for affine extensions that need to
preserve a local direction despite rounded absolute endpoints. If implemented,
that slice must be finite, immutable, ordered like the axis space, drive the
same interior geometry, and agree with stored endpoints within rounding.
The SDK prelude exposes the contracts and `CircularPath`. Supply a single
`MotionLaw` for all axes. Existing laws should remove their former `name`
method and callers should remove `require_axis_law` calls.

## Prepared execution extensions

After queue construction, prepare(ExecutionCapacities) reserves executor-owned
storage for event records, waypoint proposals, physical velocity diagnostics,
and deferred retirement. tick_prepared(Duration) returns a borrowed
PreparedStep instead of an owned ExecutionStep. It shares the same executor
loop, validation, fault handling, time accounting, and protected groups as
tick(Duration). See [prepared-execution.md](prepared-execution.md).

The SDK exposes MovementBuffer for direct reusable sampling. Pass it to
TimedMovement::sample_into to evaluate one profile once and reuse position and
velocity storage. For extension primitives, override supports_prepared and
use borrowed proposal and diagnostic methods. Validators may override prepare
and validate_prepared to prebuild diagnostics. The type system enforces signatures and lifetimes. Preparation checks
primitive capabilities and reserves storage. Activation and submission check
axis compatibility. Custom callback behavior remains trusted. See
[external examples](../../crates/boundless-sdk/tests/prepared_extensions.rs)
and the [Hermite law](../../crates/boundless-sdk/tests/sequence_extensions.rs).

## Extensions and standard implementations

An application implementing its own behavior depends on `boundless-sdk`.
Implement `MotionPrimitive`, `MotionValidator`, `MotionProfile`, or
`MotionProfileGenerator` and supply the value where needed. Applications can
also depend on `boundless-standard` for ready-made `LinearMovement`, `Dwell`,
`TimedMovementPrimitive`, `PositionLimitValidator`, `EuclideanMetric`,
`ConstantVelocityProfile`, `TrapezoidalVelocityProfile`, `TrapezoidalProfileGenerator`, `SCurveProfile` and `SCurveMotionLaw`.

```toml
[dependencies]
boundless-sdk = { path = "../boundless/crates/boundless-sdk" }
boundless-standard = { path = "../boundless/crates/boundless-standard" }
```

`boundless-standard` depends on the SDK surface and implements the same
contracts available to application extensions.

```rust
use boundless_sdk::prelude::*;
use boundless_standard::{LinearMovement, PositionLimitValidator};
```

The SDK exposes `MotionExecutor`, `ExecutionContext`, `ProposedMotion`,
validation contracts, diagnostics, cursors, trajectory toolkits, temporal
profiles, and kinematic constraint utilities. Native standard primitives and
application primitives enter the same FIFO and pass through the same
validation pipeline.

Use `MotionExecutor::new(position)` for an executor without additional
validators, or `MotionExecutor::builder()` to provide an initial position and
ordered validators. Call `start`, then supply logical time with
`tick(Duration)`. The executor and its validators share a lifetime with
borrowed primitives, so an extension may borrow application state without a
`'static` requirement.

For inclusive machine-coordinate bounds, configure `AxisLimits` from the SDK
and construct `boundless_standard::PositionLimitValidator`. The validator
checks initial positions and every proposal automatically.

## Simulation

Simulation lives in `boundless-sim`, which depends on the SDK and standard
implementations. Use `Simulation::builder()` for repeatable traces or
`drive_executor` for a bounded observer around an executor containing external
primitives.

`drive_executor` takes a mutable executor, a positive `Duration` cycle, a
`NonZeroUsize` tick limit, and an `FnMut(&ExecutionStep)` observer. It returns
`RunOutcome` or `GenericSimulationError`, and carries unused cycle time into
the next tick.

Examples are owned by the crate that provides their behavior:

```bash
cargo run -p boundless-sim --example linear_2d
cargo run -p boundless-sim --example custom_path
cargo run -p boundless-standard --example primitive_execution
cargo run -p boundless-standard --example adaptive_movement
cargo run -p boundless-standard --example custom_validator
cargo run -p boundless-standard --example profiled_linear_movement
cargo run -p boundless-sim --example profiled_linear_movement
```

Execution examples from standard print or assert results. Simulation examples
write CSV and JSON trace pairs under `output/`.

## Streaming extensions

The prelude exports `StreamingPlanner`, its configuration, lifecycle,
errors, counters and the [streaming contracts](streaming.md). An existing
finite strategy needs no changes. Implement `LookAheadStrategy::incremental`
to create private per-session state or `certified_prefix` to prove a finite
selection. Incremental strategies return their own proof length. Zero always
declines certification. Opt into `MotionLaw::deterministic` only for repeatable
bounds, durations, fits and endpoint derivatives under unchanged inputs.
