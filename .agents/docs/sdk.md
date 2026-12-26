# SDK

`boundless-sdk` is the public extension API over `boundless-core`,
`boundless-math`, `boundless-bytecode`, `boundless-vm`, HAL and state. Import
`boundless_sdk::prelude::*` for axis spaces, paths, temporal profiles,
kinematic constraints, planning, execution, validation contracts, diagnostics,
reusable cursors, bytecode program construction, and host function linking.
The SDK has no simulation feature and does not depend on the standard
implementations.

Define an `AxisSpace` with its builder and construct absolute coordinates
using `space.position([...])`. Use
`MotionPlanner::new().plan_linear(start, target, timing)` with a `Duration` or
validated `FeedRate`, then call `sample(elapsed, buffer)`, `progress_at`, or
`position_at` on the resulting `TimedMovement`. The direct `LinearPath::new`
and `TimedMovement::new` APIs accept explicit duration.

The SDK root also exports `OnlineMotion`, `OnlineMotionState` and
`OnlineMotionError` for [single-axis velocity tracking](motion.md#online-velocity-tracking).
The root exports `CircularArc` and `ReactiveCircularPath` for [finite arcs](motion.md#reactive-circular-motion).
`PathElement` and `ReactiveGeometricPath` expose [mixed travel](motion.md#mixed-reactive-travel)
through the SDK and runtime. The SDK also exports
`TraversalPath`, `TraversalConfig`, `TraversalItem`, `TraversalSequence`,
periodic retraction policies and the corresponding status snapshots.
[Traversal configuration and observation](strategy-interfaces.md) use the
same SDK types for all strategies. Mapping and lifecycle belong to CNC.
`ReactiveLinearPath`, `ReactivePolyline` and `ReactiveCircularPath` share `ReactivePathError` and
provide [bounded signed travel](motion.md#bounded-reactive-lines).

## Instruction extensions

Use `boundless_sdk::gcode` for instruction definitions, arguments, handlers
and dialect composition. Implementations can target the SDK's
`motion_context::MotionContext` for general motion capabilities or the
runtime's `InstructionContext` when they need transaction-scoped state.
See [dialects](dialects.md) for a runnable proprietary example. Application
code selects a factory explicitly. Official factories live in standard.

## Process mapping

Use `boundless_sdk::process::ProcessMapping` to associate linked state paths
with typed HAL channels. The CNC resolves permissions at startup. Instruction
`write` accepts a mapped update; `write_transmitted` waits for its successful
exchange. Busy outputs reject writes explicitly. `wait_until` checks the latest
valid input value and does not wait for an edge. See
[process mapping](process-mapping.md) and the [runnable example](../../crates/boundless-cnc/examples/process_mapping.rs).

## Typed state extensions

Use [`boundless_sdk::state`](../../crates/boundless-sdk/src/state.rs) explicitly
to keep registry names separate from motion types. The [state guide](state-schema.md)
covers linking and the owner boundary. The [extension tests](../../crates/boundless-sdk/tests/state_extensions.rs)
show two independent components sharing a modal value and a phase change
between staging and commit.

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

## Host functions and linking

Bytecode host functions use the same public extension path as other Boundless
contracts. A `HostRegistry<C>` is independent and starts empty, with no
predefined or mandatory functions. Applications define their own mutable
context `C` and non-capturing `HostHandler<C>` function pointers. Handlers
cannot capture environments or closures; mutable state shared across handlers
belongs in `C`, which is shared by every function in that registry. Registration
associates an arbitrary non-empty symbolic name with an immutable
`HostFunctionSignature` and a handler. Empty names and duplicate names are
rejected without modifying the registry, as `HostRegistrationError` values.

`HostRegistry::link(&Arc<Program>)` resolves every import by symbolic name in
program import order and validates exact parameter and return counts, types,
and order with no implicit conversions. Linking invokes no handler and returns
an immutable `LinkedHost<C>` containing one resolved handler pointer per
program-local import index, independent of registry registration order. The
linked snapshot remains valid after later registry changes or after the
registry is dropped. `LinkedHost::virtual_machine(config)` creates a
`LinkedVirtualMachine` using the exact linked program allocation;
`LinkedVirtualMachine::from_virtual_machine` checks program allocation identity
once and returns `HostBindingError::IncompatibleProgram` for a different
program. During execution, the wrapper forwards to the existing generic `Host`
contract and indexes the resolved handlers directly with no symbolic lookup,
hash-map access, or allocation. Direct `Host` implementations remain available.
`HostLinkError` distinguishes missing functions, parameter mismatches, and
return mismatches, including the expected and registered type lists.

Host result storage uses `&mut [Option<Value>]`. Every slot starts as `None`
before each invocation. A handler returning `Completed` must set every
declared result to `Some(value)` with the declared type. Missing initialization
faults with `VmError::UninitializedHostResult`, while an initialized value of
the wrong type faults with `VmError::InvalidHostResultType`. Initialization is
checked for all slots before type validation, and neither error commits stack
results or advances the program counter. Explicit boolean `false`, integer
zero, signed floating-point zero, and NaN payloads are ordinary initialized
values. Zero-result handlers receive an empty slice and write nothing.

Concrete direct hosts and the concrete linked adapter are passed through the
generic `Host + ?Sized` execution methods and can be monomorphized, leaving the
registered handler function pointer as the intentional indirect call;
`&mut dyn Host` remains supported. `Value::value_type()` classifies values using
the canonical bytecode `ValueType`.

Host backpressure is preserved: when a handler returns `WouldBlock`, the call
is uncommitted, arguments and program counter are preserved, the instruction is
not counted, partial result writes are discarded before the next attempt, and
no automatic retry occurs. A handler returning `WouldBlock` must not have
committed externally observable effects for that invocation; context mutations
or other side effects performed by a handler are not rolled back by the VM.
Registration and linking may allocate. After VM initialization, ordinary
instructions, direct and linked calls, `WouldBlock`, and reset perform no heap
allocation when the selected handlers do not allocate; result slots use
`Option<Value>`, whose measured layout matches `Value`. Handlers remain trusted
code and are not automatically allocation-free or real-time safe.

```rust
use std::sync::Arc;
use boundless_sdk::prelude::*;

#[derive(Default)]
struct ApplicationContext {
    accepted_operations: i64,
}

fn emit(
    context: &mut ApplicationContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    let ([Value::Integer(operation)], [result]) = (arguments, results) else {
        return HostOutcome::Failed(HostError::new(1));
    };
    context.accepted_operations += operation;
    *result = Some(Value::Integer(context.accepted_operations));
    HostOutcome::Completed
}

let mut builder = Program::builder();
let operation = builder.add_constant(Value::Integer(2))?;
let signature = HostFunctionSignature::new(
    vec![ValueType::Integer],
    vec![ValueType::Integer],
);
let import = builder.add_host_import("application.emit", signature.clone())?;
builder.push(Instruction::PushConstant(operation))?;
builder.push_host_call(import)?;
builder.push(Instruction::Halt)?;
let program = Arc::new(builder.build()?);

let mut registry = HostRegistry::<ApplicationContext>::new();
registry.register("application.emit", signature, emit)?;
let linked = registry.link(&program)?;
let mut runtime = linked.virtual_machine(VmConfig::default())?;
let mut context = ApplicationContext::default();
let outcome = runtime.run(100, &mut context)?;
assert_eq!(outcome.reason, StopReason::Halted);
assert_eq!(context.accepted_operations, 2);
assert_eq!(runtime.stack(), &[Value::Integer(2)]);
Ok::<(), Box<dyn std::error::Error>>(())
```

## Simulation

Use `boundless_sim::VirtualBus` with the production controller. The simulator
implements the public HAL and supports typed process devices and exchange
observation. See [simulation](simulation.md) and the device example.

## Streaming extensions

The prelude exports `StreamingPlanner`, its configuration, lifecycle,
errors, counters and the [streaming contracts](streaming.md). An existing
finite strategy needs no changes. Implement `LookAheadStrategy::incremental`
to create private per-session state or `certified_prefix` to prove a finite
selection. Incremental strategies return their own proof length. Zero always
declines certification. Opt into `MotionLaw::deterministic` only for repeatable
bounds, durations, fits and endpoint derivatives under unchanged inputs.

## Mixed operation sources

The SDK exports `MotionOperation`, `OperationKind` and `OperationStream`
for ordered CNC programs. `OperationStream::new` accepts a sendable exact-size
iterator and the maximum item count of any traversal. The producer pulls
items outside the cyclic worker; adjacent planned chunks share a span. See
[mixed operations](mixed-operations.md) for admission and lifecycle.
