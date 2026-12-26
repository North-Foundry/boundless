# Architecture

## Crate responsibilities

| Crate | Responsibility | Dependencies |
| --- | --- | --- |
| `boundless-math` | Scalar, dynamic-dimensional vectors and points, fixed-size three-dimensional rigid mathematics, dense matrices, and extensible dense least-squares solvers. Independent of motion concepts. | No Boundless dependencies |
| `boundless-bytecode` | Domain-independent typed values, instructions, immutable validated programs, host import metadata, and checked program construction. Defines an in-memory compiler target without binary encoding. | `thiserror` |
| `boundless-vm` | Domain-independent bounded bytecode execution, resource-limited stack machine, generic host-call contract, extensible host registry, program-bound linking, and indexed host dispatch. | `boundless-bytecode`, `thiserror` |
| `boundless-kinematics` | Generic mechanical links, joints, frames, actuators, transmissions, constraints, graph compilation, forward evaluation, tasks, numerical Jacobians, and bounded inverse solving with configurable mathematical solvers. Independent of the motion kernel. | `boundless-math` |
| `boundless-core` | Axis model, path geometry and contracts, temporal motion profiles, profile generation and sample validation, motion programming and constrained planning, per-axis kinematic limits and normalized projection, behavioral execution, validation contracts and typed limits, temporal interpolation, analytical kinematics, and the shared Euclidean linear-length measurement. | `boundless-math` |
| `boundless-gcode` | Word-address syntax, parameter schemas, dialect composition and generic instruction contracts. | State and error support |
| `boundless-compiler` | Resolve source through a supplied dialect and emit indexed VM invocations. | G-code and bytecode |
| `boundless-state` | Typed registry, declarative linking, capability grants, validation and filtered observation. | Serde, JSON and error support |
| `boundless-sdk` | Public extension API, state contracts, deliberate re-exports, prelude, profile and kinematic contracts, execution, validation, diagnostics, bytecode host linking, and reusable geometry toolkits. | `boundless-math`, `boundless-core`, `boundless-bytecode`, `boundless-vm`, `boundless-hal`, `boundless-state`, `boundless-gcode` |
| `boundless-primitives` | Shared implementations for runtime and standard, including motion primitives, profiles, look-ahead and streaming. | `boundless-sdk` |
| `boundless-runtime` | Link application-selected dialects, prepare transactional instructions and stream planned blocks. | `boundless-primitives`, `boundless-sdk`, compiler, G-code, bytecode and VM |
| `boundless-cnc` | Generic cyclic execution, ownership, traversal, retry, settlement and lifecycle. | SDK, runtime, HAL, scheduling and state |
| `boundless-standard` | Conventional handlers, official dialects, machine models, validators, metrics, path strategies and EDM geometry. Reexports the shared primitives under their original names. | `boundless-primitives`, `boundless-kinematics`, `boundless-gcode`, `boundless-sdk` |
| `boundless-sim` | VirtualBus, virtual devices and bounded exchange recording. Uses the public HAL. | `boundless-hal` |
| `boundless-cli` | Configure and run the production CNC with a virtual bus and export observations. | `boundless-cnc`, `boundless-runtime`, `boundless-standard`, `boundless-sim` |
| `boundless-benchmark` | Benchmarking toolkit (`.blb` parsing/discovery, timing, allocation/memory primitives, metrics, reports, history, replay) and Git-aware external runner. | No application crates |

Core defines geometry and scalar motion. CNC applies timing and execution policy
to independent paths with a common origin. Standard EDM and third parties
choose destinations through the same public SDK geometry constructors.
Neither the runtime nor CNC imports application strategies. See the
[public traversal API](strategy-interfaces.md) for sequence submission and
observation. Simulation integration tests depend on CNC through a dev dependency.

Keep dependencies acyclic and directed inward as shown above. The SDK exposes
the public extension contracts over core, math, bytecode, VM host linking,
HAL, [dialects](dialects.md) and [typed state](state-schema.md).
Standard implements those contracts through the SDK. Simulation implements HAL; the CLI connects the production CNC to the virtual bus. Applications depend on the SDK for their own primitives and
validators, and on standard for ready-made implementations they use.

## Execution flow

[Streaming](streaming.md) in core owns the bounded window and one prepared
executor. Standard supplies incremental selectors and publication policies
through the SDK. No executor tick calls a planning strategy.

[Geometric planning](path-planning.md) resolves per-block permissions and
certificates before temporal planning. Core owns the contracts and validation.
Standard supplies exact and circular policies through the SDK. Neither
look-ahead nor the shared temporal law edits the selected path.

[Finite batch planning](planning.md) uses core contracts re-exported by the SDK. Standard supplies the exact-stop and forward/backward strategies and the trapezoidal and [S-curve](s-curve.md) motion laws. Execution receives ordinary timed primitives.

A linear movement request supplies endpoints and `MotionTiming`. In core, `MotionPlanner` resolves feed through a `PathMetric`, or uses the supplied duration directly. Unconstrained planning composes the path with uniform progression. Explicit constrained planning projects per-axis kinematic limits onto normalized progress, combines them with the requested feed, and asks a supplied `MotionProfileGenerator` for a temporal profile. The resulting `TimedMovement` maps explicit elapsed time through that profile and calls the public geometry contract. Geometry extensions can construct a timed movement directly or compose any public profile.

`MotionExecutor` runs an ordered queue of native or borrowed external
`MotionPrimitive` values using caller-supplied `Duration` budgets. Each
invocation stages a proposal; the configured `ValidationPipeline` checks it
before the executor commits its target and consumed logical time. Core
execution owns lifecycle and validation semantics but does not schedule against
wall time. The production CNC owns cyclic execution. The simulator implements the HAL and records successful exchanges; the CLI loads programs and exports traces outside the worker.

Core separates the model into `motion/timing`, `motion/metric`,
`motion/profile`, `motion/kinematics`, `motion/planning`, `motion/primitive`,
`motion/execution`, validation, geometry and interpolation modules, and
commanded-motion diagnostics. Standard supplies first-party implementations
against SDK contracts. Core owns `euclidean_linear_length`, shared by planner
and `TimedMovement` defaults. The SDK re-exports the extension-facing core API.
Simulation remains a separate HAL adapter crate.

Benchmarking is a separate development tool with centralized infrastructure and
decentralized crate-owned implementations and histories. Each crate places
benchmarks under `benches/performance/<name>/` with a matching Rust file, `.blb`
definition and `logs/` directory. The runner resolves full Git commits, creates
detached temporary worktrees for historical subject crates, compiles the current
benchmark implementation against each revision through an isolated harness, and
executes workers sequentially with timeouts and cleanup. Structured Markdown and
JSON reports are generated from one model; dirty results use `.invalid` names
and are excluded from official baselines. Production crates never depend on
`boundless-benchmark`. Historical API compatibility failures are reported as
incompatible revisions; benchmark-specific branches and compatibility aliases
are not allowed in production crates.

`boundless-bytecode` and `boundless-vm` form a domain-independent execution
layer. Programs carry symbolic host imports with exact typed signatures;
`HostRegistry<C>` owns independent application-defined registrations and links
an immutable `Arc<Program>` into program-local handler pointers. `LinkedHost`
snapshots the resolved handlers and binds to the exact program allocation;
`LinkedVirtualMachine` performs indexed dispatch through the existing generic
`Host` contract. Direct `Host` implementations remain supported, and neither
crate defines predefined host functions or CNC concepts.

State linking follows the same collect-then-resolve pattern. A trusted owner
assigns each component an authority, validates declarations and installs one
registry generation. The linked table holds permissions, registration identities
and immutable reset references. Live values stay in the existing registry.
The VM links the host dispatch function separately for each compiled program.
Only the producer evaluates handlers. No cyclic worker looks up state paths,
runs a handler or accesses its registry. The CNC machine publication registry
has a different owner and purpose from programmed state.

The focused contracts are documented in [execution.md](execution.md),
[primitives.md](primitives.md), [validation.md](validation.md), and
[diagnostics.md](diagnostics.md). Reusable distance geometry is covered by
[cursors.md](cursors.md) and [trajectories.md](trajectories.md).

Mechanical kinematics is a separate, independent layer documented in
[kinematics.md](kinematics.md). `boundless-kinematics` compiles generic
mechanical graphs into immutable models shared by independent runtimes. It
provides forward frame evaluation, transmission and constraint contracts,
tasks, numerical Jacobians, and a replaceable inverse solver.
`boundless_standard::kinematics` provides three machine builders using the
public graph API. The builders produce models that implement the
`MachineKinematics` interface from `boundless-kinematics`. Integration of these mechanical models into motion execution and hardware remains pending. The temporal
`KinematicError` and per-axis limits in core remain distinct from the
mechanical `KinematicsError` and joint models.

`boundless-math` owns the dense least-squares contract and its concrete
algorithms. `boundless-kinematics` supplies the augmented damped problem and
never constructs normal equations on behalf of QR or SVD. The solver contract,
workspace lifecycle, numerical limits and selection API are documented in
[solvers.md](solvers.md).

## Invariants

- Keep mathematical representation independent from machine and hardware concepts.
- Pass elapsed time and numerical inputs explicitly. Scheduling belongs to callers outside the core.
- Support runtime-defined dimensionality with indexed coordinate calculations.
- Reuse the production core interpolator in simulation.
- Keep the SDK as the public extension surface over core domain types.
- Implement standard behavior through the same SDK contracts used by external extensions.
- Keep bytecode execution and host linking independent from motion, G-code, hardware, and application context.
- Add crates when their implementation milestone begins.
- Keep physical hardware qualification and real-time guarantees separate from simulated cyclic execution.

## Prepared interpolation

The owned and prepared APIs share MotionExecutor::advance. The executor owns prepared storage and keeps queue and plan lifetimes separate from borrowed step observations.
See [prepared execution](prepared-execution.md) for the full contract.

## Mixed reactive geometry in core

[ReactiveGeometricPath](../../crates/boundless-core/src/motion/reactive_geometric_path.rs)
accepts an ordered sequence of `PathElement::Line` and `PathElement::Arc`.
It owns a prepared `ReactivePolyline` for each maximal contiguous sequence
of lines and a `ReactiveCircularPath` per arc. Both retain their own bounded
scalar tracker and output buffers. One tracker advances on each tick.
The public scalar coordinate and original element index span all blocks.
See [mixed travel](motion.md#mixed-reactive-travel).

## Reactive CNC geometry

The [mapped path generator](../../crates/boundless-cnc/src/cycle/reactive/path.rs)
selects a line, polyline, circular arc or mixed path at setup. The SDK and
runtime re-export the core trackers and `PathElement`. All four use the same `Reactive` implementation of
`MotionSource` and `MotionExecution`. Only the core resolves segment
boundaries. The CNC validates the initial machine references and maps
the resulting axis samples into fixed machine slots. See
[coordinated path preparation](platform.md#coordinated-reactive-path-preparation).

### Cyclic velocity authority

The internal [authority](../../crates/boundless-cnc/src/cycle/reactive/control.rs)
selects the start payload and velocity calculation for `Reactive<G, I>`.
The default keeps the existing command, stream and direct process modes.
An optional statically bound closure uses the current exchange during
`evaluate`. A unit start has no target field. Only the generator can write
references. The worker, HAL, composite coordinator and mathematical trackers
retain their existing contracts. See [cyclic control](platform.md#cyclic-reactive-control).

### Sequential motion operations

The SDK defines ordered operation descriptions and lazy input. A producer
binds and prepares sources outside the worker; CNC dispatches one active
source on the existing worker. See
[streaming mixed programs](mixed-operations.md) for producer ownership, bounded
queues, admission, handoff and observation.
The [instruction context](instruction-context.md) describes the
separate runtime boundary for typed shared state and ordered process effects.

### Reactive traversal sequences

[ReactiveTraversalSequence](../../crates/boundless-cnc/src/cycle/reactive/sequence.rs)
implements `MotionSource` and `MotionExecution` as one worker participant.
Each prepared path retains its mapped tracker and timed authority. Only the
current entry receives lifecycle actions and advances. The queue contains
pending indices in program order. A successful return removes its head
only after settlement. A timeout rotates the head to the back. Both
operations touch a bounded number of slots regardless of sequence length.
No entry is dropped or cloned at the handoff. The worker releases the
prepared collection on teardown.

The SDK owns traversal configuration and status values. CNC prepares these
paths via `MotionConfig::traversals` and delivers sparse, preallocated updates
to the actor through existing reports. Only the actor and external readers
share the snapshot lock. The sequence certifies the union of axes once. Each entry retains origin
references on inactive slots and settles the same union in composition.
Setup stores ordered machine identifiers to reject incompatible bindings
even when the two position batches happen to coincide. See
[sequence execution](platform.md#reactive-traversal-sequences).

### Timed reactive traversal

[TimedTraversal](../../crates/boundless-cnc/src/cycle/reactive/traversal.rs)
is a single-use velocity authority on `Reactive<MappedPath>`. It owns
its current attempt status and observes the existing scalar state after each successful
running step. The same generator and static ownership survive reversals,
protected joins and the transfer to programmed return. The mathematical
tracker, HAL, worker and composite coordinator have no timer policy.
The source emits its last command before reporting `MotionOutput::Completed`.
Execution acknowledges settlement separately through the existing feedback
checks. See [timing and lifecycle](platform.md#timed-reactive-traversal).

### Periodic retraction within an attempt

An optional policy on each timed traversal borrows the same tracker, axis
ownership and result slot throughout a temporary return. The authority
captures the scalar trigger once and selects either home or an internal
distance on the same path. The typed authority receives the mapped generator
at request and post-step time. It installs the lower bound on expiry and
removes it after dwell, before applying fresh external demand. The core
owns dynamic feasibility and local stop detection. Only an explicitly
configured infeasible-stop fallback selects home. The authority commands
negative speed during return and zero while awaiting confirmation. The
existing reactive settlement gate acknowledges that reference after the
hardware exchange. Its temporary acknowledgement leaves execution Running.
Only the final return can complete the child and rotate the sequence.
The worker, HAL and kinematic generators remain independent of the policy.
See [timer and exchange order](platform.md#periodic-retraction-and-dwell).

### Simulated external motion requests

The external device owns the decision to advance, hold or retract. The
[simulation fixture](../../crates/boundless-cnc/benches/performance/external_control/workload.rs)
supplies a signed fraction on numeric channel zero during each exchange.
The shared `control::Scale` maps that fraction to a velocity via the existing cyclic
authority. The simulator lives in CNC tests and benchmark support.
The HAL retains its generic input image and the kernel retains all
geometric and dynamic decisions. See [normalized input](platform.md#normalized-external-demand).

### Scope of reactive execution

The kernel provides geometry and bounded dynamics. CNC code maps references,
selects velocity authority and owns lifecycle decisions. An external device
must supply process regulation, including any EDM gap control. The simulated
bus exercises exchange ordering and numerical limits. These checks do not
validate real EDM hardware or certify worst-case execution time. Reactive
paths stop at protected joins. Advanced geometric blending, flushing and
orbit generation remain outside this implementation.

## Controller replies at actor exit

The actor owns the sole sender of a lifetime channel. Synchronous request
callers observe its disconnection alongside their own reply. If the actor
exits with a request still queued, its reply sender may remain alive in
the bounded queue. Callers return an already sent result or `Unavailable`.
This signal stays outside the cyclic worker.

## Symbolic process mapping

The SDK collects associations, CNC resolves them, and HAL owns typed channel
layouts. State commits mapped scalars to a bounded atomic handoff under its
existing write lock. The cyclic worker samples one cutoff before exchange and
confirms successful versions directly. A non-cyclic subscriber publishes
the latest input observation. The actor requests lifecycle projections. Reporting does not gate output
delivery or confirmation. Simulation provides signal devices. See
[process mapping](process-mapping.md).

The [executable instruction contract](executable-macros.md) runs at the
ordered execution boundary outside the cyclic worker.
