# Architecture

## Crate responsibilities

| Crate | Responsibility | Dependencies |
| --- | --- | --- |
| `boundless-math` | Scalar, dynamic-dimensional vectors and points, elementary operations, validation, and math errors. Independent of motion concepts. | No Boundless dependencies |
| `boundless-core` | Axis model, path geometry and contracts, temporal motion profiles, profile generation and sample validation, motion programming and constrained planning, per-axis kinematic limits and normalized projection, behavioral execution, validation contracts and typed limits, temporal interpolation, analytical kinematics, and the shared Euclidean linear-length measurement. | `boundless-math` |
| `boundless-sdk` | Public extension API, deliberate re-exports, prelude, profile and kinematic contracts, execution, validation, diagnostics, and reusable geometry toolkits. | `boundless-math`, `boundless-core` |
| `boundless-standard` | First-party implementations of SDK contracts: constant-velocity and trapezoidal profiles, trapezoidal generation, linear and timed movement primitives, dwell, position-limit validator, and Euclidean metric. | `boundless-sdk` |
| `boundless-sim` | Simulation configuration, bounded virtual observation, trace recording, and export. Uses SDK execution APIs and the standard borrowed timed primitive. | `boundless-sdk`, `boundless-standard` |
| `boundless-cli` | Argument handling, simulation orchestration, export, and user-facing summaries. | `boundless-sdk`, `boundless-sim` |
| `boundless-benchmark` | Declarative historical benchmark definitions, versioned workloads, measurement worker, detached Git worktree orchestration, build caching, structured history, and regression comparison. | `boundless-sdk`, `boundless-standard`, `boundless-sim` |

Keep dependencies acyclic and directed inward as shown above. The SDK exposes
the public extension contracts over core. Standard implements those contracts
through the SDK. Simulation and the CLI compose the SDK with standard
implementations. Applications depend on the SDK for their own primitives and
validators, and on standard for ready-made implementations they use.

## Execution flow

A linear movement request supplies endpoints and `MotionTiming`. In core, `MotionPlanner` resolves feed through a `PathMetric`, or uses the supplied duration directly. Unconstrained planning composes the path with uniform progression. Explicit constrained planning projects per-axis kinematic limits onto normalized progress, combines them with the requested feed, and asks a supplied `MotionProfileGenerator` for a temporal profile. The resulting `TimedMovement` maps explicit elapsed time through that profile and calls the public geometry contract. Geometry extensions can construct a timed movement directly or compose any public profile.

`MotionExecutor` runs an ordered queue of native or borrowed external
`MotionPrimitive` values using caller-supplied `Duration` budgets. Each
invocation stages a proposal; the configured `ValidationPipeline` checks it
before the executor commits its target and consumed logical time. Core
execution owns lifecycle and validation semantics but does not schedule against
wall time. The simulator is a separate bounded observer: it uses SDK execution
APIs and the standard timed primitive, then records positions, available
velocities, and exact endpoints. Trace serialization lives in simulation
export modules. The CLI reads planning results through simulation trace
metadata.

Core separates the model into `motion/timing`, `motion/metric`,
`motion/profile`, `motion/kinematics`, `motion/planning`, `motion/primitive`,
`motion/execution`, validation, geometry and interpolation modules, and
commanded-motion diagnostics. Standard supplies first-party implementations
against SDK contracts. Core owns `euclidean_linear_length`, shared by planner
and `TimedMovement` defaults. The SDK re-exports the extension-facing core API.
Simulation remains a separate observer crate.

Benchmarking is a separate development tool. Definitions under
`testing/benchmarks/` select versioned Rust workloads and ordered Git
checkpoints. The orchestrator resolves immutable commits, builds the benchmark
worker in detached temporary worktrees, and runs the worker in a separate
process so process startup and compilation never enter interpolation timing.
Production crates never depend on `boundless-benchmark`. Historical API
compatibility is confined to the benchmark infrastructure; benchmark-specific
branches and compatibility aliases are not allowed in production crates.

The focused contracts are documented in [execution.md](execution.md),
[primitives.md](primitives.md), [validation.md](validation.md), and
[diagnostics.md](diagnostics.md). Reusable distance geometry is covered by
[cursors.md](cursors.md) and [trajectories.md](trajectories.md).

## Invariants

- Keep mathematical representation independent from machine and hardware concepts.
- Pass elapsed time and numerical inputs explicitly. Scheduling belongs to callers outside the core.
- Support runtime-defined dimensionality with indexed coordinate calculations.
- Reuse the production core interpolator in simulation.
- Keep the SDK as the public extension surface over core domain types.
- Implement standard behavior through the same SDK contracts used by external extensions.
- Add crates when their implementation milestone begins.
- Treat real-time execution and physical hardware integration as future work.
