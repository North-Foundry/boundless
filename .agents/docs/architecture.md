# Architecture

## Crate responsibilities

| Crate | Responsibility | Dependencies |
| --- | --- | --- |
| `boundless-math` | Scalar, dynamic-dimensional vectors and points, elementary operations, validation, and math errors. Independent of motion concepts. | No Boundless dependencies |
| `boundless-core` | Axis model, path geometry and contracts, motion programming and planning, behavioral execution, validation contracts and typed limits, temporal interpolation, analytical kinematics, and the shared Euclidean linear-length measurement. | `boundless-math` |
| `boundless-standard` | Built-in linear and timed movement primitives, dwell, position-limit validator, and Euclidean path metric. | `boundless-core` |
| `boundless-sim` | Simulation configuration, bounded virtual observation, trace recording, and export. Reuses core execution and interpolation and imports the borrowed `TimedMovementPrimitive` from standard. | `boundless-core`, `boundless-math`, `boundless-standard` |
| `boundless-sdk` | Thin developer-facing facade, deliberate re-exports, prelude, extension contracts, and examples. Preserves its established root and prelude imports; simulation is on by default and feature-gated. | `boundless-math`, `boundless-core`, `boundless-standard`, optional `boundless-sim` |
| `boundless-cli` | Argument handling, simulation orchestration, export, and user-facing summaries through the SDK. | `boundless-sdk` |

Keep dependencies acyclic and directed inward as shown above. Standard depends on core contracts; core does not depend on standard. The SDK re-exports standard types at its established root and prelude paths. Its `default-features = false` configuration still includes standard and remains free of simulation and serde. The CLI delegates all coordinate and interpolation work to the SDK.

## Execution flow

A linear movement request supplies endpoints and `MotionTiming`. In core, `MotionPlanner` resolves feed through a `PathMetric`, or uses the supplied duration directly. The resulting `TimedMovement` maps explicit elapsed time to normalized progress and calls the public geometry contract. Geometry extensions can construct a timed movement directly.

`MotionExecutor` runs an ordered queue of native or borrowed external `MotionPrimitive` values using caller-supplied `Duration` budgets. Each invocation stages a proposal; the configured `ValidationPipeline` checks it before the executor commits its target and consumed logical time. Core execution owns lifecycle and validation semantics but does not schedule against wall time. The simulator is a separate bounded observer: it uses the executor for timed movements and records positions, available velocities, and exact endpoints. Trace serialization lives in simulation export modules. The CLI reads planning results through the SDK’s trace metadata.

Core separates the model into `motion/timing`, `motion/metric`, `motion/planning`, `motion/primitive`, `motion/execution`, validation, geometry and interpolation modules, and commanded-motion diagnostics. Standard supplies built-in implementations against core contracts. Core owns `euclidean_linear_length`, shared by planner and `TimedMovement` defaults. The SDK exposes its supported types with or without simulation.

The focused contracts are documented in [execution.md](execution.md),
[primitives.md](primitives.md), [validation.md](validation.md), and
[diagnostics.md](diagnostics.md). Reusable distance geometry is covered by
[cursors.md](cursors.md) and [trajectories.md](trajectories.md).

## Invariants

- Keep mathematical representation independent from machine and hardware concepts.
- Pass elapsed time and numerical inputs explicitly. Scheduling belongs to callers outside the core.
- Support runtime-defined dimensionality with indexed coordinate calculations.
- Reuse the production core interpolator in simulation.
- Keep the SDK a facade over the domain types.
- Add crates when their implementation milestone begins.
- Treat real-time execution and physical hardware integration as future work.
