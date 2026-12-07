# Architecture

## Crate responsibilities

| Crate | Responsibility | Dependencies |
| --- | --- | --- |
| `boundless-math` | Scalar, dynamic-dimensional vectors and points, elementary operations, validation, and math errors. Independent of motion concepts. | No Boundless dependencies |
| `boundless-core` | Axis model, path geometry, geometric metrics, motion programming and planning, temporal interpolation, and analytical kinematics. | `boundless-math` |
| `boundless-sim` | Simulation configuration, virtual time, movement execution, trace recording, and export. Reuses production core interpolation. | `boundless-core`, `boundless-math` |
| `boundless-sdk` | Thin developer-facing facade, deliberate re-exports, prelude, extension contracts, and examples. Simulation is on by default and feature-gated. | `boundless-math`, `boundless-core`, optional `boundless-sim` |
| `boundless-cli` | Argument handling, simulation orchestration, export, and user-facing summaries through the SDK. | `boundless-sdk` |

Keep dependencies acyclic and directed inward as shown above. The CLI delegates all coordinate and interpolation work to the SDK.

## Execution flow

A linear movement request supplies endpoints and `MotionTiming`. In core, `MotionPlanner` resolves feed through a `PathMetric`, or uses the supplied duration directly. The resulting `TimedMovement` maps explicit elapsed time to normalized progress and calls the public geometry contract. Geometry extensions can construct a timed movement directly. The simulator advances the global virtual clock and records commanded positions and available velocities, including exact movement endpoints. Trace serialization lives in simulation export modules. The CLI reads planning results through the SDK’s trace metadata.

Core separates the model into `motion/timing`, `motion/metric`, `motion/planning`, the geometry and interpolation modules, and `motion/commanded_velocity.rs`. Planning depends on the metric contract and produces the existing execution type. The SDK exposes these types with or without simulation.

## Invariants

- Keep mathematical representation independent from machine and hardware concepts.
- Pass elapsed time and numerical inputs explicitly. Scheduling belongs to callers outside the core.
- Support runtime-defined dimensionality with indexed coordinate calculations.
- Reuse the production core interpolator in simulation.
- Keep the SDK a facade over the domain types.
- Add crates when their implementation milestone begins.
- Treat real-time execution and physical hardware integration as future work.
