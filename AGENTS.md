# Project instructions

This is the single project instruction entry point. Read the applicable documents in `.agents/docs/` before making changes, and keep those documents and this index synchronized.

- [project.md](.agents/docs/project.md) — purpose, current scope, capabilities, and direction.
- [architecture.md](.agents/docs/architecture.md) — crate responsibilities, dependencies, and execution flow.
- [code-style.md](.agents/docs/code-style.md) — Rust source organization, naming, documentation, and error handling.
- [mathematics.md](.agents/docs/mathematics.md) — numerical types, vectors, points, operations, validation, and tolerances.
- [kinematics.md](.agents/docs/kinematics.md) — mechanical graphs, joints, frames, transmissions, constraints, tasks, Jacobians, solvers, and reference machines.
- [solvers.md](.agents/docs/solvers.md) — dense least-squares contract, workspaces, algorithms, numerical limits, and kinematic integration.
- [axes.md](.agents/docs/axes.md) — axis identity, kinds, ordering, spaces, and positions.
- [motion.md](.agents/docs/motion.md) — geometric paths, motion planning, interpolation, and timing.
- [path-planning.md](.agents/docs/path-planning.md) — block permissions, geometric strategies, circular tolerances and nonlinear projection.

- [s-curve.md](.agents/docs/s-curve.md) — affine jerk-limited profiles, quantized fitting and reachability.
- [planning.md](.agents/docs/planning.md) — coordinated batches, motion laws, look-ahead, junctions and execution.
- [streaming.md](.agents/docs/streaming.md) — bounded affine windows, incremental selection, certification, and publication.
- [execution.md](.agents/docs/execution.md) — executor lifecycle, states, time accounting, and snapshots.
- [prepared-execution.md](.agents/docs/prepared-execution.md) — prepared workspace, capacities, borrowed observations, event continuation, and verified allocation boundaries.
- [primitives.md](.agents/docs/primitives.md) — execution contracts, lifecycle, and standard primitive crate boundary.
- [cursors.md](.agents/docs/cursors.md) — reusable bidirectional path cursors and distance advancement.
- [trajectories.md](.agents/docs/trajectories.md) — connected segments, trajectory construction, and traversal.
- [validation.md](.agents/docs/validation.md) — mandatory proposal checks, axis limits, and custom validators.
- [diagnostics.md](.agents/docs/diagnostics.md) — structured motion faults, codes, sources, and details.
- [simulation.md](.agents/docs/simulation.md) — virtual time, bounded generic execution, trace observation, and deterministic sampling.
- [trace-format.md](.agents/docs/trace-format.md) — trace records, CSV, metadata, timestamps, and versioning.
- [benchmarking.md](.agents/docs/benchmarking.md) — historical benchmark definitions, checkpoints, worker protocol, measurement, storage, and comparison.
- [performance.md](.agents/docs/performance.md) — performance policy, measurement discipline, and regression expectations.
- [sdk.md](.agents/docs/sdk.md) — public extension API, standard implementation boundary, integration, and examples.
- [testing.md](.agents/docs/testing.md) — test organization, required coverage, and verification commands.
- [roadmap.md](.agents/docs/roadmap.md) — completed work, current functionality, deferred work, and next increments.
- [commits.md](.agents/docs/commits.md) — Conventional Commits and incremental change workflow.
