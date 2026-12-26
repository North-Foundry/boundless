# Project instructions

This is the single project instruction entry point. Read the applicable documents in `.agents/docs/` before making changes, and keep those documents and this index synchronized.

- [project.md](.agents/docs/project.md) — purpose, current scope, capabilities, and direction.
- [platform.md](.agents/docs/platform.md) — cyclic motion execution, axis ownership, bidirectional HAL process images and verification.
- [architecture.md](.agents/docs/architecture.md) — crate responsibilities, dependencies, and execution flow.
- [code-style.md](.agents/docs/code-style.md) — Rust source organization, naming, documentation, and error handling.
- [mathematics.md](.agents/docs/mathematics.md) — numerical types, vectors, points, operations, validation, and tolerances.
- [kinematics.md](.agents/docs/kinematics.md) — mechanical graphs, joints, frames, transmissions, constraints, tasks, Jacobians, solvers, and reference machines.
- [solvers.md](.agents/docs/solvers.md) — dense least-squares contract, workspaces, algorithms, numerical limits, and kinematic integration.
- [axes.md](.agents/docs/axes.md) — axis identity, kinds, ordering, spaces, and positions.
- [motion.md](.agents/docs/motion.md) — geometric paths, online velocity tracking, motion planning, interpolation, and timing.
- [path-planning.md](.agents/docs/path-planning.md) — block permissions, geometric strategies, circular tolerances and nonlinear projection.

- [s-curve.md](.agents/docs/s-curve.md) — affine jerk-limited profiles, quantized fitting and reachability.
- [planning.md](.agents/docs/planning.md) — coordinated batches, motion laws, look-ahead, junctions and execution.
- [streaming.md](.agents/docs/streaming.md) — bounded affine windows, incremental selection, certification, and publication.
- [execution.md](.agents/docs/execution.md) — executor lifecycle, states, time accounting, and snapshots.
- [prepared-execution.md](.agents/docs/prepared-execution.md) — prepared workspace, capacities, borrowed observations, event continuation, and verified allocation boundaries.
- [strategy-interfaces.md](.agents/docs/strategy-interfaces.md) — SDK traversal contracts, public CNC activation and observations.
- [executable-macros.md](.agents/docs/executable-macros.md) — executable instruction policies, authority and lifecycle.
- [mixed-operations.md](.agents/docs/mixed-operations.md) — bounded mixed operation streams, ownership, transitions and observation.
- [process-mapping.md](.agents/docs/process-mapping.md) — symbolic HAL mapping, bounded output handoff, input observations and lifecycle projection.
- [process-io-results.md](.agents/docs/process-io-results.md) — operational latency, exchange counts, regressions and measurement limits.
- [state-schema.md](.agents/docs/state-schema.md) — typed state declarations, dependency linking, grants, write phases and filtered observation.
- [instruction-context.md](.agents/docs/instruction-context.md) — programmed state, handler authority, admission, retries and ordered process effects.
- [dialects.md](.agents/docs/dialects.md) — G-code extension contracts, dialect composition and runtime selection.
- [conical-orbit.md](.agents/docs/conical-orbit.md) — future standard conical strategy and G2001 decisions.
- [primitives.md](.agents/docs/primitives.md) — execution contracts, lifecycle, and standard primitive crate boundary.
- [cursors.md](.agents/docs/cursors.md) — reusable bidirectional path cursors and distance advancement.
- [trajectories.md](.agents/docs/trajectories.md) — connected segments, trajectory construction, and traversal.
- [validation.md](.agents/docs/validation.md) — mandatory proposal checks, axis limits, and custom validators.
- [diagnostics.md](.agents/docs/diagnostics.md) — structured motion faults, codes, sources, and details.
- [simulation.md](.agents/docs/simulation.md) — virtual bus, devices, and bounded exchange observation.
- [cli.md](.agents/docs/cli.md) — program execution, options, timeout and trace export.
- [trace-format.md](.agents/docs/trace-format.md) — exchange records, CSV columns, and logical timestamps.
- [benchmarking.md](.agents/docs/benchmarking.md) — `.blb` benchmark definitions, Git-aware runner, shared primitives, reports, logs, and replay.
- [performance.md](.agents/docs/performance.md) — performance policy, measurement discipline, and regression expectations.
- [sdk.md](.agents/docs/sdk.md) — public extension API, standard implementation boundary, integration, and examples.
- [testing.md](.agents/docs/testing.md) — test organization, required coverage, and verification commands.
- [roadmap.md](.agents/docs/roadmap.md) — completed work, current functionality, deferred work, and next increments.
- [commits.md](.agents/docs/commits.md) — Conventional Commits and incremental change workflow.

## Mandatory benchmarking rules

1. All reusable benchmarking infrastructure must reside in `boundless-benchmark`.
2. Before implementing any benchmarking utility, agents must inspect `boundless-benchmark` for an existing implementation.
3. If an appropriate benchmarking primitive already exists, it must be reused.
4. If a required generic benchmarking primitive does not exist, it must be implemented in `boundless-benchmark`, not duplicated inside an application crate.
5. Crate-specific performance benchmarks must reside in `benches/performance/` inside the crate being benchmarked.
6. Every performance benchmark must have its own directory, Rust implementation, `.blb` definition and generated logs.
7. Benchmark reports must be generated by the standardized runner.
8. Agents must not manually fabricate benchmark results or historical reports.
9. Performance claims must be supported by actual benchmark measurements.
10. Historical performance comparisons must use comparable workloads, methodologies and execution environments.
11. Results obtained from dirty source snapshots must not enter the official benchmark history.
12. Historical comparisons must use the Git-aware benchmark runner rather than ad hoc checkout scripts.
13. Agents must report regressions, incompatible measurements and failed checkpoints explicitly.
14. Benchmarking instrumentation must not introduce overhead into production or real-time execution paths.
15. Agents must not modify benchmark workloads merely to obtain better performance results.
16. Benchmarking utilities must be tested before being relied upon for performance claims.
17. Benchmark implementations must derive warm-up, iterations, repetitions, sampling and tolerance settings through `ExternalRequest` and shared `SamplingPlan`/metric primitives; workload-specific scales must be recorded in comparability metadata.
18. Deterministic allocation and memory metrics must not be adaptively resampled, and performance tolerance must never be treated as statistical significance.
19. Replay must restore the recorded workload, implementation and toolkit commits from Git; it must never silently substitute current sources.

## Agent benchmarking workflow

When optimizing a component:

1. Find the relevant crate-owned benchmark and its `.blb` definition.
2. Identify an appropriate compatible baseline (first/last official historical log or a named Git checkpoint).
3. Measure through `boundless-benchmark` / `cargo run --release -p boundless-benchmark -- ...`.
4. Implement the change without changing the workload to favor the result.
5. Re-run the same benchmark and configuration.
6. Inspect every relevant metric, direction, tolerance and comparison status.
7. Identify both improvements and regressions; do not hide failed or incompatible checkpoints.
8. Run the component's functional tests and allocations checks.
9. Treat results as official only when reported `Valid` for a clean committed source snapshot.
10. Report actual measurements, commands, exits and limitations.

Typical operations are documented in [benchmarking.md](.agents/docs/benchmarking.md): compare the current implementation with the first checkpoint, compare `HEAD` with a specific commit, rebuild the full historical progression, replay a saved report, check allocation reductions, and detect regressions.
