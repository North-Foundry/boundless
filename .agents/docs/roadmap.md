# Roadmap

The motion kernel includes dynamic-dimensional mathematics, configurable axes and partial targets, linear and external geometric paths, explicit-duration and feed programming, extensible temporal motion profiles, per-axis kinematic limits, normalized constraint projection, constrained linear planning, bidirectional path and trajectory cursors, synchronous FIFO execution of native and external motion primitives, ordered motion validation, structured diagnostics, deterministic simulation, and version-two CSV/JSON traces with commanded velocities. The SDK exposes the public extension API without depending on standard implementations or simulation. The CLI supports both timing modes for linear axes.

Completed temporal work includes the object-safe `MotionProfile` and `ProfileSample` contracts, profile sample validation and structured profile errors, composition of paths with arbitrary profiles in `TimedMovement`, affine physical per-axis velocity diagnostics, `AxisKinematicLimit` and `AxisKinematicLimits`, `ProgressConstraints`, `project_linear_constraints`, the `MotionProfileGenerator` extension contract, `MotionPlanner::plan_linear_constrained`, the standard constant-velocity and trapezoidal/triangular profiles, the trapezoidal generator, and constrained standard linear movement. Simulation records time-dependent interior commanded velocities without assuming uniform progression.

Numerical stabilization completed explicit triangular and trapezoidal construction, stable triangular peak calculation, conservative temporal dilation of nanosecond-quantized durations, coherent single-evaluation `TimedMovement::sample_at` observations, robust affine velocity diagnostics, strengthened profile and generator contracts, and deterministic generated profile coverage including phase-boundary and finite-difference checks.

The next increment is an independent reader and validator for version-two traces. It can verify column order, units, timing, boundary semantics, and numerical round trips without changing the engine.

Completed benchmarking infrastructure includes the standalone
`boundless-benchmark` crate, declarative `.bldb` definitions, an initial
workload catalog for mathematics, axes, geometry, profiles, planning, executor
steady state, transitions, validation, end-to-end programs, and simulation,
isolated allocation instrumentation, execution-budget reporting, versioned JSON
history, explicit baselines, comparison policies, and detached-worktree
historical execution with in-memory build reuse.

Deferred temporal work includes S-curve and jerk-limited profile generation, nonzero boundary velocities, look-ahead, corner blending, dynamic feed override, online replanning, constrained fixed-duration planning, general nonlinear path constraint projection, and independent runtime kinematic validation compatible with arbitrary custom primitives. Production curved paths, explicit mixed-unit metric policies, machine kinematics, PLC and process integration, hardware drivers, real-time execution, dynamic loading and visualization remain out of scope. Dedicated performance hardware, persistent historical artifact services, and automated GitHub performance baselines remain future infrastructure work.
