# Roadmap

The motion kernel includes dynamic-dimensional mathematics, configurable axes and partial targets, linear and external geometric paths, explicit-duration and feed programming, extensible temporal motion profiles, per-axis kinematic limits, normalized constraint projection, constrained linear planning, bidirectional path and trajectory cursors, synchronous FIFO execution of native and external motion primitives, ordered motion validation, structured diagnostics, bidirectional HAL exchanges and bounded CSV exchange traces. The SDK exposes the public extension API without depending on standard implementations or simulation. The CLI executes G-code programs on the virtual bus.

Completed temporal work includes the object-safe `MotionProfile` and `ProfileSample` contracts, profile sample validation and structured profile errors, composition of paths with arbitrary profiles in `TimedMovement`, affine physical per-axis velocity diagnostics, `AxisKinematicLimit` and `AxisKinematicLimits`, `ProgressConstraints`, `project_linear_constraints`, `MotionPlanner::plan_linear_constrained`, the `MotionProfileGenerator` and `MotionLaw` extension contracts, connected feed-programmed sequence planning with exact-stop and forward/backward look-ahead, `MotionPlan` cumulative timing, the standard constant-velocity and trapezoidal/triangular profiles, the trapezoidal generator, and constrained standard linear movement. Exchange traces record the commanded and observed velocities supplied by the bus.

Numerical stabilization completed explicit triangular and trapezoidal construction, stable triangular peak calculation, conservative temporal dilation of nanosecond-quantized durations, coherent single-evaluation `TimedMovement::sample_at` observations, robust affine velocity diagnostics, strengthened profile and generator contracts, and deterministic generated profile coverage including phase-boundary and finite-difference checks.

A possible future increment is an independent reader and validator for exchange traces. It can verify column order, units, timing, boundary semantics, and numerical round trips without changing the engine.

Completed benchmarking infrastructure includes the standalone
`boundless-benchmark` crate with crate-owned `.blb` benchmarks and per-benchmark
histories, a dependency-free shared toolkit for timing, allocation/live/peak
measurement, adaptive timing sampling, metric definitions, reliability-aware
comparison, structured reports with toolkit/build/environment provenance,
Markdown/JSON pairs, `.invalid` policy, compatible baseline discovery, true
historical replay from recorded implementation and toolkit commits, and
Git-aware historical execution in detached worktrees with in-memory build
reuse. `boundless-state` is the first migrated crate
(`memory` and `registry`).

Mechanical kinematics completed as an independent crate: fixed-size 3D
mathematics, unit quaternions and rigid transforms, dense matrix and linear
solve utilities, typed model-owned identities, generic joint models including
fixed, prismatic, revolute, helical, universal, planar, spherical and floating
joints, deterministic graph compilation, transactional forward evaluation,
moving-frame relative transforms, actuator transmissions, built-in
constraints, position/orientation/pose/joint-coordinate/composite tasks,
numerical Jacobians with one-sided limit fallbacks, replaceable damped
least-squares inverse solving, extension tests, examples, benchmarks, and
documentation. The bed-slinger, `CartesianXYZCHead`, and `CartesianXYZCTable`
builders are provided by `boundless_standard::kinematics`.

The mathematical solver milestone completed the public dense least-squares
contract and reusable workspace, extracted the historical normal-equations
Cholesky implementation, added deterministic-pivot Householder QR and
one-sided Jacobi SVD with minimum-norm rank-deficient solving, made the
kinematic inverse solver select its mathematical implementation without
changing mechanical logic, added external-solver and numerical reference
coverage, and extended the benchmark catalog with mathematical, complete
inverse and continuous trajectory levels. The default remains normal-equations
Cholesky for backward compatibility; measured results do not justify changing
it automatically.

The numerical robustness and prepared-execution milestone completed public
checked workspace mutation for external mathematical solvers, transactional
output preservation at late numerical failures, scaled SVD reconstruction and
normalized rank decisions, explicit failure when extreme column ranges cannot
be represented under a zero rank threshold, typed mathematical diagnostics in
kinematic solutions, an allocation-free prepared inverse lifecycle with
compatible target and seed updates, independent analytical benchmark references,
structured numerical benchmark details, stronger environment compatibility, and
prepared inverse and trajectory benchmark coverage for every tested solver.

Prepared interpolation now shares one executor loop with the existing owned
API. It provides explicit event, proposal, retirement and transition
capacities, borrowed committed observations, compact ordered events,
transactional reusable proposals, optional physical velocity observations,
bounded resource outcomes and deferred retirement. The standard timed
movement and dwell execute without allocation, reallocation or deallocation
during prepared ticks, phase changes, movement boundaries, protected groups,
and final completion. Reusable movement sampling evaluates its profile once.
Prepared position-limit failures preserve structured typed causes without heap
activity. Allocation and equivalence tests, paired release benchmarks, a
prepared simulation example and an engineering report cover the milestone.

The bytecode layer now defines a domain-independent typed program
representation, incremental bounded virtual-machine execution, and generic
host calls. Applications can register arbitrarily named typed host functions
with their own mutable execution context, link immutable programs into
program-local dispatch tables, and execute through the SDK without predefined
or CNC concepts. Direct `Host` implementations and host backpressure remain
supported. Binary encoding and source-language compilation remain deferred.

The CNC now owns cyclic execution and scheduling through the HAL. VirtualBus exercises the bidirectional process image. EtherCAT, CiA 402, homing and PREEMPT_RT integration remain later increments.

[Contour control](path-planning.md) now supports per-block permissions, exact
stops, symmetric tolerance bounds on Cartesian circular fillets, derivative-based
projection, protected execution groups and source mapping. External strategies
and arc-length curves use SDK contracts. The runtime supports explicitly selected textual dialects.

Motion consolidation also preserves authoritative local affine directions on
trimmed arms when rounded endpoints lose that direction, applies conservative
linear and nonlinear limit projection, and classifies tangent junctions
without an absolute tolerance floor. Finite sequence planning supports
open speeds and law-dependent zero acceleration requests through non-executable `MotionFragment` values;
execution plans remain closed at rest. Optional planning diagnostics report
segment feed/constraint caps, tangent classification, selected boundary speeds,
and look-ahead reductions. Linear-arm trimming is the only built-in geometric
trim representation; arbitrary curve trimming and nonlinear physical jerk planning
remain unsupported.

[Affine S-curves](s-curve.md) support finite jerk, asymmetric limits,
nonzero boundary speeds, exact stops and forward/backward propagation.
Acceleration is zero at every temporal join.

[Bounded affine streaming](streaming.md) supports incremental propagation,
conditional prefix proofs, adaptive publication, and prepared continuation
replacement under one exclusive owner.

[Mixed operation streaming](mixed-operations.md) connects bounded production
to the existing CNC worker and preserves planned lookahead across adjacent
chunks. [Executable instructions](executable-macros.md) add planning policies,
ordered process effects and motion composition without a second controller.

Deferred temporal work includes acceleration-state look-ahead, concurrent publication, streamed blending, dynamic feed override, active-motion replanning, constrained fixed-duration planning, arbitrary-parameter curve projection, and independent runtime kinematic validation compatible with arbitrary custom primitives. Deferred mechanical work includes motion-executor integration, closed-chain execution and general hard-constraint solving, dedicated gantry/CoreXY/robot/hexapod models, and dynamic plugin loading. Deferred mathematical work includes a measured review of the default solver, broader column-scaling experiments, and larger-matrix performance work if industrial workloads require it. Curvature-continuous blending, explicit mixed-unit metric policies, PLC and process integration, hardware drivers, real-time execution and visualization remain out of scope. Dedicated performance hardware, persistent historical artifact services, and automated GitHub performance baselines remain future infrastructure work.

## Bidirectional HAL and simulation

The HAL exchanges typed process images with axis commands and feedback.
The simulation crate supplies virtual drives and devices to the production CNC.
Symbolic mapping now resolves state paths and channel ownership at startup,
validates permissions and delivers mapped writes at the exchange cutoff.
Input observations and lifecycle projection remain outside the worker;
confirmation releases output capacity independently of reporting. The EDM
signal simulator supports manual controls and logical scenarios. See
[process mapping](process-mapping.md) and [simulation](simulation.md).
EtherCAT and CODESYS adapters remain future work.
