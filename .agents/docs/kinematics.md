# Mechanical kinematics

`boundless-kinematics` is an independent mechanical kinematics crate. It
depends only on `boundless-math` and does not depend on `boundless-core`,
`boundless-sdk`, `boundless-standard`, `boundless-sim`, motion primitives,
executors, G-code, hardware, or PLC code. The existing `KinematicError` in
`boundless-core` describes temporal axis velocity, acceleration, and
deceleration limits. This document describes the separate mechanical
kinematics error system, named `KinematicsError`, in the new crate.

The crate is not integrated into motion execution. A host application can use
it to compile a mechanical model, evaluate frames, and solve inverse problems
without importing the motion kernel.

## Graph model

A `KinematicGraph` owns one `ModelIdentity` and ordered collections of links,
joints, frames, actuators, transmissions, and constraints. Every `LinkId`,
`JointId`, `FrameId`, `ActuatorId`, `ConstraintId`, and `TransmissionId` carries
the owning model identity. Supplying an identity from another model returns
`InvalidModelIdentity` rather than resolving by numeric index.

Links are rigid bodies with names. Frames are fixed placements on links; the
engine does not assign special meaning to names such as TCP, workpiece, or
spindle. A joint connects a parent and child link with a fixed parent-to-joint
placement and a variable `JointModel`. The evaluation convention is:

```text
T_world_child = T_world_parent * T_parent_joint * T_joint_child(q)
```

The builder designates the first link as the root unless `set_root` overrides
it. A graph may have arbitrary children per link and multiple independent
mechanisms attached to the root. Spanning-tree joints must form a single
deterministic acyclic traversal from the root; disconnected links and multiple
spanning-tree parents are rejected.

`JointTopology::LoopClosure` records an explicit closure connection. The graph
can represent it, but compilation rejects closed-chain execution with
`UnsupportedTopology`. Loop-closure constraints can be evaluated from a
compiled tree graph, but the initial solver cannot enforce hard constraints.

Subgraph composition uses `insert_graph`. It creates a fixed connection from a
host link to the subgraph root, remaps every identity, remaps built-in
constraint references, and returns a `SubgraphMapping`. A custom constraint
without identity remapping is rejected before the host is modified.

## Configuration coordinates

Joint position dimension and tangent dimension are separate quantities.

| Joint | Position dimension | Tangent dimension |
| --- | ---: | ---: |
| Fixed | 0 | 0 |
| Prismatic | 1 | 1 |
| Revolute | 1 | 1 |
| Helical | 1 | 1 |
| Universal | 2 | 2 |
| Planar | 3 | 3 |
| Spherical | 4 (unit quaternion) | 3 (rotation vector) |
| Floating | 7 (translation plus unit quaternion) | 6 (translation plus rotation vector) |

`KinematicConfiguration` stores concatenated position coordinates and is bound
to a compiled model. Checked updates validate model manifold invariants and
joint limits. Revolute and helical angles are radians and remain unwrapped;
there is no implicit modulo reduction. A spherical configuration uses
`[w, x, y, z]` quaternion components and right-local integration:
`q_next = q * exp(delta)`. A floating joint uses an explicitly documented
product-manifold update; translation increments are in the neutral frame and
rotation increments are right-local. It is not a full SE(3) exponential map.

Box limits apply only to scalar coordinates where the model supports them.
Spherical and floating joints reject component box limits because quaternion
components are not physical rotation bounds. Scalar task and constraint
selection is likewise rejected for those joints.

## Fixed-size mathematics

`boundless-math` also provides `Vector3`, `Matrix3`, `UnitQuaternion`,
`Transform3`, and `DenseMatrix` using `Scalar`. Quaternions use `[w, x, y, z]`
order, Hamilton multiplication, and right-handed rotations. `Transform3` stores
a rotation and translation and follows `point_A = R_A_B * point_B + p_A_B`.
Direction transforms apply rotation only. Fixed-size types do not allocate.
Quaternions `q` and `-q` compare equal under shortest angular distance; the
logarithmic map returns a rotation-vector norm in `[0, PI]` and canonicalizes
the axis sign at exactly 180 degrees.

Lengths and angles are unit-agnostic. The engine assumes the caller uses one
consistent length unit, such as millimeters, and radians for all angular
coordinates and residuals.

## Frame transformations

Frame transforms are absolute from the world/root frame. Two frame queries use:

```text
T_reference_target = inverse(T_world_reference) * T_world_target
```

Both frames may move. `FrameReference::World` is the identity frame at the root
and avoids requiring a dedicated world frame attachment. Relative transforms
are the basis of tool-to-workpiece tasks and do not assume a stationary
reference.

## Compilation and runtime

`KinematicCompiler` validates the graph, assigns deterministic traversal order,
resolves links and frames to indices, assigns position and tangent ranges,
compiles transmission target indices, validates constraints, and records
workspace requirements. `CompiledKinematics` is immutable and shared through
reference counting; independent runtimes can use the same compiled model.

`KinematicRuntime` owns preallocated link and frame transforms plus candidate
storage. A successful `evaluate` commits candidate transforms. Any error
invalidates the workspace (`evaluated` becomes false), so previous successful
transforms are not exposed as if they described the failed configuration.
Forward evaluation and frame queries do not allocate. String lookups and hash
maps are not used during evaluation. A failed evaluation does not become a
plausible zero result.

Allocation-free execution is not a hard real-time guarantee. It does not bound
worst-case execution time, cache behavior, or scheduler latency.

## Actuators, transmissions, and constraints

Actuators are independent coordinate vectors. A `Transmission` maps actuator
coordinates into disjoint selected joint-coordinate ranges. `DirectTransmission`
copy maps equal vectors. `AffineTransmission` implements `q = A * a + b` for
rectangular `A`; inverse mapping is available only for a square nonsingular
matrix, using LU factorization. Other inverse mappings return
`UnsupportedTransmissionInverse`. Transmissions are applied through
`KinematicConfiguration::set_actuator_coordinates`, which validates a
transactional candidate before committing. Recorded actuator values are kept
separate from nominal joint coordinates, and manual joint writes clear them.

Transmission writers may not overlap. The inverse solver operates in explicitly
selected joint tangent coordinates; it does not solve general
transmission-constrained inverse problems.

`KinematicConstraint` is an object-safe external contract with independent
dimension and residual evaluation. Built-ins cover linear coordinate coupling,
frame distance, coincident local points, and loop-closure relative pose.
Constraint evaluation and satisfaction checks are separate from task solving.
The initial solver measures constraint residuals after success but does not
enforce hard equality constraints; requesting a hard policy returns
`UnsupportedConstraint` when the model contains constraints.

## Tasks and Jacobians

Tasks implement `KinematicTask`: dimension, validation, current evaluation,
residual construction, per-component scaling and absolute tolerances, and an
optional analytical Jacobian. Position, relative position, orientation,
relative orientation, pose, relative pose, joint-coordinate, and composite
tasks are provided. Orientation tasks use shortest rotational residuals
`log(inverse(R_target) * R_current)`, never quaternion component subtraction or
Euler angles. The shortest-rotation logarithm has a branch boundary at 180
degrees; finite differences can be ill-conditioned near that boundary.

`JointCoordinateTask` operates on an unwrapped scalar coordinate. A target of
450 degrees remains distinct from 90 degrees. Composite tasks concatenate
components in insertion order and concatenate their scaling and tolerances.
Position and orientation components carry independent per-component scaling,
so linear and angular residuals can use different weights instead of being
combined with identical units.

The numerical Jacobian is `residual_dimension x active_tangent_dimension` and
differentiates through configuration integration, never by perturbing
quaternion components directly. It uses configurable linear and angular central
step sizes. At a joint limit, a valid one-sided derivative is used; when neither
side is valid, evaluation returns `NumericalFailure`. Repeated differentiation
reuses configurations, runtimes, and residual buffers without allocation for
built-in tasks. Tasks may supply a full-tangent analytical Jacobian; when every
analytical result is available, the solver selects the active columns.

## Inverse solver

`KinematicProblem` contains the compiled model, task, seed configuration,
selected active tangent coordinates, joint limits through the compiled model,
constraint policy, and numerical settings. `KinematicSolver` is replaceable.
The included `DampedLeastSquares` solver:

1. Validates the problem, task, seed, active coordinates, settings, and hard-constraint policy.
2. Evaluates the seed and checks every unscaled residual tolerance.
3. Computes the scaled Jacobian, analytically when available or numerically otherwise.
4. Constructs the scaled augmented problem `[J; damping*I] * delta = [-r; 0]` in preallocated storage.
5. Delegates the dense least-squares solve to the configured mathematical implementation.
6. Applies per-coordinate linear and angular step limits.
7. Integrates candidates and performs bounded halving backtracking.
8. Accepts only a candidate that strictly improves the scaled residual objective.
9. Reports converged iterations only when all unscaled tolerances are met.

The default mathematical implementation remains `NormalEquationsCholesky`, the
algorithm historically used by this solver. It preserves the previous
numerical behavior and default. Callers may select `HouseholderQR` or
`SvdLeastSquares` without changing any mechanical model, task, Jacobian logic,
backtracking or integration rule. QR and SVD receive the augmented matrix
directly; they do not consume precomputed normal equations. Damping is finite
and strictly positive. The solver is local and does not guarantee global
convergence. Stalls, iteration
exhaustion, joint-limit failures, invalid problems, and numerical failures are
distinct typed errors and solution statuses. Rejected or failed solves do not
return a fabricated configuration.

Residual scaling is per task component. Solver settings additionally expose
independent linear and angular tangent regularization scales: Jacobian columns
are scaled into those tangent units, the damped system is solved there, and
the physical increment is recovered before step limits and integration. This
lets callers avoid assigning millimeters and radians identical regularization
costs. The default scale is one for both kinds.

`KinematicSolution` reports status, iteration count, initial and final residual
norms, scaled residual norm, final residual components on successful or
stalled solves, the successful configuration, and the largest constraint
violation when constraints exist. It also exposes `KinematicDiagnostics`, which
preserves the latest augmented-system mathematical diagnostics and aggregate
solve counters, including mathematical solves, iterations, backtracking steps
and candidate evaluations. The augmented matrix is `[J; lambda*I]`; its rank and
conditioning are not the undamped Jacobian's rank and conditioning. Optional
undamped Jacobian analysis has a separate `JacobianDiagnostics` extension point
and is not calculated on every iteration by default.
If a later iteration fails, diagnostics from earlier successful mathematical
solves remain available on the failure result while the configuration remains
invalid.

`SolverWorkspace` owns reusable configurations, runtimes, Jacobian buffers, the
augmented matrix, its right-hand side, the mathematical workspace, step storage,
and residual vectors. Output configuration and residual storage are also
prepared and reused. The explicit lifecycle is:

```rust
solver.prepare(&problem, &mut workspace, &mut output)?;
solver.solve_into(&problem, &mut workspace, &mut output)?;
```

`prepare` may allocate, reserve, validate the static graph and active layout,
determine dimensions and grow mathematical storage. `solve_into` validates the
dynamic seed, task shape, active-index range and settings, then reuses prepared
storage. It does not repeat static graph validation, resize buffers, replace
output vectors or deallocate them. Incompatible prepared dimensions return an
explicit `InvalidSolverConfiguration`.

Output storage can also be prepared independently with
`KinematicSolution::prepare(&problem)` and inspected with
`is_prepared_for(&problem)`. The benchmark setup workload measures workspace
construction, workspace preparation and solution preparation as separate
operation modes.

The convenience `KinematicSolver::solve` remains available and performs
preparation before execution; it is not allocation-free. After preparation,
the tested first-party reference models and synthetic serial chain perform no
heap allocation in `solve_into`, for compatible `set_seed` updates and for
compatible task-handle replacement, with normal-equations Cholesky, Householder
QR and SVD. These are allocation observations, not proof of zero allocation for
arbitrary external tasks or mathematical implementations.

`KinematicProblem::set_task_shared` and `set_task` replace an already
constructed task while preserving the compiled model, seed and active layout.
Constructing a new task may allocate; replacing the retained handle and solving
again does not. External tasks may define their own interior target state and
are installed through the same validated handle replacement. A task dimension
change is detected by the next prepared solve and requires a new `prepare` call.

External mathematical results are checked before use. A non-converged report,
non-finite mandatory diagnostic, invalid optional diagnostic, non-finite step or
non-finite scaled increment is rejected; an overflowing increment is never
silently clamped into an apparently valid bounded step. The mathematical
contract, supported shapes, numerical limits and selection API are documented in
[solvers.md](solvers.md).

## Reference kinematic configurations

`boundless_standard::kinematics` provides the three reference configurations.
Each builder supplies a topology and a default task. Forward evaluation,
inverse solving, Jacobians, and frame transformations use the public
`boundless-kinematics` APIs.

Each topology and its builder implementation live in their own source file.
The `boundless_kinematics::MachineKinematics` trait gives callers a common
interface for the graph, tool frame, workpiece frame, compilation, and
relative-position tasks. Callers can use `&dyn MachineKinematics` after choosing
a concrete model. The `cartesian_xyzc` module groups the head and table
topologies with their shared rotary configuration, handles, and physical C
coordinate task.

The two XYZC configurations are application-neutral reference
mechanisms. Their identifiers describe the kinematic topology rather than a
particular machine process.

**Bed Slinger.** The base branches into a Z-then-X nozzle chain and a Y bed
chain. The default relative-position task is build plate to nozzle TCP. Inverted
axis directions, placements, limits, nozzle offsets, and bed offsets are
configuration. The default relative mapping emerges from generic mathematics,
including the negative Y term for the bed branch.

**`CartesianXYZCHead`.** The base carries X, Y, Z, and a tool-head C axis;
the workpiece frame is attached to the base. Default clockwise-positive C uses
axis `(0, 0, -1)`, so a positive C command produces `Rz(-qC)`. Clockwise and
counterclockwise senses are configurable. The default composite task combines
unwrapped tool-to-workpiece position with the C joint coordinate. An eccentric
tool offset is compensated by the generic solver.

**`CartesianXYZCTable`.** The tool chain is X, Y, Z with a stationary head;
the C axis rotates the workpiece table. The same revolute and prismatic models,
compiler, runtime, tasks, Jacobian, and solver are used. The differing relative
motion emerges from topology and frame attachment. C denotes the physical rotary
table coordinate, not the relative tool orientation.

## Extension example

```rust
use boundless_kinematics::graph::KinematicGraphBuilder;
use boundless_kinematics::joints::PrismaticJoint;
use boundless_kinematics::{Transform3, Vector3};

let mut builder = KinematicGraphBuilder::new();
let base = builder.add_link("base")?;
let slide = builder.add_link("slide")?;
let joint = builder.add_joint(
    base,
    slide,
    Transform3::identity(),
    PrismaticJoint::new(Vector3::unit_x())?,
)?;
let tcp = builder.add_frame(slide, "tcp", Transform3::identity())?;
let compiled = builder.build()?.compile()?;
let mut configuration = compiled.neutral_configuration()?;
configuration.set_joint(joint, &[12.5])?;
let mut runtime = compiled.create_runtime()?;
runtime.evaluate(&configuration)?;
```

External tests implement a custom joint, task, constraint, transmission, and
solver, and exercise a synthetic six-revolute-joint chain, redundant control,
passive coordinates, and spherical/floating dimensions.

## Unsupported functionality

Motion execution, G-code, RTCP, trajectory planning, feed optimization,
velocity/acceleration/jerk planning, collision detection, dynamics, force and
torque control, fieldbus or PLC communication, homing, safety monitoring,
process control, printer extrusion and thermal control, dedicated gantry,
CoreXY, six-axis robot, or hexapod models, general closed-chain inverse solving,
general nonlinear constrained optimization, and dynamic binary plugin loading
are not implemented.
