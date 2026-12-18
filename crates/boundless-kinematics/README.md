# boundless-kinematics

Generic mechanical kinematics for links, joints, frames, transmissions,
constraints, tasks, Jacobians, and bounded inverse solving. The crate depends
only on `boundless-math` and is independent from the Boundless motion kernel.

```text
KinematicGraph -> KinematicCompiler -> CompiledKinematics
                                          |
                                 KinematicRuntime (one per workspace)
```

`JointModel` separates stored position-coordinate dimension from tangent
dimension, so quaternion joints such as spherical and floating joints are not
forced through fixed-size Euclidean assumptions. Forward evaluation is a single
deterministic traversal and supports relative frame transformations.

`boundless_standard::kinematics` provides ready-to-use graph builders for
`BedSlinger`, `CartesianXYZCHead`, and `CartesianXYZCTable`. Each implements
`MachineKinematics`, which exposes the graph and tool and workpiece frames
through a common interface. To run the rotary head example, use
`cargo run -p boundless-standard --example rotary_head`.

Inverse solving uses a replaceable `KinematicSolver`; the provided
`DampedLeastSquares` implementation uses central finite differences with
one-sided fallbacks at joint limits, an augmented damped least-squares problem,
bounded step limits, and bounded backtracking. Its mathematical implementation
is selectable: normal-equations Cholesky is the default, while Householder QR
and SVD implement the same public `LeastSquaresSolver` contract. Replacing it
requires no change to the kinematic solver or mechanical models. Closed-chain
execution and general constrained optimization are not implemented and return
typed errors.

See `.agents/docs/kinematics.md` and `.agents/docs/solvers.md` for
conventions, numerical limits, and examples.
