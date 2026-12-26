# Project

## Identity and purpose

**Boundless — An extensible motion control platform written in Rust.** It provides hardware-independent motion infrastructure for applications such as CNC, EDM, robotics, scientific instruments, and precision positioning.

## Scope

Boundless provides motion geometry, interpolation, extensible temporal motion profiles, profile generation, kinematic constraint projection, affine jerk-limited S-curves, constrained single movements and coordinated feed batches, externally clocked execution, coordinate management, motion constraints, validation, and diagnostics. Native and external primitives use the same public execution contract. Validators are invoked automatically before proposed motion is committed. A virtual bus connects simulated devices to the production CNC and records commanded and observed exchange data.

The executor supports owned snapshots and [prepared interpolation](prepared-execution.md).
Prepared standard movements use reusable command and diagnostic storage,
bounded events and deferred reclamation. The caller supplies logical time
and handles capacity stops. [Streaming](streaming.md) admits resolved affine
blocks into a bounded window and replaces future motion between ticks.
[Mixed operations](mixed-operations.md) use bounded producer and consumer
handoffs for planned, reactive and traversal sources.

An independent `boundless-kinematics` crate provides generic mechanical graphs,
joint models, frames, transmissions, constraints, forward frame evaluation,
tasks, numerical Jacobians, and bounded inverse solving. Its mathematical
least-squares implementation is selectable among normal-equations Cholesky,
Householder QR, and SVD. The bed-slinger and XYZC builders live in
`boundless_standard::kinematics` and use the public graph API. Integration into
motion execution and hardware is pending. G-code execution uses the configured runtime and CNC.

An independent `boundless-bytecode` crate defines the typed in-memory target
for compiled programs: boolean, integer and floating-point constants, a small
absolute-index instruction set, symbolic host import metadata, a consuming
builder, and structural validation. `boundless-vm` executes programs
incrementally with bounded resources and a generic host-call contract.
Applications can define their own execution context and host functions, register
arbitrary non-empty names in independent `HostRegistry` values, link immutable
programs into program-local dispatch tables, and execute through the SDK. Host
linking has no predefined functions or CNC concepts and preserves direct `Host`
implementations and backpressure semantics. Binary encoding and source-language
compilation remain future work.

Boundless is motion-only. Host applications own PLC logic, process control, machine automation, alarms, and the HMI. Callers supply elapsed time and numerical inputs explicitly.

Extensions are ordinary trusted Rust code with access to the host process. The kernel cannot guarantee that third-party code terminates, meets timing requirements, or avoids panics. Boundless makes no real-time suitability or physical-safety guarantee and does not directly drive physical hardware.

## Non-goals

Real-time guarantees or scheduling, hardware drivers and fieldbuses, PLC logic, application process control, general machine alarms, motion-executor integration of mechanical kinematics, dedicated gantry, CoreXY, six-axis robot, hexapod or closed-chain inverse solvers, nonlinear physical jerk certification, streamed blending, dynamic feed override, changes to active motion, a default mixed-unit metric and arbitrary-parameter nonlinear path projection, spline fitting, fixed-point or arbitrary-precision mathematics, GUIs, and binary trace formats are outside the current scope. Do not add placeholder crates or speculative subsystems for them.

## Long-term direction

Preserve a small, composable kernel and public extension points so applications can add geometry, motion behavior, and host functions. Future integrations may use the same core from simulators, desktop software, or real-time hosts, without making real-time execution part of this foundation.
