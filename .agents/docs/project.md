# Project

## Identity and purpose

**Boundless — An extensible CNC motion kernel written in Rust.** It is intended as a hardware-independent foundation for multidimensional motion applications, including CNC, EDM, robotics, scientific instruments, and precision positioning.

## Scope

The simulation-only kernel provides independent multidimensional mathematics, configurable axes, geometric and temporal interpolation, linear motion planning by duration or feed, deterministic virtual simulation, and CSV/JSON traces with analytical commanded velocities, a public Rust SDK, examples, and a CLI.

Boundless must never directly control physical machinery in this release. Keep calculations independent of hardware and execution environment. Callers supply elapsed time and numerical inputs explicitly.

## Non-goals

Real-time guarantees or scheduling, hardware drivers and fieldbuses, G-code, machine kinematics and coordinate transforms, acceleration and jerk planning, mixed-unit and curved-path feed planning, production circular or spline motion, fixed-point or arbitrary-precision mathematics, GUIs, and binary trace formats are outside the current scope. Do not add placeholder crates or speculative subsystems for them.

## Long-term direction

Preserve a small, composable kernel and public extension points so applications can add geometry and motion behavior. Future integrations may use the same core from simulators, desktop software, or real-time hosts, without making real-time execution part of this foundation.
