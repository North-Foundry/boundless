# Project

## Identity and purpose

**Boundless — An extensible CNC motion kernel written in Rust.** It is intended as a hardware-independent foundation for multidimensional motion applications, including CNC, EDM, robotics, scientific instruments, and precision positioning.

## Scope

The initial simulation-only foundation provides independent multidimensional mathematics, configurable axes, geometric and temporal interpolation, deterministic virtual simulation, trace recording and CSV/JSON export, a public Rust SDK, examples, and a CLI.

Boundless must never directly control physical machinery in this release. Keep calculations independent of hardware and execution environment. Callers supply elapsed time and numerical inputs explicitly.

## Non-goals

Real-time guarantees or scheduling, hardware drivers and fieldbuses, G-code, machine kinematics and coordinate transforms, feed-rate or acceleration planning, production circular or spline motion, fixed-point or arbitrary-precision mathematics, GUIs, and binary trace formats are outside the initial scope. Do not add placeholder crates or speculative subsystems for them.

## Long-term direction

Preserve a small, composable kernel and public extension points so applications can add geometry and motion behavior. Future integrations may use the same core from simulators, desktop software, or real-time hosts, without making real-time execution part of this foundation.
