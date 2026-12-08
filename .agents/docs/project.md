# Project

## Identity and purpose

**Boundless — An extensible motion control platform written in Rust.** It provides hardware-independent motion infrastructure for applications such as CNC, EDM, robotics, scientific instruments, and precision positioning.

## Scope

Boundless provides motion geometry, interpolation, extensible temporal motion profiles, profile generation, kinematic constraint projection, constrained planning, externally clocked execution, coordinate management, motion constraints, validation, and diagnostics. Native and external primitives use the same public execution contract. Validators are invoked automatically before proposed motion is committed. A virtual simulator observes execution and exports deterministic CSV/JSON traces with analytical commanded velocities.

Boundless is motion-only. Host applications own PLC logic, process control, machine automation, alarms, and the HMI. Callers supply elapsed time and numerical inputs explicitly.

Extensions are ordinary trusted Rust code with access to the host process. The kernel cannot guarantee that third-party code terminates, meets timing requirements, or avoids panics. Boundless makes no real-time suitability or physical-safety guarantee and does not directly drive physical hardware.

## Non-goals

Real-time guarantees or scheduling, hardware drivers and fieldbuses, PLC logic, machine inputs and outputs, process control, general machine alarms, G-code, machine kinematics and coordinate transforms, jerk-limited generation, S-curves, nonzero boundary velocities, look-ahead, corner blending, dynamic feed override, online replanning, a default mixed-unit metric and general nonlinear path projection, production circular or spline motion, fixed-point or arbitrary-precision mathematics, GUIs, and binary trace formats are outside the current scope. Do not add placeholder crates or speculative subsystems for them.

## Long-term direction

Preserve a small, composable kernel and public extension points so applications can add geometry and motion behavior. Future integrations may use the same core from simulators, desktop software, or real-time hosts, without making real-time execution part of this foundation.
