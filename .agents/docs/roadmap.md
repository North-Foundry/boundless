# Roadmap

The motion kernel includes dynamic-dimensional mathematics, configurable axes and partial targets, linear and external geometric paths, explicit-duration and feed programming, bidirectional path and trajectory cursors, synchronous FIFO execution of native and external motion primitives, ordered motion validation, structured diagnostics, deterministic simulation, and version-two CSV/JSON traces with commanded velocities. The SDK exposes the public extension API without depending on standard implementations or simulation. The CLI supports both timing modes for linear axes.

The next increment is an independent reader and validator for version-two traces. It can verify column order, units, timing, boundary semantics, and numerical round trips without changing the engine.

Production curved paths, acceleration and jerk planning, look-ahead, explicit mixed-unit metric policies, machine kinematics, PLC and process integration, hardware drivers, real-time execution, dynamic loading and visualization remain out of scope.
