# Roadmap

The simulation kernel includes dynamic-dimensional mathematics, configurable axes, linear and external geometric paths, explicit-duration and linear feed programming, deterministic execution, and version-two CSV/JSON traces with commanded velocities. The SDK supports planning with its default simulation feature disabled. The CLI supports both timing modes for linear axes. CI checks the workspace and core-only SDK configuration.

The next increment is an independent reader and validator for version-two traces. It can verify column order, units, timing, boundary semantics, and numerical round trips without changing the engine.

Production curved paths, acceleration and jerk planning, look-ahead, explicit mixed-unit metric policies, kinematics, behavioral primitives, hardware integration, real-time execution, dynamic loading and visualization remain future work.
