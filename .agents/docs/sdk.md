# SDK

`boundless-sdk` is the public extension API over `boundless-core` and
`boundless-math`. Import `boundless_sdk::prelude::*` for axis spaces, paths,
planning, execution, validation contracts, diagnostics, and reusable cursors.
The SDK has no simulation feature and does not depend on the standard
implementations.

Define an `AxisSpace` with its builder and construct absolute coordinates
using `space.position([...])`. Use
`MotionPlanner::new().plan_linear(start, target, timing)` with a `Duration` or
validated `FeedRate`, then call `sample(elapsed, buffer)`, `progress_at`, or
`position_at` on the resulting `TimedMovement`. The direct `LinearPath::new`
and `TimedMovement::new` APIs accept explicit duration.

External geometry implements `Path::axis_space` and `Path::sample`. It must
write all finite coordinates in axis order with exact endpoints. Use
`validate_path_sample` for progress and dimension validation. See
[motion.md](motion.md) for details.

## Extensions and standard implementations

An application implementing its own behavior depends on `boundless-sdk`.
Implement `MotionPrimitive` or `MotionValidator` and register the value in the
executor. Applications can also depend on `boundless-standard` for ready-made
`LinearMovement`, `Dwell`, `TimedMovementPrimitive`,
`PositionLimitValidator`, and `EuclideanMetric`.

```toml
[dependencies]
boundless-sdk = { path = "../boundless/crates/boundless-sdk" }
boundless-standard = { path = "../boundless/crates/boundless-standard" }
```

`boundless-standard` depends on the SDK surface and implements the same
contracts available to application extensions.

```rust
use boundless_sdk::prelude::*;
use boundless_standard::{LinearMovement, PositionLimitValidator};
```

The SDK exposes `MotionExecutor`, `ExecutionContext`, `ProposedMotion`,
validation contracts, diagnostics, cursors, and trajectory toolkits. Native
standard primitives and application primitives enter the same FIFO and pass
through the same validation pipeline.

Use `MotionExecutor::new(position)` for an executor without additional
validators, or `MotionExecutor::builder()` to provide an initial position and
ordered validators. Call `start`, then supply logical time with
`tick(Duration)`. The executor and its validators share a lifetime with
borrowed primitives, so an extension may borrow application state without a
`'static` requirement.

For inclusive machine-coordinate bounds, configure `AxisLimits` from the SDK
and construct `boundless_standard::PositionLimitValidator`. The validator
checks initial positions and every proposal automatically.

## Simulation

Simulation lives in `boundless-sim`, which depends on the SDK and standard
implementations. Use `Simulation::builder()` for repeatable traces or
`drive_executor` for a bounded observer around an executor containing external
primitives.

`drive_executor` takes a mutable executor, a positive `Duration` cycle, a
`NonZeroUsize` tick limit, and an `FnMut(&ExecutionStep)` observer. It returns
`RunOutcome` or `GenericSimulationError`, and carries unused cycle time into
the next tick.

Examples are owned by the crate that provides their behavior:

```bash
cargo run -p boundless-sim --example linear_2d
cargo run -p boundless-sim --example custom_path
cargo run -p boundless-standard --example primitive_execution
cargo run -p boundless-standard --example adaptive_movement
cargo run -p boundless-standard --example custom_validator
```

Execution examples from standard print or assert results. Simulation examples
write CSV and JSON trace pairs under `output/`.
