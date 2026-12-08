# SDK

Use `boundless-sdk` as a normal Cargo dependency. Its root and `boundless_sdk::prelude::*` preserve the established imports, including the built-in standard types re-exported from `boundless-standard`. Their canonical paths are `boundless_standard::primitives::{LinearMovement, LinearMovementBuilder, TimedMovementPrimitive, Dwell}`, `boundless_standard::validation::PositionLimitValidator`, and `boundless_standard::metrics::EuclideanMetric`; each is also re-exported from `boundless_standard` root. The default `simulation` feature includes the virtual simulator, bounded generic executor driver, and trace export. Set `default-features = false` to retain standard primitives and metrics with geometry, planning, validation, and motion execution while omitting simulation; this configuration remains free of serde.

Define an `AxisSpace` with its builder and construct absolute coordinates using `space.position([...])`. Use `MotionPlanner::new().plan_linear(start, target, timing)` with a `Duration` or validated `FeedRate`, then call `sample(elapsed, buffer)` or `position_at(elapsed)` on the resulting `TimedMovement`. Inspect the requested timing using `timing()` and available kinematics using `path_length()` and `commanded_velocity()`. The direct `LinearPath::new` and `TimedMovement::new` API also accepts explicit duration. In a simulation, use `Simulation::builder()` to supply the axis space, initial coordinates and optional cycle time. Append targets with `move_linear(target, timing)`, then call `run()?.export_csv(path)`.

External geometry implements `Path::axis_space` and `Path::sample`. It must write all finite coordinates in axis order for a given progress with exact endpoints. Use `validate_path_sample` for progress and dimension validation. Pass the owned path to `TimedMovement::new`. To append it, the start must match the simulation's last absolute position. The default `Path::has_linear_progress` leaves commanded velocities unavailable. See [motion.md](motion.md) for details.

## Motion primitives and validation

Use `MotionExecutor::new(position)` for an executor without additional
validators, or `MotionExecutor::builder()` to provide an initial position and
ordered validators. Enqueue built-in `Dwell` or `LinearMovement` values and
application types implementing `MotionPrimitive`, call `start`, then supply
logical time with `tick(Duration)`. Native and external primitives use the
same contract. The executor and its validators share a lifetime with borrowed
primitives, so an extension may borrow application state without a `'static`
requirement.

Build partial linear moves with `LinearMovement::builder().axis(name, value)`
or `.target(AxisTarget::new(name, value))`. Values are absolute by default;
`.incremental()` interprets them as offsets from the position at activation.
The builder validates target names, uniqueness, finite values, and timing
before execution, then resolves names against the current axis space when the
primitive activates.

For inclusive machine-coordinate bounds, use
`AxisLimits::builder(axes.clone())`, add named entries with
`.axis(name, AxisLimit::new(Some(minimum), Some(maximum))?)`, and call
`.build()?`. Unmentioned axes are unconstrained. Pass the resulting value to
the infallible `PositionLimitValidator::new(limits)` and add it through the
executor builder's `.validator(...)`. A bound violation reports the extensible
fault code `boundless.axis.position_limit` and structured axis, value,
boundary, bound, and unit details. Fault code and source are extensible
strings. A custom `MotionValidator` receives `ValidationContext` with
`current_position()`, `axis_space()`, `execution_time()`, and
`primitive_id()`, plus each proposed segment through `ProposedMotion`.

The simulation-enabled SDK also provides `drive_executor`. It takes a mutable
executor, a positive `Duration` cycle, a `NonZeroUsize` tick limit, and an
`FnMut(&ExecutionStep)` observer. It returns `RunOutcome` or
`GenericSimulationError`; the observer receives a partial step before a typed
execution error is returned. Unused cycle time is carried into the next tick
before another full cycle is supplied. See [execution.md](execution.md),
[primitives.md](primitives.md), [validation.md](validation.md), and
[diagnostics.md](diagnostics.md).

Reusable `PathCursor` and trajectory cursor contracts are documented in
[cursors.md](cursors.md) and [trajectories.md](trajectories.md).
`PathCursor` can retain a borrowed custom path for its own lifetime, and a
`TrajectoryBuilder` can retain a borrowed custom metric for the builder's
lifetime; neither requires those extension values to be `'static`.

From the workspace root, run any of the executable examples:

```bash
cargo run -p boundless-sdk --example linear_2d
cargo run -p boundless-sdk --example linear_3d
cargo run -p boundless-sdk --example sequential_movements
cargo run -p boundless-sdk --example multidimensional_axes
cargo run -p boundless-sdk --example custom_path
cargo run -p boundless-sdk --example feed_programming
cargo run -p boundless-sdk --example mixed_programming
cargo run -p boundless-sdk --example rotary_feed
cargo run -p boundless-sdk --example primitive_execution
cargo run -p boundless-sdk --example multidimensional_movement
cargo run -p boundless-sdk --example pause_and_resume
cargo run -p boundless-sdk --example adaptive_movement
cargo run -p boundless-sdk --example adaptive_contour_movement
cargo run -p boundless-sdk --example machine_position_limits
cargo run -p boundless-sdk --example custom_validator
```

Only the original timed simulation examples create `output/<example>.csv` and `output/<example>.meta.json` pairs. Move any existing pair before rerunning those examples. The new core execution, cursor, primitive, and validator examples print or assert results; they do not write trace files. The `custom_path` example defines geometry outside the kernel and exercises the production temporal interpolator. `feed_programming` changes feeds between moves, `mixed_programming` combines duration and feed with a stationary timed segment, and `rotary_feed` programs continuous rotary axes in degrees per minute.
