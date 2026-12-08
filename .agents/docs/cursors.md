# Distance cursors

`PathCursor<'path>` is a reusable, stateful cursor over affine path geometry.
It may borrow a custom `Path` for the cursor's lifetime and is independent of
`MotionExecutor` and primitive lifecycle, so it can also be used directly by
an application. Its constructor accepts a `PathMetric` without requiring a
`'static` metric.

Construct it with a `Path` and `PathMetric`. The metric measures the path's
endpoints and provides the distance unit. Distance-based traversal requires a
path with linear progress; arbitrary nonlinear paths do not generally have
constant physical feed when geometric progress is divided by path length.
Curved paths need an arc-length parameterization before this interpretation is
valid.

## Advancing

Call `advance(signed_velocity, &unit, available_time)`. The velocity must be
finite and its unit must equal the measured path-length unit. Positive velocity
moves toward the path end, negative velocity moves toward the start, and zero
holds the current position. A zero-velocity hold consumes zero advancement
time and returns the full time budget as remaining time.

The cursor samples the original path at the new traveled-distance fraction; it
does not accumulate per-axis coordinate deltas. Reaching either endpoint
preserves the path's exact endpoint coordinates and returns a `CursorStep`
with boundary, position, consumed time, and remaining time. The cursor reports
that it reached a boundary but does not decide whether a primitive is
complete. Starting-boundary reverse motion likewise does not complete a
primitive by itself.

Boundary time uses the same exact binary64 ratio and upward nanosecond rounding
as feed planning. The rounded time never exceeds the available budget. Interior
sampling uses binary64 arithmetic and retains its normal rounding limits.
Non-finite velocity, unit mismatch, invalid metrics, or unrepresentable
advancement return `CursorError`. A zero-length path is stationary with
coincident start and end boundaries.

## Example

This is the cursor usage from the complete
[adaptive_movement.rs](../../crates/boundless-standard/examples/adaptive_movement.rs)
primitive:

```rust
let step = cursor.advance(velocity, &AxisUnit::Millimeters, available_time)?;
context.command_position_with_diagnostics(
    step.position().clone(),
    MotionDiagnostics::new().with_progress(cursor.progress()),
)?;
```

The executable example defines the surrounding primitive and its error
handling. Run it with `cargo run -p boundless-standard --example adaptive_movement`.
For connected multi-segment geometry, see [trajectories.md](trajectories.md).
