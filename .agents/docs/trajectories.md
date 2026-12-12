# Trajectories

A `Trajectory` is an ordered, connected sequence of geometric segments. It
represents geometry inside one behavior; it is separate from the
`MotionExecutor` queue, which orders behaviors. A trajectory cursor can move
forward, reverse, or hold without reactivating primitives.

Construct a trajectory from compatible lines and arc-length curves using
`Trajectory::builder(metric)`, call `push` for each path, and then call `build`. The
`TrajectoryBuilder<'metric>` retains the supplied metric only for its builder
lifetime, so a custom metric can borrow application configuration. The builder
requires exact positional continuity, compatible ordered axis spaces, and
consistent distance units. Cumulative length must remain representable and
segment ordering must remain distinguishable. Redundant zero-length segments
are rejected to prevent traversal loops. Use `Geometry::from_curve` and an explicitly compatible
`PathMetric::curve_length` for a nonlinear segment. `TrajectorySegment::path`
now returns `&Geometry`. Use `.linear()` to borrow a line when available.

`TrajectoryCursor` advances with a signed velocity, its `AxisUnit`, and a
`Duration` budget. Positive and negative speeds traverse the same connected
geometry in opposite directions. A single advance may cross several segments;
the returned `CursorStep` lists every crossed corner in travel order so that
the execution context can submit the full represented chain for validation.
The corners must not be reduced to a straight chord between tick endpoints.
Forward traversal assigns an exact joint to the following segment. Reverse
traversal assigns it to the preceding segment. A hold preserves ownership
and consumes zero advancement time. Samples at joints and terminal
boundaries use the exact stored coordinates. Interior samples use the
representable width of the cumulative distance interval.

The trajectory and cursor are reusable motion components. They do not inspect
or change executor state. Corner transitions are idealized; no acceleration,
blending, or physical corner feasibility is implied.

## Example

The full four-axis, multi-segment external primitive is in
[adaptive_contour_movement.rs](../../crates/boundless-standard/examples/adaptive_contour_movement.rs).
It constructs connected `LinearPath` segments, advances one
`TrajectoryCursor`, and submits all crossed waypoints through one primitive.
Run it with:

```bash
cargo run -p boundless-standard --example adaptive_contour_movement
```

See [cursors.md](cursors.md) for the shared signed-velocity and time-budget
contract.
