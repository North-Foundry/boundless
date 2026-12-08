# Motion validation

Primitives propose motion; `MotionExecutor` validates every proposal before it
commits commanded coordinates or consumed logical time. The validation
pipeline runs automatically for native and external primitives in registration
order and stops at the first rejection. Built-in dimensional and finite-value
checks cannot be disabled. Validators cannot edit or clamp a proposal.

## Validator contract

Implement `MotionValidator::validate(&ValidationContext, &ProposedMotion)` and,
when configuration requires it, `validate_initial(&Position)`. The context
provides read-only `current_position()`, `axis_space()`, `execution_time()`,
and `primitive_id()`. A proposal exposes its committed start, ordered
waypoints, final target, aggregate duration, and represented linear segments.

Validation covers submitted positions and represented piecewise-linear
segments. It is not continuous collision detection and does not guarantee
intermediate coordinates for an arbitrary nonlinear path that does not expose
its traversed geometry. For an exposed trajectory, submit every crossed corner
in order.

Create a pipeline through `MotionExecutor::builder().validator(...)`. A
validator error becomes a structured motion fault. The rejected invocation is
discarded, the last committed position and time remain intact, and later
primitives do not execute. Earlier completed invocations in the same tick
remain committed.

## Position limits

`AxisLimit::new(minimum, maximum)` validates finite inclusive bounds and
requires the minimum not exceed the maximum. Configure bounds by exact axis
name; unmentioned axes have no configured software bound:

```rust
let axes = AxisSpace::builder().linear("X").linear("Z").build()?;
let limits = AxisLimits::builder(axes.clone())
    .axis("X", AxisLimit::new(Some(-500.0), Some(500.0))?)
    .axis("Z", AxisLimit::new(Some(-400.0), Some(0.0))?)
    .build()?;
let validator = boundless_standard::validation::PositionLimitValidator::new(limits); // also re-exported at boundless_standard root
```

`PositionLimitValidator` is provided by `boundless-standard` at `boundless_standard::validation::PositionLimitValidator` and re-exported at its root. `PositionLimitValidator::new(AxisLimits)` is infallible. The executor checks
the initial commanded position when built, then checks the proposal start and
each waypoint on every invocation. Independent axis bounds make endpoint
checking sufficient for represented straight segments. No invalid coordinate
is silently clamped.

Missing bounds only mean that software has no configured limit for that axis;
they do not authorize physical operation without application safeguards.

## External validator example

The complete example registers a custom interval rule that checks the final
commanded position. It verifies that rejecting a target preserves the last
committed position.

- [custom_validator.rs](../../crates/boundless-standard/examples/custom_validator.rs)
- [machine_position_limits.rs](../../crates/boundless-standard/examples/machine_position_limits.rs)

Run either example with `cargo run -p boundless-standard --example
custom_validator` or `cargo run -p boundless-standard --example
machine_position_limits`.

See [diagnostics.md](diagnostics.md) for the fault details returned by a
rejection and [primitives.md](primitives.md) for proposal submission.
