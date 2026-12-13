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

Geometric path planning has a separate guarantee: a strategy proposing a blend
must report a symmetric Hausdorff deviation bound for its replaced local arms,
including attachment and endpoint rounding errors, and core checks the reported
bound against both block permissions. The circular strategy derives its bound
analytically with a floating-point allowance. This certifies the path geometry
under the documented metric; it does not certify continuous swept-volume
clearance, collision avoidance, servo tracking, or workpiece accuracy. Runtime
waypoint validation is not a continuous sweep check, including for curved
motion. See [path-planning.md](path-planning.md).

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

## Planning constraints versus runtime validation

Per-axis kinematic limits supplied to `MotionPlanner::plan_linear_constrained`
are planning inputs. They constrain the profile generator and the resulting
standard movement, but they are not an independent runtime kinematic validator.
A custom primitive may use another progression algorithm, and a custom
generator may contain an implementation defect. Planning therefore does not
establish a machine-wide safety guarantee.

Proposal validation remains centralized in the executor, and configured
positional validators continue to check initial positions, proposal starts, and
waypoints automatically. Independent runtime kinematic validation compatible
with arbitrary custom primitives is recorded as future roadmap work; it is not
implemented in this milestone.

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

## Prepared interpolation

MotionValidator::prepare may reserve state before interpolation. validate_prepared defaults to validate and must enforce the same policy. PositionLimitValidator moves a single-use typed fault out on rejection.
See [prepared execution](prepared-execution.md) for the full contract.
