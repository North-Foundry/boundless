# Motion geometry and planning

A `Path` consumes finite geometric progress in the closed interval [0, 1] and writes every coordinate in axis-space order into a caller-provided slice. Implementations keep their axis space and output deterministic for their lifetime. Progress parameterizes geometry and carries no physical distance or timing semantics. The public `validate_path_sample` helper checks progress and the slice dimension. Custom implementations should preserve exact endpoints and return errors for invalid inputs or non-finite results.

`LinearPath` validates that both absolute endpoints belong to compatible axis spaces. It evaluates each component from those endpoints using the same progress across all axes. Stationary components and zero-length paths are valid. Endpoint samples preserve the stored coordinates exactly.

`TimedMovement` pairs an owned path with a positive `Duration`. Direct construction samples and validates both endpoints. Sampling receives elapsed time explicitly, rejects time beyond the duration, and maps interior integer nanosecond counts to binary64 progress. An interior ratio that rounds to one is kept one representable step below the endpoint. Stored endpoints supply exact samples at elapsed zero and at the full duration. Callers must discard the output buffer after an error.

## Motion programming

`MotionTiming` accepts a `Duration` or validated `FeedRate`. A feed retains the requested value and unit (`mm/min`, `mm/s`, `deg/min`, or `deg/s`) and exposes the corresponding rate per second. Feed values and their per-second equivalents must be finite and positive. Unit conversions stay within the same coordinate family.

`MotionPlanner::plan_linear` validates endpoints and resolves a programming request into a `TimedMovement`. With explicit time, a failed metric measurement leaves path length unavailable. With feed, the metric must return a positive path length in the feed's coordinate unit. The standard crate provides `EuclideanMetric` for homogeneous millimeter or degree spaces at `boundless_standard::metrics::EuclideanMetric` and re-exports it from `boundless_standard`. Core retains `euclidean_linear_length`, the shared measurement used by the planner and the default metric behavior of `TimedMovement`. Applications can pass an explicit measurement policy through `MotionPlanner::with_metric`. A stationary segment needs a positive explicit duration.

Feed planning divides the measured length by the requested rate while retaining binary64 significands and the feed unit's exact seconds basis until integer nanosecond rounding. The resulting duration is rounded upward. A positive move below resolution takes one nanosecond. Unrepresentable durations are rejected. Input and Euclidean length rounding still affect the ratio, and effective velocities use binary64 seconds.

## Commanded velocities

Linear movement has a constant analytical interior velocity. For each axis, divide its signed endpoint displacement by executable duration in seconds. Divide measured length by that same duration for effective path velocity. Axis velocity follows the declared coordinate unit per second. A mixed-unit linear movement can have axis velocities without a path velocity.

A direct `TimedMovement` measures affine geometry with the default metric. External paths inherit unavailable analytical diagnostics and can return true from `Path::has_linear_progress` when every axis is affine over the whole progress interval. An overflowing velocity or nonzero velocity that rounds to zero is unavailable. Stationary components produce zero. An unrepresentable path length can leave path velocity unavailable when coordinates and interpolation remain representable. Boundary velocities are unspecified in simulation traces.

## Related motion components

Behavioral execution and its state machine are documented in
[execution.md](execution.md). Native and external primitive contracts are in
[primitives.md](primitives.md). Reusable bidirectional path cursors and
multi-segment trajectories are covered by [cursors.md](cursors.md) and
[trajectories.md](trajectories.md). Mandatory motion checks and custom
validators are documented in [validation.md](validation.md), with structured
fault semantics in [diagnostics.md](diagnostics.md).
