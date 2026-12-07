# Motion

A `Path` consumes finite geometric progress in the closed interval [0, 1] and writes every coordinate in axis-space order into a caller-provided slice. Implementations keep their axis space and output deterministic for their lifetime. Progress parameterizes geometry and carries no physical distance or timing semantics. The public `validate_path_sample` helper checks progress and the slice dimension. Custom implementations should preserve their exact endpoints and return errors for invalid inputs or non-finite results.

`LinearPath` validates that both absolute endpoints belong to compatible axis spaces. It evaluates each component from those endpoints using the same progress across all axes. Stationary components and zero-length paths are valid. Endpoint samples preserve the stored coordinates exactly.

`TimedMovement` pairs any owned path with a positive `Duration`. Construction samples and validates both endpoints. Use `TimedMovement::from_boxed` when selecting a path from a heterogeneous collection. Sampling receives elapsed time explicitly, rejects time beyond the duration and rounds the ratio of interior integer nanosecond counts to binary64 progress. An interior ratio that rounds to one is kept one representable step below the endpoint. The stored endpoints supply samples at elapsed zero and at the full duration. Callers must discard the output buffer after an error.

Applications implement geometry in external Rust crates through the SDK. Future behavioral primitives may need direction changes, dynamic feed, stopping conditions, or process feedback. The constant geometric progress law permits velocity discontinuities at boundaries.

## Motion programming

`MotionTiming` accepts a `Duration` or a validated `FeedRate`. A feed retains the requested value and unit (`mm/min`, `mm/s`, `deg/min`, or `deg/s`) and exposes the corresponding rate per second. Feed values and their per-second equivalents must be finite and positive. Unit conversions stay within the same coordinate family.

`MotionPlanner::plan_linear` validates the endpoints and resolves a programming request into a `TimedMovement`. With explicit time, a failed metric measurement leaves path length unavailable. With feed, the metric must return a positive path length in the feed's coordinate unit. The default `EuclideanMetric` measures homogeneous millimeter or degree spaces. Applications can pass an explicit measurement policy through `MotionPlanner::with_metric`. A stationary segment needs a positive explicit duration.

Feed planning divides the measured length by the feed per second in binary64. It converts the fractional part of the computed seconds to nanoseconds, rounds upward and combines it with whole seconds using checked integer duration arithmetic. A positive move below resolution takes one nanosecond, including when the quotient rounds to zero. A quotient outside the duration range is rejected. Coordinate, norm, division and fractional conversion rounding still apply, especially near nanosecond and representable-range boundaries.

## Commanded velocities

Linear movement has a constant analytical interior velocity. For each axis, divide its signed endpoint displacement by the executable duration in seconds. Divide measured length by that same duration for effective path velocity. Axis velocity follows the declared coordinate unit per second. A mixed-unit linear movement can have axis velocities without a path velocity.

A direct `TimedMovement` measures affine geometry with the default metric. External paths inherit unavailable analytical diagnostics and can return true from `Path::has_linear_progress` when every axis is affine over the whole progress interval. An overflowing velocity or nonzero velocity that rounds to zero is unavailable. Stationary components produce zero. An unrepresentable path length can leave path velocity unavailable when the coordinates and their interpolation remain representable. Boundary velocities are left unspecified in simulation traces.
