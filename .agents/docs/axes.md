# Axes

An `AxisSpace` is an immutable ordered collection of uniquely named axes. Axis identifiers are zero-based indices assigned in declaration order and scoped to the axis space. Names are case-sensitive and must be nonempty with no surrounding whitespace or control characters. Resolve names during configuration and use indices for repeated access.

An axis declares a kind and a unit. Linear axes default to millimeters, rotary axes to degrees, and generic axes can carry application-defined units. Rotary values are continuous coordinates. Interpolating from 350 degrees to 10 degrees passes through 180 degrees at halfway.

Axis spaces are compatible when their ordered axis definitions are equal, including names, kinds, and units. Separately built spaces with the same definitions are compatible. `Position` binds a finite mathematical point to its axis space and exposes coordinates by axis name, index, or a read-only ordered slice.

Shared progress interpolates mixed-unit components independently. The kernel defines no physical distance or feed rate across them.

The default Euclidean metric accepts a space consisting entirely of linear millimeter axes or entirely of rotary degree axes. This rule applies to every declaration, including stationary axes. Degree lengths measure distance in continuous coordinate space. Explicit duration remains available for mixed and generic spaces.

Partial axis targets name coordinates instead of storing local axis identifiers. Resolve them against a current `Position`; unspecified axes keep their current values. `DistanceMode::Absolute` replaces each named coordinate, while `DistanceMode::Incremental` adds each named value as an offset. Empty, duplicate, unknown, invalid, and non-finite targets are rejected.

`LinearMovement::builder()` supports `.axis(name, value)` as shorthand for
`.target(AxisTarget::new(name, value))`. Absolute is the default; call
`.incremental()` or `.distance_mode(DistanceMode::Incremental)` to add values
to the position at activation. Axis names are resolved when the primitive
starts because the preceding endpoint may not be known when it is enqueued.

The `boundless-standard` `LinearMovement` builder accepts named coordinates directly with `.axis(name, value)` as well as `AxisTarget` values with `.target(...)`. Use `.incremental()` to apply values as offsets from the position at activation; otherwise targets are absolute. `resolve_axis_targets` remains available for callers that need to resolve the partial values directly.

Inclusive coordinate bounds are configured against an axis space by name. `AxisLimits::builder(axes.clone()).axis(name, AxisLimit::new(Some(minimum), Some(maximum))?).build()?` leaves unmentioned axes unconstrained. `boundless_standard::validation::PositionLimitValidator::new(limits)` installs those checks (the type is also re-exported at `boundless_standard` root) on executor initial positions and movement proposals.

## Prepared interpolation

Reusable positions keep their ordered AxisSpace and private checked coordinate storage. Prepared proposals are distinct from committed coordinates until validation succeeds.
See [prepared execution](prepared-execution.md) for the full contract.
