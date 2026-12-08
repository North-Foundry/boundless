# Trace format

A Boundless Trace contains ordered axis definitions and a strictly time-ordered sequence of ideal commanded-coordinate samples. The current serialization is format version 2. Version 1 contained position-only samples.

## CSV version 2

CSV is UTF-8 with comma-delimited fields and one header row. The columns `sample,time_ns,movement_index` precede one `<axis-name>.position` column per configured axis, in declaration order, then one `<axis-name>.velocity` column per axis in the same order, followed by `path.velocity`. Escape fields containing a comma, quote or line break by wrapping them in double quotes and doubling each embedded double quote. Numeric output is locale independent and round-trips finite binary64 values.

Sample and movement indices are zero-based. The first row has timestamp zero, a blank movement index and the initial absolute position. The simulator supplies successive budgets from one global cycle grid, with its final budget capped at the sequence end. An off-grid movement completion is observed from inside the regular tick and recorded as an event row; it does not advance a second schedule. A boundary belongs to the movement that just completed, including a boundary coincident with a grid cycle, and duplicate timestamps are omitted. Timestamps can be closer together than the configured cycle interval around off-grid event observations.

An empty velocity field represents an unavailable analytical value. The initial sample, every shared movement boundary, and final sample have unavailable velocity. Interior samples contain the instantaneous analytical commanded axis velocity reported for that tick. Uniform profiles produce a constant value; trapezoidal and other non-uniform profiles produce time-dependent values. Interior stationary linear samples contain zero axis velocities. Custom paths without analytical velocity support have unavailable commanded velocities. A linear path with an unsupported metric can still have axis velocities while its path velocity is unavailable.

## JSON companion

For `<name>.csv`, the sibling `<name>.meta.json` contains deterministic version-two metadata:

| Field | Type and semantics |
| --- | --- |
| `format_version` | Integer, currently `2` |
| `cycle_time_ns` | Positive integer nanoseconds between global grid ticks |
| `duration_ns` | Integer nanoseconds at the last sample, including zero for an empty sequence |
| `sample_count` | Integer number of data rows in the CSV |
| `movement_count` | Integer number of scheduled movements |
| `axes` | Ordered array with integer `id`, string `name`, `kind`, and coordinate `unit`, plus `velocity_unit` in coordinate units per second |
| `velocity_semantics` | Describes unavailable initial, boundary, and final values and empty CSV fields |
| `movements` | Ordered programming and effective timing metadata for each movement |

Each movement has a zero-based `index`, a `programming` object, effective `duration_ns`, absolute `start_time_ns` and `end_time_ns`, nullable `path_length`, and nullable `path_velocity_unit`. Duration programming is `{ "mode": "duration", "duration_ns": ... }`. Feed programming is `{ "mode": "feed_rate", "value": ..., "unit": ... }`, where units use symbols such as `mm/min`, `mm/s`, `deg/min` or `deg/s`. Path length, when supported, is an object containing `value` and coordinate `unit`; unsupported metrics serialize as `null`. The movement-level path velocity unit describes a constant analytical path velocity and is expressed per second, for example `mm/s` or `deg/s`. It is null when the profile does not guarantee uniform progression; the CSV `path.velocity` column still carries instantaneous values when the sample provides them.

Axis ids are zero-based indices. The kind field is `linear`, `rotary` or `generic`. Coordinate units are symbols such as `mm`, `deg` or an application-defined label. Nanosecond fields support the unsigned 64-bit range. Neither file includes wall-clock data.

Version 1 metadata had the same trace-level timing and axis fields, but used `format_version: 1`, omitted axis velocity units and velocity semantics, and had no movement metadata. Its CSV ended after the position columns.

## Executor and trace compatibility

The timed `Simulation` continues to use Trace v2 and the same position,
velocity, metadata, endpoint, and export contracts. It supplies budgets from a
single global cycle grid, caps the last budget at the final time, and observes
off-grid movement-completion events from inside regular ticks. A completion
coincident with a grid sample produces one row.

The separate bounded `drive_executor` API observes generic primitive execution
steps. It returns snapshots and events through `RunOutcome` and the caller's
observer; it does not fabricate Trace v2 movement metadata for primitives
whose endpoint, duration, path length, or analytical velocity is unknown.

The coherent `TimedMovementSample` API exposes genuine endpoint velocity when
the profile supplies it. Trace v2 still leaves initial, final, and shared
movement-boundary velocity fields unavailable; an unavailable serialized value
is not interpreted as zero.

## File export

Export creates missing parent directories and stages both outputs in the destination directory. Both CSV and JSON are streamed to their staging files. JSON emits an axis or movement record at a time. By default either existing output prevents replacement. Explicit overwrite permits replacement of regular files. An active export reserves its directory with an ephemeral `.boundless-export.lock` directory. A process interrupted during export can leave this directory or recovery files behind. Remove the lock only after confirming that no exporter is active.

The pair uses separate filesystem operations. Recoverable install failures trigger cleanup or restoration of prior outputs. A crash or outside filesystem change can interrupt installation or recovery.
