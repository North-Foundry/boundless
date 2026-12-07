# Trace format

A Boundless Trace contains ordered axis definitions and a strictly time-ordered sequence of commanded-coordinate samples. The serialization described here is format version 1. Each sample has an index, absolute elapsed time in integer nanoseconds, an optional movement index and one finite double-precision coordinate per axis.

## CSV

CSV is UTF-8 with comma-delimited fields and one header row. The columns `sample,time_ns,movement_index` precede one `<axis-name>.position` column per configured axis, in declaration order. Escape fields containing a comma, quote or line break by wrapping them in double quotes and doubling each embedded double quote. Numeric output is locale independent and round-trips finite binary64 values.

Sample and movement indices are zero-based. The first row has timestamp zero, a blank movement index and the initial absolute position. Every other row belongs to the movement sampled at that time. A boundary belongs to the movement ending there, including a boundary coincident with a grid cycle. Timestamps can be closer together than the configured cycle interval around extra boundary observations.

## JSON companion

For `<name>.csv`, the sibling `<name>.meta.json` contains this version-one schema:

| Field | Type and semantics |
| --- | --- |
| `format_version` | Integer, currently `1` |
| `cycle_time_ns` | Positive integer nanoseconds between global grid ticks |
| `duration_ns` | Integer nanoseconds at the last sample, including zero for an empty sequence |
| `sample_count` | Integer number of data rows in the CSV |
| `movement_count` | Integer number of scheduled movements |
| `axes` | Ordered array of objects with integer `id` and string `name`, `kind` and `unit` |

Axis ids are zero-based indices. The kind field is `linear`, `rotary` or `generic`. The unit is a coordinate symbol such as `mm`, `deg` or an application-defined label. Nanosecond fields support the unsigned 64-bit range. Neither file includes wall-clock data.

## File export

Export creates missing parent directories and stages both outputs in the destination directory. The CSV is streamed to its staging file. By default either existing output prevents replacement. Explicit overwrite permits replacement of regular files. An active export reserves its directory with an ephemeral `.boundless-export.lock` directory. A process interrupted during export can leave this directory or recovery files behind. Remove the lock only after confirming that no exporter is active.

The pair uses separate filesystem operations. Recoverable install failures trigger cleanup or restoration of prior outputs. A crash or outside filesystem change can interrupt installation or recovery.
