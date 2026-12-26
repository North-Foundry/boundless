# Trace format

`boundless_sim::trace::Trace` reserves bounded storage at setup. Record each
successful exchange with its identifier, commanded setpoints and observed
feedback in machine axis order. The recorder rejects width mismatches,
nonincreasing identifiers and overflow; rejection prevents CSV export.

`write_csv` streams exchange identifiers, logical elapsed nanoseconds and
commanded and observed positions and velocities for each named axis. Time is
relative to the first recorded exchange. Export outside the cyclic worker.
The former movement metadata and offline trajectory trace format are removed.
