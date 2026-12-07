# Simulation

A simulation takes an immutable axis space, an absolute initial position, and a positive cycle time. The default cycle time is 1 ms. An empty movement list produces one sample at time zero with zero duration.

Program consecutive absolute linear targets using a duration or requested feed, or append custom timed paths. A custom path must have a compatible axis space and its start must match the preceding endpoint exactly under coordinate equality. Linear moves inherit that endpoint automatically and are resolved by the default core planner before scheduling. The simulator calls core interpolation at explicit elapsed times and never consults a wall clock.

The virtual clock uses checked integer nanoseconds. The sampling schedule is the union of the regular grid measured from time zero and all exact movement end times. Record a coincident boundary and grid tick once. A boundary belongs to the movement that just completed. Samples on either side of an off-grid boundary can be closer together than the configured cycle. The inserted endpoints are additional observations.

The trace records ideal commanded coordinates and available analytical velocities in axis order. Initial, final and shared-boundary samples have unavailable velocity. Movement metadata preserves the programming request and the executable timing. Given the same inputs and deterministic path implementations, repeated runs produce the same result.

Each timestamp and the cycle duration must fit in an unsigned 64-bit nanosecond value. Before scheduling a movement, reject traces exceeding 1,000,000 samples or 8,000,000 recorded scalar coordinates. These limits include the sample at time zero and exact off-grid endpoints. A rejected append leaves the sequence unchanged. Interior samples share a movement’s velocity data. Each movement contributes a sample at its endpoint, so the existing coordinate limit also bounds the number of stored axis velocity components.
