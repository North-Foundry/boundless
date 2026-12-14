# Simulation

A simulation takes an immutable axis space, an absolute initial position, and a positive cycle time. The default cycle time is 1 ms. An empty movement list produces one sample at time zero with zero duration. Simulation is a bounded trace observer built on the core executor; it does not replace the executor's explicit-time lifecycle or validation contracts.

Program consecutive absolute linear targets using a duration or requested feed, or append custom timed paths. A custom path must have a compatible axis space and its start must match the preceding endpoint exactly under coordinate equality. Linear moves inherit that endpoint automatically and are resolved by the default core planner before scheduling. The simulator enqueues borrowed timed-movement primitives and drives them with explicit time budgets while recording bounded trace samples. It never consults a wall clock.

The virtual clock uses checked integer nanoseconds and supplies successive global-grid cycle budgets, with the final budget capped at the sequence end. The executor can report movement boundaries that occur inside a regular tick; the simulator records those off-grid events as trace samples without advancing on a second schedule. A coincident boundary and grid tick is recorded once. A boundary belongs to the movement that just completed. The regular grid continues from time zero after each boundary.

The trace records ideal commanded coordinates and available analytical velocities in axis order. Initial, final and shared-boundary samples have unavailable velocity. Interior samples record the instantaneous commanded velocity reported by the active primitive at that tick, so non-uniform temporal profiles produce time-dependent axis velocities without being approximated as constant. Movement metadata preserves the programming request and the executable timing. Given the same inputs and deterministic path implementations, repeated runs produce the same result.

Each timestamp and the cycle duration must fit in an unsigned 64-bit nanosecond value. Before scheduling a movement, reject traces exceeding 1,000,000 samples or 8,000,000 recorded scalar coordinates. These limits include the sample at time zero and exact off-grid endpoints. A rejected append leaves the sequence unchanged. Each movement contributes a sample at its endpoint, so the existing coordinate limit also bounds the number of stored axis velocity components.

Append a profiled movement with `Simulation::append` when the movement already
composes a temporal profile. `move_linear` continues to use ordinary
unconstrained planning. The simulator never assumes that interior velocity is
constant and never fabricates derivatives that the profile leaves unavailable.
The coherent timed-movement sample used by the primitive does not change trace
ordering, off-grid boundaries, completion events, or the Trace v2 policy that
leaves boundary velocity unavailable.

Run `cargo run -p boundless-sim --example contour_comparison -- --samples`
for programmed and effective coordinates, corner decisions, source indices,
boundary times, physical velocities and available acceleration. The example
uses the generic driver and leaves the version-two trace format unchanged.

## Comparing temporal laws

Run `cargo run -p boundless-sim --example s_curve_comparison > /tmp/motion.csv`
on Unix. The [XYZ example](../../crates/boundless-sim/examples/s_curve_comparison.rs)
drives the production executor at 1 ms and adds exact movement endpoints
to the observation grid. It writes one row per axis with global nanoseconds,
movement index, phase, progress, position and analytical derivatives.
A shared timestamp has two one-sided observations. Trapezoidal jerk is blank.
This plotting table is separate from the unchanged Trace v2 schema.

## Generic executor driving

`drive_executor(&mut executor, cycle_time, max_ticks, observe)` is a bounded
observer for executor queues that may contain external primitives with unknown
completion times. `cycle_time` must be positive and `max_ticks` is a
`NonZeroUsize`. The callback receives each successful `ExecutionStep` and, on
failure, the partial step retained by `ExecutionError::Faulted`. The result is
a `RunOutcome` or a typed `GenericSimulationError`; callers can inspect its
`partial_step()` after an execution failure. The caller starts the executor explicitly. A paused or completed executor makes zero tick calls. An executor that already faulted returns its existing diagnostic through `fault()`, with no new step.

If an executor yields with unused cycle time, the driver passes that remainder
to the next tick before supplying another full cycle. The tick limit bounds
the call. It does not impose a wall-clock deadline or guarantee that extension
code returns.

## Prepared interpolation

Run `cargo run -p boundless-sim --example prepared_interpolation` to compare each prepared XYZ command and velocity against drive_executor for an affine S-curve and a circularly blended trapezoid.
See [prepared execution](prepared-execution.md) for the full contract.

## Streaming example

Run `cargo run --locked -p boundless-sim --example streaming`. The virtual
host supplies 100 affine blocks in groups of up to four, uses a 16-slot
adaptive S-curve window and ticks in 10 ms cycles. Check starvation at 31,
synchronization at 65, final completion at 100 and X = 25 mm. The example
checks each completion position and the cumulative logical clock.
