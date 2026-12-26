# Testing

## Organization

Every implemented crate must have meaningful automated tests, added with its milestone rather than deferred. Keep tests in separate domain-specific files (for example math, axes, motion, simulation, trace/CLI, and SDK), with shared test helpers only where they remove duplication. Test public SDK behavior as an external consumer would.

## Required coverage

- **Math** covers vector arithmetic, dot products, norms, normalization, affine point operations, linear interpolation, explicit tolerances, invalid dimensions, non-finite inputs, overflow and very small and very large finite values. Include fractional input and compare against independent mathematical results.
- **Axes** covers runtime-dimensional spaces, all three kinds, deterministic ordering, name and coordinate validation, and incompatible spaces with equal dimensions including differences in order, kinds or units.
- **Motion** covers exact endpoints, intermediate samples, negative and stationary axes, zero-length paths, arbitrary-dimensional paths, invalid progress, buffers, elapsed time and duration, and external path implementations. Check the midpoint `[5, 10, 15]` for the path from `[0, 0, 0]` to `[10, 20, 30]`.
- **Planning and kinematics** cover feed validation and unit conversions, scaled path lengths, mixed-space rejection, integer nanosecond quantization, signed analytical axis velocity, and unavailable diagnostics. Check diagonal length `sqrt(200) mm` at `600 mm/min` and an exact executable duration of `1414213563 ns`.
- **Profiles** cover exact endpoints, zero and out-of-range duration rejection, normalized range and finiteness, optional derivatives, invalid initial and final progress, external profiles, and sample validation during execution. Standard profiles cover the constant-velocity table, the required trapezoidal, triangular, and asymmetric cases, phase-boundary continuity, derivative semantics, monotonic progression, duration representation, very short and long movements, and invalid parameters.
- **Kinematic constraints** cover arbitrary axis counts, stationary axes, negative displacement, independent limiting axes per derivative, linear and rotary units, missing limits, unknown and duplicate names, incompatible spaces, zero-length movement, and non-finite projection results. Check the required projection from X 100 mm and Y 10 mm to normalized velocity one and acceleration ten.
- **Constrained planning** covers the requested feed and projected axis velocity as independent upper bounds, acceleration and deceleration limits, triangular short movements, generator-supplied profiles, preserved structured errors, and unchanged unconstrained planning.
- **Motion sequences** cover the [analytical three-feed reference](planning.md), backward and forward propagation, quantized endpoint derivatives, axis synchronization, application-defined laws, and FIFO time and failure accounting.
- **Generated profile coverage** uses a deterministic Cartesian product of velocity and acceleration limits plus extreme representable cases. It checks endpoints, monotonicity, nonnegative velocity, configured bounds, phase-boundary samples, and finite-difference derivative consistency. A sampling counter verifies the standard primitive evaluates the temporal profile exactly once per tick.
- **Simulation** covers typed process layouts, missing and stale samples, device faults, axis tracking, shutdown and reinitialization. Test manual and automatic devices and preserve exchange order.
- **State** covers typed hierarchical reads, foreign and stale handles, atomic multi-leaf commits, path conflicts and removal, root-subscription deduplication, observer coalescing and independence, canonical JSON parity with `serde_json` across randomized float bit patterns, map keys, enums, nested values and numeric boundaries, deterministic contended-commit fallbacks, and lock-free user callbacks. Allocation tests verify zero heap activity for steady-state scalar reads, unchanged polls and empty commits, bounded transaction overhead, and memory plateaus and cleanup for registries and slow observers. Latency and allocation/memory benchmarks are separate binaries.
- **Behavioral execution** covers validation of the initial position and every invocation, FIFO activation, borrowed primitive and validator lifetimes, exact time accounting, and rollback when validation or finalization fails. Cover zero-budget work, exact-budget boundary deferral, the 1,024 zero-time completion yield, pause/resume/reset, retained faults and steps, abort contexts, and monotonically increasing identifiers across reset.
- **Cursors** cover signed forward and reverse advancement, zero-velocity holds, unit mismatches, exact integer-nanosecond boundary rounding, leftover time, and all ordered trajectory corners crossed by a tick.
- **Execution observation** covers explicit time budgets, partial faults and ordered transitions in the core executor.
- **Diagnostics and validation** cover extension-defined source and code strings, preserved error causes, structured axis-limit violations, fault context, automatic validation before commit, and unchanged committed positions after rejection.
- **Bytecode** covers typed constants, ordered instruction and local indices, forward and backward jumps, minimal and multi-constant programs, every structural rejection, builder finalization, checked index overflow, and const-context access to value and signature metadata.
- **VM host linking** covers independent empty registries, arbitrary names, rejection of empty and duplicate registration, unchanged state after failed registration, exact parameter and return signature matching (count, type, and order), missing functions, registration order versus program-local import order, multiple programs sharing functions at different indices, non-invocation during linking, snapshot independence after registry changes, exact program-allocation binding and incompatible-program rejection, mixed-type linked dispatch, context access, host failures and atomicity, preserved direct `Host` implementations, and 100-operation bounded-queue backpressure across instruction budgets and consumer schedules. A release-only ignored performance profile measures non-host, direct-host, linked-host, typed multi-argument, `WouldBlock`, registration, linking, and linked memory layout.
- **Host result initialization** covers missing boolean, integer, and floating-point results; explicit boolean false/true, integer zero, signed zero, and NaN bit preservation; multiple and mixed results with missing slots; initialization-before-type error precedence; incorrect result types; zero-result calls; atomic faults; and no automatic retries. Retry isolation verifies partial writes before `WouldBlock`, after successful calls, after failures, and after reset cannot leak into later invocations, for both direct and registry-linked hosts.
- **Host dispatch equivalence** compares concrete direct hosts, `&mut dyn Host` trait objects, and registry-linked hosts for results, instruction counts, program counters, statuses, context changes, errors, and backpressure. Program-binding tests also reject separately allocated unrelated programs with identical import tables. A one-hundred-thousand-operation stress test spans capacities 1, 3, 16, 64, and 256 with budgets 1, 7, 32, 128, and 1024. An isolated counting-allocator test verifies execution and reset perform zero heap activity after initialization.
- **Trace and CLI** cover ordered command and feedback columns, bounded recording, program errors, execution failures, timeout and overwrite behavior.
- **SDK** covers consumer construction of math types and axis spaces, custom paths, interpolation, execution contracts, and external geometry.
- **Standard** covers first-party primitives, metrics, validation, and extension-compatible execution.
- **Simulation** covers the public virtual bus and devices; CNC integration tests cover lifecycle and cyclic process latency.
- **Benchmarking** covers `.blb` parsing/discovery/layout validation, checkpoint ordering and automatic `HEAD`, metric definitions/units/directions/tolerances/classifications and reliability guards, centralized adaptive sampling min/max/budget/target behavior and configuration-driven operation counts, order-balanced pairwise observation merging, allocation live/peak/baseline/overflow semantics, statistics and percentile gates, structured report Markdown/JSON consistency, toolkit/build/environment provenance, timestamp collisions and `.invalid` exclusions, compatible baseline discovery, timeout/crash handling, historical detached worktree builds/caching/cleanup and true historical replay from recorded implementation and toolkit commits. A controlled repository test creates two real commits, builds the same benchmark implementation against both, compares them, verifies dirty result exclusion, replays the report from the original commits, and verifies incompatible historical API reporting without modifying the caller's checkout.
- **Mechanical kinematics** covers fixed-size vector, matrix, quaternion and transform reference cases; invalid rotations; serial, branched, cyclic and disconnected graphs; deterministic traversal; identity ownership; subgraph remapping; every generic joint; zero-dimensional fixed configurations; transactional runtime failure; moving-frame relative transforms; direct and affine transmissions; built-in constraints; position, orientation, pose, relative, joint-coordinate and composite tasks; analytical and numerical Jacobians; one-sided limit derivatives; damped least-squares convergence and failure statuses; redundant, underactuated and passive coordinates; spherical and floating dimension splits; external joint, task, constraint, transmission and solver implementations; the synthetic six-revolute chain; and the bed-slinger, C-head and C-table acceptance cases.
- **Least-squares solvers** cover identity, square, consistent and inconsistent overdetermined, damped, zero, single-row, single-column, wide, rank-deficient and ill-conditioned systems; minimum-norm solutions; normal-equation optimality; dimension and non-finite rejection; tolerance and configuration validation; insufficient workspace and output preservation on failure; workspace reuse; rank thresholds; deterministic QR pivoting; bounded SVD sweeps; and an external solver implementation through the public trait.
- **Numerical regressions** cover late QR and Cholesky residual overflow with sentinel output, the `1e308` single-column SVD case, wide extreme-scale reconstruction, zero-matrix residual overflow, scale-invariant rank decisions, mixed magnitudes, repeated and nearly dependent directions, explicit failure when normalization loses a required column, and analytical benchmark references.
- **Prepared execution** covers the public owned and prepared APIs with
  first-party timed movements and dwells. Dedicated tests cover uniform linear,
  trapezoidal, S-curve, circular and blended motion; phase and movement
  boundaries; activation, completion and protected groups; multiple
  transitions in one tick; optional velocity observation; exact and zero
  capacities; proposal chains; retirement and transition limits; standard
  position-limit faults; source correlation; and exact final endpoints.
  Allocation assertions include allocation, reallocation and deallocation
  counts and requested bytes. Reusable sampling tests verify one profile
  evaluation, signed physical velocity, custom units, stale diagnostic hiding,
  transactional failure, storage reuse, and arbitrary dimensions.
  Equivalence tests compare the two observation modes across one large tick,
  1 ms ticks, variable partitions, exact boundaries, multi-boundary ticks,
  velocity and faults.
- **The prepared inverse lifecycle** uses a counting allocator to verify zero allocations, allocated bytes and deallocations for the three reference models and a synthetic serial chain after preparation, including compatible seed and task-handle updates. Separate tests verify explicit prepared-shape mismatches, stale-success invalidation, external solver diagnostics and non-converged or non-finite mathematical results.
- **Interchangeable kinematic solvers** run the bed-slinger, `CartesianXYZCHead`, `CartesianXYZCTable`, synthetic six-revolute and redundant mechanisms with normal equations, Householder QR and SVD; verify convergence, residuals, joint limits, workspace reuse, boxed dynamic selection and external-solver error propagation; and require no kinematic code change when the mathematical implementation is replaced.

Keep tests independent of external services, physical hardware and wall-clock delays. Use explicit elapsed time and deterministic virtual execution.

The standard machine model acceptance tests, model solver comparisons, and
prepared allocation suite run with `cargo test -p boundless-standard`.
Generic kinematic graph and extension tests run with
`cargo test -p boundless-kinematics`.

For host dispatch, the ignored release profile runs with
`cargo test -p boundless-vm --release --test host_registry_performance -- --ignored --nocapture`
and prints non-host, direct-host, linked-host, typed multi-argument,
`WouldBlock`, registration, linking, and memory measurements without introducing
benchmark dependencies.

Exercise the [contour scenarios](path-planning.md) with
`cargo test -p boundless-standard --test contour` and
`cargo run -p boundless-standard --example contour_comparison`. Compare the
analytical radius and derivative bounds as well as sampled motion.

For the contour consolidation, retain deterministic oblique and translated
trim cases that compare represented endpoint attachments, local derivatives,
physical junction velocities and the analytical blend deviation bound. Include
the typed equivalent of the reported `(0,0) → (100,100) → (101,100.1)`
candidate at authorized tolerance `0.01`; assert only behavior demonstrated
by the test's actual feed and limits. Exercise diagnostic conditions and
look-ahead reduction flags with both the standard observing strategy and an
external strategy using the default no-observation implementation. For
execution groups, cover clear/abort at activation and boundary transitions,
including faults, and verify exact logical-time and primitive-ID accounting.

## Verification commands

CI must run on Linux, Windows and macOS, compile examples, and use the locked dependency graph. Required workspace checks:

```bash
cargo fmt --all -- --check
cargo check --workspace --all-targets --all-features --locked
cargo clippy --workspace --all-targets --all-features --locked -- -D warnings
cargo test --workspace --all-targets --all-features --locked
cargo test --workspace --doc --all-features --locked
cargo build --workspace --all-features --locked
```

Benchmark-specific verification:

```bash
cargo test -p boundless-benchmark
cargo build --release -p boundless-benchmark
cargo run --release -p boundless-benchmark -- list
cargo run --release -p boundless-benchmark -- list --crate boundless-state --json
cargo bench -p boundless-state --no-run
cargo run --release -p boundless-benchmark -- run --crate boundless-state --benchmark memory --profile smoke --worktree --no-save
```

Historical runs build each required commit in a detached worktree. They may be
slow because every uncached revision is compiled in release mode. Do not replace
historical execution with fabricated or copied measurements.

## End-to-end checks

Run the CLI with a G-code program and inspect the exchange CSV:

```bash
cargo run -p boundless-cli -- simulate PROGRAM.nc --axes X,Y,Z --cycle-ms 1 --out output/trace.csv
```

Check compilation errors, execution failures, final feedback, axis ordering,
and overwrite behavior. Run `cargo test -p boundless-sim --test virtual_bus --test virtual_process_inputs`
for bus lifecycle, typed samples, layout validation and device faults.

## Jerk-limited motion

Run `cargo test -p boundless-standard --test s_curve_math --test s_curve_planning`
and `cargo test -p boundless-sdk --test zero_acceleration`. Check analytical
phase integrals and extrema, grid fitting, signed axis limits, reachability,
open boundaries, exact stops, curved rejection and grouped execution. Use
the [standard comparison example](../../crates/boundless-standard/examples/s_curve_comparison.rs) for plotting.

## Online motion

Run the fast cases and the two separate million-tick validations with

```bash
cargo test --locked -p boundless-core --test online_motion --test online_motion_phases --test online_motion_precision --test online_motion_stress
cargo test --release --locked -p boundless-core --test online_motion_stress -- --ignored
cargo test --locked -p boundless-core --test reactive_linear_path --test reactive_linear_stress
cargo test --release --locked -p boundless-core --test reactive_linear_stress -- --include-ignored
```

The reactive stress test independently integrates a stop from every
sample and checks both endpoints and Taylor bounds through variable steps.
The [online motion benchmark](benchmarking.md#online-motion) asserts zero
heap activity for complete reactive round trips.

The [phase tests](../../crates/boundless-core/tests/online_motion_phases.rs)
integrate prescribed jerk directly and sample both sides of switches,
including five phases inside 1 ms. The precision tests exercise adjacent
velocities, large origins, intermediate overflow and continuation after
errors. Seeded tests vary the period and bound the integrated change in
each derivative. The cap sweep checks the two neighboring binary64 values
and the nominal threshold for each of 10,000 acceleration and jerk pairs.
The ignored runs reproduce the randomized sweep over 200 configurations
and check 500 consecutive round trips at a large origin without resets.
Use the [online motion benchmark](benchmarking.md#online-motion) for
separate single-tick latency and heap measurements.

## Reactive polyline coverage

Run `cargo test --locked -p boundless-core --test reactive_polyline` for
bidirectional traversal, exact turns, stationary reversals, self-crossings,
short moves, invalid inputs and cumulative precision. Run
`cargo test --release --locked -p boundless-core --test reactive_polyline_stress -- --include-ignored`
for signed retargeting with variable periods and independent stopping
distance, derivative and jerk checks over one million ticks. The
`reactive_polyline` benchmark checks cyclic allocator activity separately.

## Mixed reactive geometry

Run `cargo test --locked -p boundless-core --test reactive_geometric_path --test reactive_geometric_dynamics`.
Check both traversal directions, reversal around exact stops, coincident
points, local projection limits, line-only equivalence, 10,000 elements
and loss of global knot precision. Analytical checks include normal
acceleration and the interval-average rotating geometric jerk at cruise.

Run `cargo test --release --locked -p boundless-core --test reactive_geometric_stress -- --include-ignored`.
One million logical 1 ms ticks compare independent replay, active index,
position, velocity and acceleration with the programmed geometry and test
sampled derivative bounds. These discrete checks complement the continuous
[junction argument](mathematics.md#mixed-path-junctions). The separate
official benchmark measures allocator activity.

## Reactive circular coverage

Run `cargo test --locked -p boundless-core --test reactive_circular_path --test reactive_circular_dynamics`.
The functional cases check ordered Cartesian planes, signed sweeps through
a full turn, endpoint identity, invalid inputs and asymmetric limits.
The analytical tests check the continuous acceleration and jerk norm
inequalities over 181 radius scales, independent angular projections,
both extrema of scalar jerk and exact cruise acceleration secants.
They include a translated short arc and a phase crossing 0/2π.

Run `cargo test --release --locked -p boundless-core --test reactive_circular_stress -- --include-ignored`.
Six fixed scenarios total 1,000,002 one-millisecond ticks. Each includes
two complete round trips and fixed-seed signed updates. Radius and angular
reference checks use a scale-relative allowance of 32 binary64 epsilons
for the two different trigonometric evaluation orders and translations.
Finite-difference jerk includes the roundoff of both acceleration samples
divided by the period. The independent `reactive_circular_path` benchmark
counts allocator calls over a fixed batch with the shared toolkit.

## Deterministic CAM coverage

Run both sizes of the connected contour suite with

```bash
cargo test --release -p boundless-standard --test cam_stress -- --include-ignored --nocapture --test-threads=1
```

The standard run covers compact circles, planar and spatial spirals, raster
reversals, an XYZ surface and alternating short moves. The ignored case
exercises closed polylines of 1,000, 10,000 and 100,000 blocks. Closure is
positional. A finite batch still starts and ends at rest. The reference is
the programmed polyline. Each reported row requires successful planning.
Invalid configurations fail the test and appear in the error output.

Nine uniformly spaced progress samples on each effective segment measure
distance to its source block or adjacent pair. The corner-to-midpoint column
checks the reverse direction for symmetric circular fillets. Nine time samples
per movement check available physical derivatives in mm/s and mm/s². These
observations supplement the analytical bounds. Source order, closed endpoints,
mandatory stops, and traversal through generated arcs are checked separately.
Protected counts include every corner denied geometric modification. Mandatory
stops may overlap this count. Incompatible tangents at unmodified corners
can legitimately force rest. Elapsed planning time is informational only.

## Incremental streaming

Run `cargo test --locked -p boundless-standard --test streaming_window --test streaming_differential --test streaming_execution` and the core queue tests.
Compare identical pinned windows and rounded fits against batch. Check
certificates after adversarial extensions, ring wrap, stale candidates,
failed reservations and fitting, minimum workspace sizes, prepared heap
traffic, and the [streaming example](../../crates/boundless-standard/examples/streaming.rs).
For performance changes rerun the [matrix](benchmarking.md#streaming).

## CNC circular worker and actor exit

Run `cargo test --locked -p boundless-cnc --lib reactive::tests::arc` and
`cargo test --release --locked -p boundless-cnc --lib reactive::tests::arc_stress -- --include-ignored`.
The simulated bus runs 100 trials of 10,000 logical 1 ms exchanges. Check
radius, finite sweep, endpoint holds, independent X motion, pause and
reversal on YZ. Velocity differences check mean acceleration and successive
differences check jerk. The shared thread-local allocator checks all counters
before simulated disconnection and again at shutdown. Setup, sender
destruction and teardown are outside the measured interval.

Run `cargo test --locked -p boundless-cnc --lib controller::composite_tests`
with normal parallelism. The actor exit regression retains an unanswered
request in the bounded queue after dropping its receiver. It checks both
caller wakeup and precedence of a final acknowledgement. A second test
races eight waiting clones against the same exit. Keep the original
second activation scenario enabled for end-to-end coverage.

## CNC axis ownership

Run `cargo test --locked -p boundless-cnc --lib --test axis_ownership --test planned_axes`.
Check single and unsorted multi-axis declarations, the maximum width,
duplicate and invalid indices, overlapping assignments, gaps and mismatched
widths. Verify default full-machine planning, compact noncontiguous paths,
measured origins, held references and the reactive source's stable selection.
Reject mismatched downloads, stream mappings, dimensions, unowned targets
and partial model-backed paths. Drive the clock with explicit ticks to
check pause, resume, controlled stop and owned-axis settling. Track heap
activity from attaching a prepared stream through hold and resume.

## Instruction preparation

Run `cargo test -p boundless-runtime`, `cargo test -p boundless-cnc --test dialects`
and `cargo run -p boundless-runtime --example proprietary`. Check the normal
dependency trees with `cargo tree -e normal`. Standard is a development dependency
of runtime and CNC for conventional integration tests. Check missing and denied
requirements even in unused handlers, failed staging, held VM calls and reset.

## Controller construction

Run `cargo test --locked -p boundless-cnc --test construction` for builder
and explicit dialect selection, both option orders, borrowed validation,
invalid configurations and replay. The composite stress test uses the
builder with a custom scheduler and timing observer. Run the daemon and
HTTP server tests with loopback access to check existing callers.

## Cyclic process inputs

Run `cargo test --locked -p boundless-hal` and
`cargo test --locked -p boundless-sim --test virtual_process_inputs`
for input tagging and virtual drive faults.
Use `cargo test --locked -p boundless-cnc --test process_inputs --test construction --test composite_stress`
for exchange latency, invalid samples, command conflicts and composite
restart with cyclic allocation tracking. The library worker test
`worker_waits_for_stop_feedback` checks numeric and digital observations
against delayed feedback.

## Reactive velocity streams

Run `cargo test --locked -p boundless-cnc --test velocity_stream --test composite_controller`
for simulated exchanges, expiry and lifecycle isolation. The library tests
exercise concurrent publishers, repeated targets and stale slots.
Run `cargo test --release --locked -p boundless-cnc --test stream_stress -- --ignored --nocapture`
for separate worker timing and heap observations under concurrent publication.
Use the [composite benchmark](benchmarking.md) for standardized measurements.

## Local controller commands

Run `cargo test --locked -p boundless-cnc --test motion_commands --test composite_controller`
for start and resume admission, atomic initial inputs, update-only handles,
incompatible commands, holds, terminal states and compatibility operations.
The release stress test reuses one reactive handle across 1,000 explicit
starts, live updates and coordinated stops.

## CNC source composition

Run `cargo test --locked -p boundless-cnc --lib --test composition`.
Verify noncontiguous assignments, mechanical rejection, shared context,
one call per eligible child, stationary gaps and terminal holds. Exercise
pending after motion, invalid batches, fault precedence and no retry after
failure. The allocation test runs a buffered clock alongside a reactive
axis, checks each planned sample through reversal and verifies the endpoint
while reactive motion continues. Setup and teardown stay outside the tracker.

Run `cargo test --locked -p boundless-cnc` and repeat with `--release`.
The public controller tests in `composite_admission`, `composite_controller`
and `composite_faults` cover setup, concurrent motion, replay and replacement,
feedback settling and terminal failures. The controller unit test
`starvation_brakes_both_axes_and_releases_planner` uses a test-only request
to suspend production while the virtual bus continues exchanging commands.
Verify the underrun counter, both final velocities and program release.

Run `cargo test --release --locked -p boundless-cnc --test composite_stress -- --include-ignored --nocapture`
for 1,000 controller runs alternating replay and replacement. Check one
initialization, scheduling preparation and shutdown, with zero allocations,
reallocations and deallocations on the cyclic thread from the first exchange
through the final bus shutdown. The actor and planner are outside that window.
Controller unit tests also check program ownership after cancellation.

The [coordinated worker tests](../../crates/boundless-cnc/src/cycle/reactive/tests/composite.rs)
use the same simulated bus and allocator as standalone reactive execution.
Check both child orders, independent completion, endpoint drift, delayed
feedback, pause and resume, stop, disconnection and reversal. Verify that
failed activation and numerical errors cannot publish a partial command,
recoverable faults retain braking commands, and hardware failures override
motion faults. Include stream rejection and retirement in heap checks.

Run the seeded long test with
`cargo test --release --locked -p boundless-cnc --lib million_tick_composite_worker -- --ignored --nocapture`.
Count at least one million moving exchanges across fresh finite worker
runs. Check sampled velocity, acceleration, jerk and position continuity on
both axes, stationary gaps, reversal, feedback lag, pause, resume, controlled
stop, starvation and rejected requests. The ordinary suite also exercises
real planner threads with full channels and cancellation during a hold.
The [teardown tests](../../crates/boundless-cnc/src/producer/teardown.rs)
check bus shutdown, worker join, terminal sender disconnection and release
of the final planner gate reference within bounded waits.

## CNC reactive polyline

Run `cargo test --locked -p boundless-cnc --lib polyline` and
`cargo test --release --locked -p boundless-cnc --lib polyline -- --include-ignored`.
The [functional cases](../../crates/boundless-cnc/src/cycle/reactive/tests/polyline.rs)
cover the signed action channel, rest and departure, geometry, noncontiguous
machine order, stationary references, rejection, lifecycle and fault handling.
The [stress case](../../crates/boundless-cnc/src/cycle/reactive/tests/polyline_stress.rs)
runs 100 sequences of 10,000 logical 1 ms exchanges against the simulated
worker bus, plus shutdown. It checks all three drives, finite differences,
turns, endpoint holds, coordinated pause and resume, stop, and the shared
allocator counters. Setup, trace reclamation and disconnecting the caller
are excluded. Invalid targets on either child have a separate fault test.

## Reactive traversal sequences

Run `cargo test --locked -p boundless-cnc --lib sequence` and
`cargo test --release --locked -p boundless-cnc --lib million_sequence_worker_exchanges -- --ignored`.
The four-direction fixture compares every exchange with seven standalone
attempts ordered 1, 2, 3, 4, 2, 4, 4. Other fixtures include stationary
retries, all mapped geometry families, future ownership conflicts, delayed
and failed settlement, stale input on the confirming exchange, interrupted
returns and independent composite motion. The release workload counts at
least one million exchanges through completion across different queue
sizes. It checks departure order and inverse-rotates excursions for the
existing geometric and dynamic verifier. The simulated bus enforces zero
steady-state heap calls including transitions.

## Periodic retraction and dwell

Run `cargo test --locked -p boundless-cnc --lib periodic` and
`cargo test --release --locked -p boundless-cnc --lib million_periodic_worker_exchanges -- --ignored`.
Compare exchanged setpoints against independent signed velocity runs for
lines, polylines, arcs and mixed geometry. Check partial periods, zero dwell,
terminal ties, delayed and missing settlement, fresh demand, pause, stop,
fault, sequence flags and independent peer movement. The stress fixture
counts at least one million simulated worker exchanges, verifies geometric
and dynamic bounds and uses the existing cyclic allocation guard. Run the
timed and sequence suites as regressions with the policy disabled.

Run `cargo test --release --locked -p boundless-cnc --lib partial -- --include-ignored`
for partial returns. The simulated owner exercises all mapped geometries,
protected joins, active reverse demand, unreachable and unrepresentable
targets, delayed and missing confirmation, dwell, interruption, re-entry,
sequence counters and composition. The million-exchange case includes
reversal, fallback, fault, pause and stop with the same allocation guard.
In the core, check local arrival across offset rounding and block changes
with `cargo test --locked -p boundless-core --test reactive_bound_geometry`.

## Timed traversal

Run `cargo test --locked -p boundless-cnc --lib timed` and
`cargo test --release --locked -p boundless-cnc --lib million_timed_geometric_worker_exchanges -- --ignored`.
The simulated bus compares exchanged batches with independently driven
mixed geometry, covering acceleration, cruise, reversals, holds, joins,
deadline ties, full circles, delayed settlement and terminal holds.
Lifecycle tests exercise both phases and composite peers. The release
stress budget counts at least one million exchanges through settlement
across fresh runs, excluding post-completion holds. It varies geometry,
duration and demand, checks pause and resume, and separately interrupts
both phases with stop and invalid input. The geometric verifier checks
reachable pieces and finite axis steps, speed, acceleration and jerk.
The worker heap guard covers steady-state exchanges.

## Normalized external demand and reversal

Run `cargo test --locked -p boundless-cnc --lib external` and
`cargo test --release --locked -p boundless-cnc --lib million_external_geometric_worker_exchanges -- --ignored`.
Check both scales and adjacent invalid floats, step and noisy signals,
invalid images and controlled fault braking. Compare each next exchange
with independent scalar integration. Test axis motion, a diagonal line,
polyline corners, arcs, full circles and mixed paths in both directions.
The geometry suite projects exchanged points onto the original elements.
Stress uses 64 runs of at least 16,000 exchanges on two machine planes,
compares the independent peer against its own worker trace and uses the
same heap guard as the mixed tests. Separate fault runs inject missing,
stale, nonfinite and out-of-range demands. The reversal tests verify
initial states and timing against the [workload](benchmarking.md#external-control-and-reversal).

## Cyclic reactive control

Run `cargo test --locked -p boundless-cnc --lib cyclic` and
`cargo test --release --locked -p boundless-cnc --lib million_cyclic_geometric_worker_exchanges -- --ignored`.
The real worker mirrors axis feedback and samples one process image per
exchange. An independent tracker verifies N to N + 1 timing. Compare all
four geometric traces with external commands and compare composite slots
against separate runs. Cover conflicting authorities, freeze and resume,
restart, stale, unavailable and nonfinite inputs, controller errors,
invalid drive feedback and numerical failure from a subnormal jerk step.
The release stress case checks 64 runs of 16,000 exchanges plus coordinated
fault cases. It reuses the mixed geometry, dynamics and allocation checks
below, including the same shutdown boundary.

## Mixed CNC execution

Run `cargo test --locked -p boundless-cnc --lib geometric` and
`cargo test --release --locked -p boundless-cnc --lib million_geometric_worker_exchanges -- --ignored`.
The simulated bus checks references against independent core playback,
protected arrivals, reversals, closed crossings, restart, mapping and
coordinated faults. The stress case uses 64 runs of 16,000 exchanges
at a logical millisecond. It reconstructs distance and checks tangents,
finite differences, plane ownership and peer motion. The existing heap
guard covers exchanges through shutdown, excluding the deliberate
channel disconnect and destruction after the loop. Short replay compares
two independent traces. Keep the actor exit regressions in the CNC suite.

## Reactive CNC execution

Run `cargo test --locked -p boundless-cnc --test reactive_controller --test reactive_faults`
in debug and release profiles for production startup, signed velocity changes,
command admission, delayed feedback, fault publication and shutdown.

Run `cargo test --release --locked -p boundless-cnc --lib cycle::reactive::`.
The [simulated bus](../../crates/boundless-cnc/src/cycle/reactive/tests.rs)
drives the actual worker with logical ticks, nonzero measured origins and the
middle axis selected. Check command order and derivatives, zero crossings,
feedback delays, hold, restart, disconnection, invalid requests, numerical
failures and drive faults. The thread-local counting allocator covers the
cyclic exchanges, command preparation and settling. Test setup, trace
reclamation and dropping the simulated caller's sender are outside the
measured intervals. All shutdown braking after disconnection is measured.

The [reactive path worker tests](../../crates/boundless-cnc/src/cycle/reactive/tests/path.rs)
run the same simulated bus and allocation tracker with a reordered,
noncontiguous two-axis line beside a held axis. They cover axis limits,
alignment, reversals, endpoint holds and departure, pause, resume, stop,
settling of the slowest drive, faults, shared velocity inputs and rejection
of invalid mappings and changed origins.

## Temporary scalar bounds

Run `cargo test --release --locked -p boundless-core --test reactive_linear_stress --test reactive_bound_geometry --test reactive_bound_stress -- --include-ignored`.
The line tests integrate an independent stopping envelope and compare the
continuation of rejected updates with an untouched tracker. Geometry tests
cover full turns, crossing branches, knots and local rounding at large offsets.
The stress test covers 1,044,000 ticks across the four path families with
the heap guard enabled. It independently evaluates axis frames, derivatives,
jerk-based Taylor bounds, stationary holds and rejection atomicity.

## Streaming mixed operations

Exercise lazy sources larger than the queue, prolonged backpressure,
planned continuity across chunks, modal state, source transitions and
controlled starvation. Cover explicit end, pause/resume, stop and fault
while work is pending. Check that the producer reclaims resources and the
worker performs no heap activity. Stress at least one million cycles across
multiple windows and include an external SDK fixture for lazy construction.
See [mixed operations](mixed-operations.md) for the public contracts.

## Mapped process I/O

The CNC process mapping and sequence tests cover exchange cutoffs, versioned
confirmation, input quality and ordered writes. The process stress test
exercises the cyclic allocation boundary. Run targeted checks with
`cargo test --offline -p boundless-cnc --test process_mapping --test process_sequence`
and `cargo test --release --offline -p boundless-cnc --test process_stress --test executable_stress -- --include-ignored`
for pressure and million-cycle coverage. Keep registry admission and publication
outside the cyclic allocation guard.
