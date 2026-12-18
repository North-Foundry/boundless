# Boundless

**Boundless — An extensible motion control platform written in Rust.**

Boundless is North Foundry's hardware-independent foundation for CNC, XYZC,
robotics, scientific instruments, and precision positioning. It provides
dynamic-dimensional mathematics, configurable axes, geometric and temporal
motion, extensible temporal profiles, per-axis kinematic constraints,
constrained planning, explicit-time behavioral execution, validation hooks,
deterministic simulation, and CSV traces with JSON metadata and analytical
commanded velocities. External Rust applications can add geometry, profiles,
profile generators, motion primitives, and validators.

Boundless provides motion infrastructure. Primitives define motion behavior.
Validators enforce motion constraints. Boundless is motion-only. Host
applications own PLC logic, process control, machine I/O, alarms, and the HMI.

Boundless does not directly drive physical hardware and makes no real-time or
physical-safety guarantees. Rust extensions execute as trusted in-process code;
the kernel cannot guarantee that third-party code terminates, meets timing
requirements, or avoids panics.

## Architecture

| Crate | Responsibility |
| --- | --- |
| `boundless-math` | Runtime-dimensional affine points and vectors, finite arithmetic, explicit tolerances, dense matrices, and extensible least-squares solvers |
| `boundless-kinematics` | Generic mechanical graphs, joints, frames, transmissions, constraints, forward evaluation, tasks, numerical Jacobians, and bounded inverse solving with configurable mathematical solvers |
| `boundless-core` | Axis spaces, path and execution contracts, temporal profiles, kinematic constraints, planning, typed limits, validation, interpolation, and shared Euclidean linear-length measurement |
| `boundless-sdk` | Public extension API over core geometry, profiles, kinematic planning, execution contracts, and diagnostics |
| `boundless-standard` | Standard machine models, constant-velocity and trapezoidal profiles, trapezoidal generation, built-in linear and timed movement primitives, dwell, position-limit validator, and Euclidean metric |
| `boundless-sim` | Bounded virtual observation, movement sequencing, time-ordered samples, and trace export |
| `boundless-cli` | The `boundless` simulation command, built on the SDK and simulator |
| `boundless-benchmark` | Standardized `.blb` toolkit, Git-aware historical runner, reports, history, and replay |

The application supplies geometry and a duration or requested feed. The core
planner measures linear paths for feed programming through the shared
`euclidean_linear_length` measurement and supplies the executable duration to
`TimedMovement`. The standard crate provides the default `EuclideanMetric`
that uses this same measurement. The simulator uses a global cycle grid and
samples every exact endpoint. Linear, rotary and generic axes share geometric
progress while keeping their own units.

## Behavioral execution

The core motion executor runs a FIFO of native or application-defined motion
primitives using explicit `Duration` budgets. Each primitive proposes one
target or an ordered chain of waypoints. Native and external primitives use the
same public contract. The executor invokes configured validators automatically
before committing a proposal; a failed invocation leaves its candidate
position and elapsed time uncommitted. Execution snapshots report committed
state, and fault steps retain events and exact time accounting up to failure.

Paused ticks preserve the current position and logical time. A zero-duration
tick can drive zero-time work, while a positive tick that ends exactly at a
primitive boundary defers activation of the next primitive. To bound zero-time
work, one tick yields after 1,024 zero-time completions and reports unused time.
See the focused guides for [execution](.agents/docs/execution.md),
[primitives](.agents/docs/primitives.md), [cursors](.agents/docs/cursors.md),
[trajectories](.agents/docs/trajectories.md),
[validation](.agents/docs/validation.md), and
[diagnostics](.agents/docs/diagnostics.md).

Mechanical kinematics is an independent crate over `boundless-math`. It
compiles generic links, joints, frames, actuators, transmissions, constraints,
and tasks into reusable runtime models, then evaluates forward kinematics and
relative frame transforms or solves bounded inverse problems.
`boundless_standard::kinematics` builds the bed-slinger and two XYZC models with
the public graph API. Motion execution integration is pending.
See [kinematics](.agents/docs/kinematics.md).

The inverse solver separates kinematics from mathematics. It constructs the
scaled augmented damped system and delegates the dense solve to a configurable
`LeastSquaresSolver`. The default remains normal-equations Cholesky; Householder
QR and one-sided Jacobi SVD can be selected without changing a mechanical model,
task, Jacobian or integration rule. The contract, supported shapes, workspace
behavior and numerical limits are documented in
[solvers](.agents/docs/solvers.md).

## Benchmarking

`boundless-benchmark` centralizes measurement, statistics, reporting, history
and Git-aware orchestration while each crate owns its benchmarks under
`benches/performance/<name>/` with a matching Rust file, `.blb` definition and
`logs/` directory. Normal historical runs compile the selected workload and
toolkit against revision subject sources in detached temporary worktrees;
true replay restores the original benchmark implementation and toolkit commits
from Git. Measurement configuration is centralized, timing uses adaptive
sampling with explicit reliability checks, and pairwise comparisons alternate
execution order. Compilation and process startup stay outside measured
operations. Reports are generated as deterministic Markdown/JSON pairs, dirty
snapshots use `.invalid` names, and structured reports can be replayed.
`boundless-state` provides the first migrated crate-owned benchmarks.

```bash
cargo run --release -p boundless-benchmark -- list
cargo run --release -p boundless-benchmark -- list --crate boundless-state --json
cargo run --release -p boundless-benchmark -- run --crate boundless-state --benchmark memory --profile smoke
cargo run --release -p boundless-benchmark -- compare --crate boundless-state --benchmark memory --from first --to HEAD --profile smoke
cargo run --release -p boundless-benchmark -- history --crate boundless-state --benchmark memory
cargo run --release -p boundless-benchmark -- replay <report-json-or-md-path>
```

Reports and logs are stored per benchmark under `logs/`. See
[benchmarking](.agents/docs/benchmarking.md) and the
[performance policy](.agents/docs/performance.md).

## Temporal profiles and constrained planning

Geometry answers where motion happens; a `MotionProfile` answers how normalized
progress evolves over time. Compose any public profile with a path through
`TimedMovement::with_profile`. A profile reports normalized progress and
optional first, second, and third derivatives; unavailable derivatives remain
`None` and are never treated as zero. Existing duration-based constructors
retain uniform progression.

For standard feed-programmed linear motion, configure per-axis limits and
select a profile generator:

```rust
use boundless_sdk::prelude::*;
use boundless_standard::{LinearMovement, TrapezoidalProfileGenerator};

let limits = AxisKinematicLimits::builder(axes.clone())
    .axis(
        "X",
        AxisKinematicLimit::default()
            .with_velocity(120.0)?
            .with_acceleration(1500.0)?
            .with_deceleration(1500.0)?,
    )
    .build()?;

let movement = LinearMovement::builder()
    .axis("X", 120.0)
    .timing(FeedRate::millimeters_per_second(100.0)?)
    .kinematic_limits(limits)
    .profile_generator(TrapezoidalProfileGenerator)
    .build()?;
```

Per-axis limits are projected onto one normalized progress parameter. Different
axes may limit velocity, acceleration, and deceleration. The requested feed and
the projected axis velocity are both upper bounds; short moves become
triangular. `MotionPlanner::plan_linear_constrained` exposes the same pipeline
directly, and the generator contract is public, so applications can supply
custom or future profile strategies without changing the kernel. The standard
trapezoidal profile permits acceleration jumps. For bounded affine jerk,
configure a finite jerk limit on a moving axis and select
[`SCurveMotionLaw`](.agents/docs/s-curve.md). All axes share one profile.
The [XYZ comparison](crates/boundless-sim/examples/s_curve_comparison.rs)
shows both laws using the same blocks and executor.

For connected feed blocks, use `MotionPlanner::plan_sequence` with
`ForwardBackwardLookAhead` or `ExactStopLookAhead`. Each plan starts and
ends at rest. The [complete execution example](crates/boundless-standard/examples/continuous_motion.rs)
shows how to supply limits, select the generator, and enqueue a borrowed plan.
See [batch planning](.agents/docs/planning.md) for feasibility and rounding.

```bash
cargo run -p boundless-standard --example continuous_motion
cargo run -p boundless-sim --example sequence_planning
cargo run -p boundless-sim --example s_curve_comparison > motion.csv
```

Build standard partial-target movements with
`boundless_standard::primitives::LinearMovement::builder()` and
`.axis(name, value)`; call `.incremental()` to treat those values as offsets
from the position at activation. Applications can use
`MotionExecutor::builder` with
`boundless_standard::validation::PositionLimitValidator`. Configure bounds with
`AxisLimits::builder(axis_space.clone())`
`.axis(name, AxisLimit::new(Some(min), Some(max))?).build()?`, then construct
the validator with the infallible
`boundless_standard::validation::PositionLimitValidator::new(limits)`. Other
paths are `boundless_standard::primitives::{LinearMovementBuilder,
TimedMovementPrimitive, Dwell}` and
`boundless_standard::metrics::EuclideanMetric`.

`boundless-sim` provides bounded virtual observation and trace export.
`drive_executor` advances an executor using a positive cycle and a
`NonZeroUsize` tick limit. Its observer receives each successful
`ExecutionStep` and the partial step on failure.

## Getting started

Install stable Rust with Cargo, rustfmt and Clippy. From the repository root,
build and run the CLI with these commands.

```bash
cargo build --workspace --all-features --locked
cargo run -p boundless-cli -- simulate demo --output output/trace.csv
cargo run -p boundless-cli -- simulate linear --axes X,Y,Z --from 0,0,0 --to 10,20,30 --duration-ms 2000 --cycle-us 1000 --output output/linear.csv
cargo run -p boundless-cli -- simulate linear --axes X,Y --from 0,0 --to 10,10 --feed 600 --feed-unit mm/min --cycle-us 1000 --output output/feed.csv
cargo run -p boundless-cli -- --help
```

The executable is available as `target/debug/boundless` (`boundless.exe` on
Windows). The configurable command accepts a comma-separated list of linear
axes of any positive length and decimal or negative coordinates. Use either
`--duration-ms` or `--feed` with `--feed-unit mm/min` or `--feed-unit mm/s`.
The planner accepts `deg/min` and `deg/s` for rotary spaces. Output
directories are created as needed. Pass `--overwrite` to replace existing
trace outputs.

## Rust libraries

Choose the libraries required by the application. Most motion applications
use the SDK contracts plus the standard implementations. Add the simulator
when virtual traces are required.

```toml
[dependencies]
boundless-sdk = { path = "../boundless/crates/boundless-sdk" }
boundless-standard = { path = "../boundless/crates/boundless-standard" }
boundless-sim = { path = "../boundless/crates/boundless-sim" }
```

Custom primitives and validators implement traits imported from
`boundless-sdk`. Ready-made movements are imported from
`boundless-standard`. The simulator depends on both libraries.

```rust
use std::time::Duration;
use boundless_sdk::prelude::*;
use boundless_sim::Simulation;

/**
 * Execute an absolute move on a virtual clock and export its samples.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("slide").rotary("swivel").build()?;
    let mut simulation = Simulation::builder()
        .axis_space(axes)
        .initial_position([0.0, 350.0])
        .build()?;
    simulation.move_linear([10.0, 10.0], Duration::from_secs(2))?;
    simulation.run()?.export_csv("output/slide_and_swivel.csv")?;
    Ok(())
}
```

The default cycle is 1 ms. Implement `Path` for custom geometry, wrap it in
`TimedMovement` and append it to the simulation. See the [SDK guide](.agents/docs/sdk.md)
for the extension contract and the [custom path example](crates/boundless-sim/examples/custom_path.rs).

```bash
cargo run -p boundless-sim --example linear_2d
cargo run -p boundless-sim --example linear_3d
cargo run -p boundless-sim --example sequential_movements
cargo run -p boundless-sim --example multidimensional_axes
cargo run -p boundless-sim --example custom_path
cargo run -p boundless-sim --example feed_programming
cargo run -p boundless-sim --example mixed_programming
cargo run -p boundless-sim --example rotary_feed
cargo run -p boundless-standard --example primitive_execution
cargo run -p boundless-standard --example pause_and_resume
cargo run -p boundless-standard --example custom_validator
cargo run -p boundless-standard --example machine_position_limits
cargo run -p boundless-standard --example adaptive_movement
cargo run -p boundless-standard --example adaptive_contour_movement
cargo run -p boundless-standard --example multidimensional_movement
cargo run -p boundless-standard --example profiled_linear_movement
cargo run -p boundless-sim --example profiled_linear_movement
```

The `boundless-sim` examples write CSV and companion JSON files in `output/`;
move an existing pair before rerunning them. The `boundless-standard` examples
execute motions and print or assert results without writing trace files.

## Trace output

The feed command above traces a `14.142135623730951 mm` path in
`1414213563 ns`. The companion JSON records the original `600 mm/min`
request, executable timing, and velocity units. Interior axis velocities are
about `7.07106781 mm/s` each. The effective path velocity is about `10 mm/s`.

```csv
sample,time_ns,movement_index,X.position,Y.position,X.velocity,Y.velocity,path.velocity
0,0,,0,0,,,
1415,1414213563,0,10,10,,,
```

The two rows shown are the initial and final samples. The trace advances on
successive global cycle budgets, capped at the final time. Off-grid movement
completions are observed within those ticks and recorded once. Trace v2
preserves the position columns and appends the axis and path velocity columns. Empty
velocity fields denote unavailable values, including at movement boundaries.
See the [trace file contract](.agents/docs/trace-format.md).

## Contour control

[Geometric planning](.agents/docs/path-planning.md) supports exact paths,
mandatory stops and explicitly bounded circular blends. Run the
[three-axis example](crates/boundless-standard/examples/contour.rs) with
`cargo run -p boundless-standard --example contour`. Compare different
tolerances with `cargo run -p boundless-sim --example contour_comparison`.

## Streaming affine motion

Use [StreamingPlanner](.agents/docs/streaming.md) to feed a bounded window
of exact linear blocks into a prepared executor. Run
`cargo run --locked -p boundless-sim --example streaming` to see starvation,
synchronization and permanent completion. The [implementation report](STREAMING_LOOK_AHEAD_REPORT.md)
covers the prefix proof, stopping invariant and measured trade-offs.

## Current limits

Trace coordinates and velocities are ideal commands. The default metric
supports homogeneous millimeter or degree axes. Degree lengths are distances
in continuous rotary coordinate space. Duration programming also supports
generic, mixed-unit, and custom paths. Feed programming requires a measurable
nonzero line or a certified arc-length curve in a coordinated batch. The planner rounds the measured length-to-feed ratio
upward to integer nanoseconds. Constant-velocity progression still permits
velocity discontinuities. The trapezoidal profile limits acceleration and
deceleration but has discontinuous acceleration and undefined jerk at phase
boundaries. Nonlinear jerk-limited planning, curvature-continuous blending,
dynamic feed override, changes to active motion,
real-time execution, hardware integration, G-code, and machine kinematics
remain outside this milestone.

## Development

```bash
cargo fmt --all -- --check
cargo check --workspace --all-targets --all-features --locked
cargo clippy --workspace --all-targets --all-features --locked -- -D warnings
cargo test --workspace --all-targets --all-features --locked
cargo test --workspace --doc --all-features --locked
cargo build --workspace --all-features --locked
```

See the [project instruction index](AGENTS.md) for design and test documentation.
