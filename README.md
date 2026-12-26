# Boundless

**Boundless — An extensible motion control platform written in Rust.**

Boundless is North Foundry's hardware-independent foundation for CNC, XYZC,
robotics, scientific instruments, and precision positioning. It provides
dynamic-dimensional mathematics, configurable axes, geometric and temporal
motion, extensible temporal profiles, per-axis kinematic constraints,
constrained planning, explicit-time behavioral execution, validation hooks,
virtual devices and CSV exchange traces with commanded and observed velocities. External Rust applications can add geometry, profiles,
profile generators, motion primitives, and validators.

Boundless provides motion infrastructure. Primitives define motion behavior.
Validators enforce motion constraints. Boundless is motion-only. Host
applications own PLC logic, process control, hardware integration, alarms, and the HMI.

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
| `boundless-sim` | Virtual drives, process devices and bounded exchange traces |
| `boundless-cli` | Runs G-code through the production CNC on a virtual bus |
| `boundless-benchmark` | Standardized `.blb` toolkit, Git-aware historical runner, reports, history, and replay |

The application supplies geometry and a duration or requested feed. The core
planner measures linear paths for feed programming through the shared
`euclidean_linear_length` measurement and supplies the executable duration to
`TimedMovement`. The standard crate provides the default `EuclideanMetric`
that uses this same measurement. The CNC exchanges commands and feedback on its configured cycle. Linear, rotary and generic axes share geometric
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
The [XYZ comparison](crates/boundless-standard/examples/s_curve_comparison.rs)
shows both laws using the same blocks and executor.

For connected feed blocks, use `MotionPlanner::plan_sequence` with
`ForwardBackwardLookAhead` or `ExactStopLookAhead`. Each plan starts and
ends at rest. The [complete execution example](crates/boundless-standard/examples/continuous_motion.rs)
shows how to supply limits, select the generator, and enqueue a borrowed plan.
See [batch planning](.agents/docs/planning.md) for feasibility and rounding.

```bash
cargo run -p boundless-standard --example continuous_motion
cargo run -p boundless-standard --example sequence_planning
cargo run -p boundless-standard --example s_curve_comparison > motion.csv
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

`boundless-sim` provides virtual drives, process devices and bounded exchange traces.

## Getting started

Install stable Rust with Cargo, rustfmt and Clippy. From the repository root,
build and run the CLI with these commands.

```bash
cargo build --workspace --all-features --locked
cargo run -p boundless-cli -- simulate PROGRAM.nc --axes X,Y,Z --cycle-ms 1 --out output/trace.csv
cargo run -p boundless-cli -- --help
```

The CLI loads a G-code program and runs it through the production CNC on a virtual bus. Use `--overwrite` to replace an existing trace.

## Rust libraries

Use the production CNC with `boundless_sim::VirtualBus` for virtual machines.
Configure typed process channels with `with_layout` and attach a bounded
device callback with `with_device`. See [device example](crates/boundless-sim/examples/device.rs)
and [simulation guide](.agents/docs/simulation.md).

## Trace output

The simulation trace records commanded setpoints and observed feedback from
successful exchanges. Export outside the cyclic worker. See the CLI options
in [options.rs](crates/boundless-cli/src/arguments.rs).

## Contour control

[Geometric planning](.agents/docs/path-planning.md) supports exact paths,
mandatory stops and explicitly bounded circular blends. Run the
[three-axis example](crates/boundless-standard/examples/contour.rs) with
`cargo run -p boundless-standard --example contour`. Compare different
tolerances with `cargo run -p boundless-standard --example contour_comparison`.

## Streaming affine motion

Use [StreamingPlanner](.agents/docs/streaming.md) to feed a bounded window
of exact linear blocks into a prepared executor. Run
`cargo run --locked -p boundless-standard --example streaming` to see starvation,
synchronization and permanent completion. The [implementation report](STREAMING_LOOK_AHEAD_REPORT.md)
covers the prefix proof, stopping invariant and measured trade-offs.

## Current limits

Trace columns distinguish commanded and observed coordinates and velocities. The default metric
supports homogeneous millimeter or degree axes. Degree lengths are distances
in continuous rotary coordinate space. Duration programming also supports
generic, mixed-unit, and custom paths. Feed programming requires a measurable
nonzero line or a certified arc-length curve in a coordinated batch. The planner rounds the measured length-to-feed ratio
upward to integer nanoseconds. Constant-velocity progression still permits
velocity discontinuities. The trapezoidal profile limits acceleration and
deceleration but has discontinuous acceleration and undefined jerk at phase
boundaries. Nonlinear jerk-limited planning, curvature-continuous blending,
dynamic feed override, changes to active motion,
hard real-time guarantees, physical hardware integration, and mechanical kinematics integration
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
