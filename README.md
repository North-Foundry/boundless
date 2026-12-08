# Boundless

**Boundless — An extensible motion control platform written in Rust.**

Boundless is North Foundry's hardware-independent foundation for CNC, EDM,
robotics, scientific instruments, and precision positioning. It provides
dynamic-dimensional mathematics, configurable axes, geometric and temporal
motion, explicit-time behavioral execution, validation hooks, deterministic
simulation, and CSV traces with JSON metadata and analytical commanded
velocities. External Rust applications can add geometry, motion primitives,
and validators.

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
| `boundless-math` | Runtime-dimensional affine points and vectors, finite arithmetic and explicit tolerances |
| `boundless-core` | Axis spaces, path and execution contracts, planning, typed limits, validation, interpolation, and shared Euclidean linear-length measurement |
| `boundless-standard` | Built-in linear and timed movement primitives, dwell, position-limit validator, and Euclidean metric |
| `boundless-sim` | Bounded virtual observation, movement sequencing, time-ordered samples and trace export; uses the borrowed timed primitive from standard |
| `boundless-sdk` | Public facade, prelude, extension API and runnable examples; re-exports standard types at existing root and prelude paths |
| `boundless-cli` | The `boundless` simulation command, built on the SDK |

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

Build standard partial-target movements with
`boundless_standard::primitives::LinearMovement::builder()` and
`.axis(name, value)`; call `.incremental()` to treat those values as offsets
from the position at activation. Applications can use
`MotionExecutor::builder` with
`boundless_standard::validation::PositionLimitValidator`. Configure bounds with
`AxisLimits::builder(axis_space.clone())`
`.axis(name, AxisLimit::new(Some(min), Some(max))?).build()?`, then construct
the validator with the infallible
`boundless_standard::validation::PositionLimitValidator::new(limits)`. These
standard types are also re-exported at the `boundless_standard` crate root and
from the established `boundless_sdk` root and prelude imports. Other canonical
paths are `boundless_standard::primitives::{LinearMovementBuilder,
TimedMovementPrimitive, Dwell}` and
`boundless_standard::metrics::EuclideanMetric`; each is also available at the
`boundless_standard` root.

With the `simulation` feature, `drive_executor` advances an executor using a
positive cycle and a `NonZeroUsize` tick limit. Its observer receives each
successful `ExecutionStep` and the partial step on failure. `RunOutcome`
reports the final snapshot, tick count, completion state, and any unused time;
`GenericSimulationError` retains the typed executor error.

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
The SDK also accepts `deg/min` and `deg/s` for rotary spaces. Output
directories are created as needed. Pass `--overwrite` to replace existing
trace outputs.

## Rust SDK

Use `boundless-sdk = { path = "../boundless/crates/boundless-sdk" }` in a
neighboring application and adjust the path to your checkout. Core-only
consumers can add `default-features = false` to that dependency. This keeps
`boundless-standard` available without simulation and does not add serde.

```rust
use std::time::Duration;
use boundless_sdk::prelude::*;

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
for the extension contract and the [custom path example](crates/boundless-sdk/examples/custom_path.rs).

```bash
cargo run -p boundless-sdk --example linear_2d
cargo run -p boundless-sdk --example linear_3d
cargo run -p boundless-sdk --example sequential_movements
cargo run -p boundless-sdk --example multidimensional_axes
cargo run -p boundless-sdk --example custom_path
cargo run -p boundless-sdk --example feed_programming
cargo run -p boundless-sdk --example mixed_programming
cargo run -p boundless-sdk --example rotary_feed
cargo run -p boundless-sdk --example primitive_execution
cargo run -p boundless-sdk --example pause_and_resume
cargo run -p boundless-sdk --example custom_validator
cargo run -p boundless-sdk --example machine_position_limits
cargo run -p boundless-sdk --example adaptive_movement
cargo run -p boundless-sdk --example adaptive_contour_movement
cargo run -p boundless-sdk --example multidimensional_movement
```

Only the original timed simulation examples write CSV and companion JSON files
in `output/`; move an existing pair before rerunning those examples. The new
core examples execute motions and print or assert results without writing
trace files.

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

## Current limits

Trace coordinates and velocities are ideal commands. The default metric
supports homogeneous millimeter or degree axes. Degree lengths are distances
in continuous rotary coordinate space. Duration programming also supports
generic, mixed-unit, and custom paths. Feed programming requires a measurable
nonzero linear path. The planner rounds the measured length-to-feed ratio
upward to integer nanoseconds. The constant-progress law permits velocity
discontinuities. Acceleration planning, real-time execution, hardware
integration, G-code, and machine kinematics remain outside this milestone.

## Development

```bash
cargo fmt --all -- --check
cargo check --workspace --all-targets --all-features --locked
cargo clippy --workspace --all-targets --all-features --locked -- -D warnings
cargo test --workspace --all-targets --all-features --locked
cargo test --workspace --doc --all-features --locked
cargo build --workspace --all-features --locked
cargo check -p boundless-sdk --no-default-features --all-targets --locked
cargo test -p boundless-sdk --no-default-features --locked
```

See the [project instruction index](AGENTS.md) for design and test documentation.
