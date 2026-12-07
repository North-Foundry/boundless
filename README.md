# Boundless

**Boundless — An extensible CNC motion kernel written in Rust.**

Boundless is North Foundry's hardware-independent foundation for CNC, EDM,
robotics, scientific instruments, and precision positioning. It provides dynamic-dimensional mathematics, configurable
axes, duration and feed programming, deterministic simulation, and CSV traces
with JSON metadata and analytical commanded velocities. External Rust applications can add their own geometric paths.

**This simulation-only foundation must never directly control physical machinery.**

## Architecture

| Crate | Responsibility |
| --- | --- |
| `boundless-math` | Runtime-dimensional affine points and vectors, finite arithmetic and explicit tolerances |
| `boundless-core` | Axis spaces, absolute positions, geometric paths, path metrics, motion planning and interpolation driven by elapsed time |
| `boundless-sim` | Virtual execution, movement sequencing, time-ordered samples and trace export |
| `boundless-sdk` | Public facade, prelude, extension API and runnable examples |
| `boundless-cli` | The `boundless` simulation command, built on the SDK |

The application supplies geometry and a duration or requested feed. The core
planner measures linear paths for feed programming and supplies the executable
duration to `TimedMovement`. The simulator uses a global cycle grid and samples
every exact endpoint. Linear, rotary and generic axes share geometric progress
while keeping their own units.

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
consumers can add `default-features = false` to that dependency.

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
```

Each example writes a distinct CSV and companion JSON file in `output/`.
Move the existing output pair before rerunning an example.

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

The two rows shown are the initial and final samples. Trace v2 preserves the
position columns and appends the axis and path velocity columns. Empty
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
