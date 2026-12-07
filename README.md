# Boundless

**Boundless — An extensible CNC motion kernel written in Rust.**

Boundless is North Foundry's hardware-independent foundation for CNC, EDM,
robotics, scientific instruments, and precision positioning. The initial
version provides dynamic-dimensional mathematics, configurable axes, geometric
and temporal interpolation, deterministic simulation, and CSV traces with JSON
metadata. External Rust applications can add their own geometric paths.

**This simulation-only foundation must never directly control physical machinery.**

## Architecture

| Crate | Responsibility |
| --- | --- |
| `boundless-math` | Runtime-dimensional affine points and vectors, finite arithmetic and explicit tolerances |
| `boundless-core` | Axis spaces, absolute positions, geometric paths and interpolation driven by elapsed time |
| `boundless-sim` | Virtual execution, movement sequencing, time-ordered samples and trace export |
| `boundless-sdk` | Public facade, prelude, extension API and runnable examples |
| `boundless-cli` | The `boundless` simulation command, built on the SDK |

The application supplies geometry and duration. Core maps elapsed time to
geometric progress, and the simulator drives core on a global cycle grid with
additional samples at exact movement endpoints. Linear, rotary and generic
axes share progress while keeping their own units.

## Getting started

Install stable Rust with Cargo, rustfmt and Clippy. From the repository root,
build and run the CLI with these commands.

```bash
cargo build --workspace --all-features --locked
cargo run -p boundless-cli -- simulate demo --output output/trace.csv
cargo run -p boundless-cli -- simulate linear --axes X,Y,Z --from 0,0,0 --to 10,20,30 --duration-ms 2000 --cycle-us 1000 --output output/linear.csv
cargo run -p boundless-cli -- --help
```

The executable is available as `target/debug/boundless` (`boundless.exe` on
Windows). The configurable command accepts a comma-separated list of linear
axes of any positive length and decimal or negative coordinates. Output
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
```

Each example writes a distinct CSV and companion JSON file in `output/`.
Move the existing output pair before rerunning an example.

## Trace output

The three-axis CLI command above produces these initial CSV rows.

```csv
sample,time_ns,movement_index,X.position,Y.position,Z.position
0,0,,0,0,0
1,1000000,0,0.005,0.01,0.015
2,2000000,0,0.01,0.02,0.03
```

The last row is `2000,2000000000,0,10,20,30`. The companion
`output/linear.meta.json` contains format version `1`, cycle time
`1000000`, duration `2000000000`, sample count `2001`, movement count
`1` and three ordered linear axis definitions with units `mm`. See the
[version-one file contract](.agents/docs/trace-format.md).

## Current limits

Trace coordinates are ideal commands. Rotary coordinates are continuous and
mixed-unit axis spaces have no implicit physical metric. Movement boundaries
can have velocity discontinuities. The kernel provides geometry and explicit
time parameterization. Physical feedback, hardware integration, real-time
execution, G-code, kinematics and feed-rate planning are outside this release.

## Development

```bash
cargo fmt --all -- --check
cargo check --workspace --all-targets --all-features --locked
cargo clippy --workspace --all-targets --all-features --locked -- -D warnings
cargo test --workspace --all-targets --all-features --locked
cargo test --workspace --doc --all-features --locked
cargo build --workspace --all-features --locked
cargo test -p boundless-sdk --no-default-features --locked
```

See the [project instruction index](AGENTS.md) for design and test documentation.
