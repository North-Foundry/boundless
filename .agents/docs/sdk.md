# SDK

Use `boundless-sdk` as a normal Cargo dependency. The crate root re-exports the public mathematical, axis, motion and simulation types. `boundless_sdk::prelude::*` imports the frequently used types, the `Path` trait and its sample validation helper. The default `simulation` feature includes the simulator and trace export. Set `default-features = false` for geometry and interpolation without simulation and serialization dependencies.

Define an `AxisSpace` with its builder and construct absolute coordinates using `space.position([...])`. Feed matching endpoints to `LinearPath::new`, pair the path with a positive `Duration` using `TimedMovement::new` and call `sample(elapsed, buffer)` or `position_at(elapsed)` directly. In a simulation, use `Simulation::builder()` to supply the axis space, initial coordinates and optional cycle time. Append a linear target with `move_linear(target, duration)`, then call `run()?.export_csv(path)`.

External geometry implements `Path::axis_space` and `Path::sample`. It must write all finite coordinates in axis order for a given progress with exact endpoints. Use `validate_path_sample` for progress and dimension validation. Pass the owned path to `TimedMovement::new`. To append it, the start must match the simulation's last absolute position. See [motion.md](motion.md) for details.

From the workspace root, run any of the executable examples:

```bash
cargo run -p boundless-sdk --example linear_2d
cargo run -p boundless-sdk --example linear_3d
cargo run -p boundless-sdk --example sequential_movements
cargo run -p boundless-sdk --example multidimensional_axes
cargo run -p boundless-sdk --example custom_path
```

The examples create distinct `output/<example>.csv` and `output/<example>.meta.json` pairs. Move any existing pair before rerunning an example. The example `custom_path` defines geometry outside the kernel and exercises the same temporal interpolator and virtual scheduler as `LinearPath`.
