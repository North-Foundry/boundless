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
- **Simulation** covers the global grid, off-grid and coincident endpoints, several boundaries within one interval, short movements, continuity, timestamp overflow, repeatability, resource bounds, and invalid cycles and durations. Two seconds at a 1 ms cycle yields exactly 2,001 samples including both endpoints.
- **Behavioral execution** covers validation of the initial position and every invocation, FIFO activation, borrowed primitive and validator lifetimes, exact time accounting, and rollback when validation or finalization fails. Cover zero-budget work, exact-budget boundary deferral, the 1,024 zero-time completion yield, pause/resume/reset, retained faults and steps, abort contexts, and monotonically increasing identifiers across reset.
- **Cursors** cover signed forward and reverse advancement, zero-velocity holds, unit mismatches, exact integer-nanosecond boundary rounding, leftover time, and all ordered trajectory corners crossed by a tick.
- **Generic execution observation** covers positive cycle validation, the nonzero tick limit, unused cycle-time carryover, successful and partial error observations, and typed access to the partial executor step.
- **Diagnostics and validation** cover extension-defined source and code strings, preserved error causes, structured axis-limit violations, fault context, automatic validation before commit, and unchanged committed positions after rejection.
- **Trace and CLI** cover dynamic CSV headers, axis order, timestamps, round-trip precision, optional velocity fields, programming metadata, output-path failures, overwrite policy, both timing modes, invalid flags and negative coordinates.
- **SDK** covers consumer construction of math types and axis spaces, custom paths, interpolation, execution contracts, and external geometry.
- **Standard** covers first-party primitives, metrics, validation, and extension-compatible execution.
- **Simulation** covers repeatable traces, exact boundaries, export, and bounded external primitive observation.
- **Benchmarking** covers definition parsing, recursive discovery, duplicate identities, checkpoint ordering, automatic HEAD, Git reference validation, allocation instrumentation, statistics, result round-trips, storage safety, baseline selection, comparison thresholds, zero-valued baselines, warning versus strict policy, historical worktree builds, build reuse, failed-build caching, and cleanup. A controlled repository test creates two commits, builds both workers, and verifies that the caller's checkout is unchanged.
- **Mechanical kinematics** covers fixed-size vector, matrix, quaternion and transform reference cases; invalid rotations; serial, branched, cyclic and disconnected graphs; deterministic traversal; identity ownership; subgraph remapping; every generic joint; zero-dimensional fixed configurations; transactional runtime failure; moving-frame relative transforms; direct and affine transmissions; built-in constraints; position, orientation, pose, relative, joint-coordinate and composite tasks; analytical and numerical Jacobians; one-sided limit derivatives; damped least-squares convergence and failure statuses; redundant, underactuated and passive coordinates; spherical and floating dimension splits; external joint, task, constraint, transmission and solver implementations; the synthetic six-revolute chain; and the bed-slinger, C-head and C-table acceptance cases.
- **Least-squares solvers** cover identity, square, consistent and inconsistent overdetermined, damped, zero, single-row, single-column, wide, rank-deficient and ill-conditioned systems; minimum-norm solutions; normal-equation optimality; dimension and non-finite rejection; tolerance and configuration validation; insufficient workspace and output preservation on failure; workspace reuse; rank thresholds; deterministic QR pivoting; bounded SVD sweeps; and an external solver implementation through the public trait.
- **Numerical regressions** cover late QR and Cholesky residual overflow with sentinel output, the `1e308` single-column SVD case, wide extreme-scale reconstruction, zero-matrix residual overflow, scale-invariant rank decisions, mixed magnitudes, repeated and nearly dependent directions, explicit failure when normalization loses a required column, and analytical benchmark references.
- **Prepared execution** uses a counting allocator to verify zero allocations, allocations bytes and deallocations for the three reference models and a synthetic serial chain after preparation, including compatible seed and task-handle updates. Separate tests verify explicit prepared-shape mismatches, stale-success invalidation, external solver diagnostics and non-converged or non-finite mathematical results.
- **Interchangeable kinematic solvers** run the bed-slinger, `CartesianXYZCHead`, `CartesianXYZCTable`, synthetic six-revolute and redundant mechanisms with normal equations, Householder QR and SVD; verify convergence, residuals, joint limits, workspace reuse, boxed dynamic selection and external-solver error propagation; and require no kinematic code change when the mathematical implementation is replaced.

Keep tests independent of external services, physical hardware and wall-clock delays. Use explicit elapsed time and deterministic virtual execution.

Exercise the [contour scenarios](path-planning.md) with
`cargo test -p boundless-standard --test contour` and
`cargo run -p boundless-sim --example contour_comparison`. Compare the
analytical radius and derivative bounds as well as sampled motion.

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
cargo run --release -p boundless-benchmark -- run --profile smoke --worktree --no-save
```

Historical runs build each required commit in a detached worktree. They may be
slow because every uncached revision is compiled in release mode. Do not replace
historical execution with fabricated or copied measurements.

## End-to-end checks

Include an automated end-to-end test that declares X/Y/Z axes, executes a movement, exports a trace, then verifies final coordinates and duration. Before acceptance, also run and inspect the generated CSV and metadata for:

```bash
cargo run -p boundless-cli -- simulate linear --axes X,Y,Z --from 0,0,0 --to 10,20,30 --duration-ms 2000 --cycle-us 1000 --output output/linear.csv
```

Verify the initial sample at `0 ns` is `X0 Y0 Z0` and the final sample at `2000000000 ns` is `X10 Y20 Z30`. The trace must contain exactly `2001` samples. Run and inspect the feed, mixed timing, rotary, sequential movement, custom path and multidimensional axis examples. Verify zero interior velocity during the stationary segment, angular rotary units, and empty velocity fields on the custom path. Confirm the custom path uses the SDK geometry contract and production interpolator, and verify arbitrary-axis interpolation with the multidimensional example.
