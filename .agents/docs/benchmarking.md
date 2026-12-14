# Benchmarking and historical performance

## Purpose

`boundless-benchmark` is a standalone development tool for measuring, recording,
comparing, and reproducing the performance of the Boundless motion kernel across
Git revisions. It is not a production dependency, it does not change motion
semantics, and it does not establish hard real-time guarantees.

The architecture follows the checkpoint-based benchmarking model used by the
Eck project:

- declarative version-controlled benchmark definitions;
- named historical Git checkpoints with human annotations;
- automatic inclusion of committed HEAD;
- detached temporary Git worktrees for historical revisions;
- release builds outside the measured section;
- build reuse between benchmark definitions;
- ordered checkpoint tables with percentage deltas;
- explicit unsupported and failed historical revisions;
- automatic temporary-resource cleanup.

Boundless differs from Eck because the measured subject is a Rust library rather
than an interpreted language. Historical compatibility is therefore explicit:
a revision is measurable only when it contains a compatible benchmark worker
and the requested workload. Missing production functionality is reported as
`UNSUPPORTED`; it is never replaced with a different mathematical workload.

Eck performs several untimed process launches before its measured launches.
Boundless does not repeat complete worker measurements merely to warm the
process: process startup is outside the timed operation by construction, and the
worker performs the configured operation-level warm-up before every measured
repetition. Expensive one-shot programs and simulation workloads use independent
fixtures per repetition.

## Crate boundary

The benchmark crate depends on `boundless-sdk`, `boundless-standard`, for
explicit simulation workloads `boundless-sim`, and for mechanical kinematics
workloads `boundless-kinematics`. Production crates never depend on
`boundless-benchmark`.

The executable has two responsibilities:

1. the historical orchestrator, which resolves Git checkpoints, prepares
   worktrees, builds workers, launches them, persists results, and compares
   runs;
2. the measurement worker, a hidden `worker` command that constructs fixtures
   and performs fine-grained timing inside its own process.

Process startup, worktree creation, compilation, JSON parsing, and report
formatting are never included in interpolation latency.

The workload catalog includes mathematics, axes, geometry, profiles, planning,
execution, validation, simulation, and mechanical kinematics. Kinematics
workloads cover reference model compilation, forward evaluation, relative frame
transforms, numerical Jacobians, complete inverse solving, continuous
trajectories, and 6/12/32-joint serial chains. The mathematical catalog includes
dense least-squares solves for normal-equations Cholesky, Householder QR and
SVD. Forward kinematics uses the allocation measurement mode to verify that
compiled evaluation does not allocate. Isolated mathematical solves also report
zero allocations after workspace preparation. Compile and convenience inverse
workloads may allocate during first use or when retained storage grows; the
steady-state convenience fixture reuses the same workspace and output, so its
later measured operations need no allocation. Those boundaries are reported
separately and are not attributed to the mathematical solver. The prepared
inverse and prepared trajectory workloads report zero allocations per measured
operation after explicit fixture preparation.

## Contour workloads

Contour workloads are implemented in
[`crates/boundless-benchmark/src/workloads/contour.rs`](../../crates/boundless-benchmark/src/workloads/contour.rs).
They separate geometry work from execution: `contour.geometry` measures exact
path planning, circular construction, blend validation, nonlinear constraint
projection, or sampling into a reusable output buffer. Fixture creation is
outside each timed operation; the selected operation itself includes all work
shown by that branch. `contour.planning` rebuilds a blended geometric plan and
then performs constrained motion planning with the trapezoidal generator and
forward/backward look-ahead. Its fixture (blocks, limits and planner) is
prepared before timing. `execution.contour_transition` prepares complete
plans, executors and a bounded pool before timing; each operation ticks one
running executor for the first movement's duration plus one nanosecond, so the
sample includes completion of that movement and activation of the next. It does
not include path generation or motion planning. The pool is capped at 16
fixtures, and the total warm-up plus planned measured operations must fit.

Correctness verification is outside timing. Geometry validation requires all
eligible fixture corners to blend with reported deviation bounds no greater
than the configured 0.05 tolerance; exact-path planning checks segment count
and source mapping. Planning checks plan shape and attribution. Execution checks
that each consumed tick reports both completion and start events. These are
workload-specific checks, not proofs of timing or physical machine behavior.

See [path-planning.md](path-planning.md) for what the geometric bound covers
and [performance.md](performance.md) for interpretation limits.

## Solver benchmarks

`mathematics.least_squares` isolates one dense solve. Its parameters select the
mathematical implementation, matrix rows and columns, a deterministic dataset
(`well_conditioned`, `moderately_ill_conditioned`, `severely_ill_conditioned`,
`rank_deficient`, `damped`, `random`, the analytical datasets, or
`controlled_conditioning`), and optional rank tolerance, damping and
conditioning. The fixture preallocates the matrix, right-hand side, output and
workspace outside timing. Accuracy observations report the residual, solution
error against the dataset's independent reference, backward error, reference
residual, numerical rank, applied threshold, retained condition estimate and
solver iterations where available.

The catalog also contains analytical datasets (`analytical_consistent`,
`analytical_inconsistent`, `analytical_minimum_norm` and
`controlled_conditioning`). Their matrices are constructed from known
orthogonal singular vectors and chosen singular values. Consistent systems use
`b = U*S*z`, inconsistent systems add a deterministic vector orthogonal to the
column space, and minimum-norm systems drop one singular direction while keeping
the reference solution in the retained row space. The expected solution and
residual therefore do not depend on the measured SVD. The earlier comparative
SVD reference remains for datasets without an analytical construction.

Important numerical observations are recorded as typed `WorkloadDetails`
fields: absolute and relative solution error, residual and relative residual,
normalized backward and optimality residuals, estimated and expected rank,
condition estimate and expected range, and iteration or sweep count. Human
readable notes remain for context; automated comparison does not require
parsing them. Trajectory observations also expose maximum and expected
configuration-continuity steps as typed fields.

Unsupported solver and shape combinations are asserted by workload and solver
tests. Timed definitions use shapes and rank policies that the selected solver
actually supports, so a documented unsupported shape is never presented as an
unexplained timed correctness failure.

`mathematics.least_squares_setup` measures solver construction, workspace
construction and repeated workspace reuse without a solve. At the 12 by 6 SVD
shape it measured one allocation for solver construction, one for workspace
construction and zero for workspace reuse.

`kinematics.inverse` measures the complete inverse operation. Parameters select
`bed_slinger`, `cartesian_xyzc_head`, `cartesian_xyzc_table`,
`synthetic_serial_6` or `synthetic_redundant`, the mathematical solver, the seed
strategy (`neutral`, `near` or `distant`) and an optional rank tolerance. The
fixture includes forward kinematics, residual and Jacobian evaluation, the
augmented mathematical solve, configuration integration, joint-limit checks,
backtracking and convergence checks.

`kinematics.trajectory` measures sequential targets along a path. Each target
uses the previous successful solution as its seed. Parameters select the model,
solver, path (`straight`, `circle` or `coordinated`) and target count. The
fixture solves the first target outside timing, then measures the remaining
targets. Trajectory definitions must set `warmup_operations = 0` because the
fixture is a finite sequence. Details report solved and failed counts, total and
mean iterations, maximum residual, maximum configuration-continuity step and
the expected reference step. The trajectory benchmark is an independent
computational simulation; it does not use `MotionExecutor`.

The trajectory fixture now uses the prepared solver lifecycle. The problem,
workspace, output, target handles and seed storage are prepared before timing;
each operation replaces a compatible task handle, copies the warm-start seed,
and calls `solve_into`. Allocation mode reports zero allocations per operation
for the tested reference-model trajectories and all three mathematical solvers.
Verification requires every declared target to execute; a truncated sequence or
any failed target fails the workload instead of reporting a successful partial
trajectory.

`kinematics.prepared_inverse` isolates the prepared path directly. Parameters
select a model, mathematical solver, trajectory-shaped target sequence and
target count. Preparation constructs the compiled model, target handles,
workspace and output; the measured operation performs dynamic validation,
forward kinematics, residual and Jacobian evaluation, the augmented solve,
integration, limits, backtracking, convergence and output publication with a
compatible target and seed update. Initial allocation is excluded. Latency and
allocation mode are reported separately.

`kinematics.prepared_inverse_setup` isolates the other half of the lifecycle:
one preparation path per operation, without a solve. Its `operation` parameter
selects `workspace_construction`, `workspace_prepare`, `solution_prepare` or
`combined`. Allocation measurements describe setup cost and are not combined
with prepared solve latency.

The `kinematics.prepared_inverse` workload also accepts `operation =
"target_update"` or `"seed_update"` to measure compatible state updates alone.
The default `solve` mode measures the update and complete prepared solve
together. This keeps update cost, solve latency and setup cost distinguishable.

## Benchmark definitions

Definitions live under `testing/benchmarks/` and use the `.bldb` extension.
They are TOML documents so they remain readable and editable without learning a
custom parser.

```toml
schema = 1
title = "Three-axis trapezoidal cruise interpolation"
description = "Measures a real steady-state MotionExecutor tick."

workload_id = "execution.steady"
workload_version = 1

[parameters]
axis_count = 3
variant = "trapezoidal"
phase = "cruise"

[measurement]
warmup_operations = 1000
iterations = 10000
repetitions = 7
batch_size = 1000
logical_tick_ns = 1000000
execution_budget_ns = 250000

[[checkpoints]]
name = "profiles"
git = "0123456789abcdef..."
annotation = "independent temporal profiles"
comment = """
Introduced profiled linear movement and the canonical planner path.
"""
```

The definition supplies one registered workload, normalized parameters, and
optional measurement overrides. The workload version changes whenever the
meaning of a workload changes. Parameters are stored separately from the
identifier and are part of the comparison identity.

Precedence is: explicit command-line values, then definition measurement
overrides, then profile or configuration-file defaults. This lets expensive
definitions impose bounded sample counts while still allowing a developer to
request a different count explicitly.

Checkpoints are ordered exactly as declared. HEAD is appended automatically.
`HEAD` and `WORKTREE` are reserved names. Git references are validated and
resolved with `git rev-parse --verify --end-of-options`. Full immutable commit
identifiers are recommended, but branches, tags, and abbreviated references are
accepted and resolved once at the start of a run.

Discovery accepts files, directories, or the default `testing/benchmarks`
root. Results are deterministic, overlapping roots are deduplicated, and
duplicate workload identity plus parameters plus measurement configuration is
rejected.

## Workload registry

Each workload implements the public `BenchmarkWorkload` contract: a descriptor,
parameter specifications, fixture preparation, one measured operation, and
correctness verification. Workloads are registered explicitly; there are no
procedural macros or dynamic plugin loading.

Adding a workload requires:

1. one implementation under `src/workloads/`;
2. one registration call in that module's `register` function;
3. one or more `.bldb` definitions.

The orchestrator, storage format, statistics, and comparison engine do not need
to change.

## Historical execution

For every selected checkpoint the orchestrator:

1. resolves the reference to a complete commit identifier;
2. asks the in-memory build manager for that commit;
3. creates a detached worktree below a unique temporary directory when no
   compatible worker is cached;
4. builds `boundless-benchmark` in release mode with an isolated target
   directory;
5. validates that the expected executable exists;
6. sends one versioned JSON request and receives one structured response;
7. keeps the worktree alive for reuse by later definitions;
8. removes the worktree and container when the orchestration run ends.

The caller's checkout is never checked out, reset, stashed, or modified. Cleanup
removes only paths owned by the current run and does not globally prune
unrelated worktrees.

The build cache is scoped to one orchestration run and keyed by the full
production commit, worker contract fingerprint, toolchain, target, build
profile, and Cargo features. Successful and failed builds are cached. A missing
historical benchmark package is classified as `UNSUPPORTED`; an actual compiler
or linker failure is `ERROR`.

## Worker protocol

Workers and orchestrators exchange one versioned JSON request and response.

The request records:

- protocol version;
- workload identifier and version;
- normalized typed parameters;
- concrete workload settings;
- requested measurement modes.

The response records:

- the same protocol version;
- worker crate, registry, and measurement-implementation versions;
- the build-time production revision;
- timer calibration;
- one structured measurement or one structured failure.

The orchestrator rejects incompatible protocol or contract versions and verifies
that the worker reports the commit it was asked to build. This prevents an old or
unrelated executable from being presented as another revision.

## HEAD versus WORKTREE

`--head-only` measures the committed HEAD in a detached worktree.

`--worktree` measures the current executable, including uncommitted changes.
Provenance records the base commit, a source fingerprint, the build profile, and
the dirty state. A working-tree result is never presented as a clean measurement
of HEAD and is not a trusted historical baseline.

`--ref <git-ref>` benchmarks an arbitrary resolved revision. `--checkpoint
<name>` selects declared checkpoint names.

## Measurement methodology

Profiles provide operation-level and repetition-level settings:

| Setting | Smoke | Standard | Extended |
| --- | ---: | ---: | ---: |
| Warm-up operations | 100 | 1,000 | 10,000 |
| Measured operations per repetition | 1,000 | 10,000 | 100,000 |
| Repetitions | 1 | 7 | 7 |

The implemented defaults are 1, 7, and 7 measured repetitions respectively.
Expensive definitions may declare bounded overrides. One-shot end-to-end and
simulation fixtures expose an operation limit so a larger command-line iteration
count uses independent repetitions instead of invalidating the fixture.

Latency uses `std::time::Instant` and `std::hint::black_box`. Samples are stored
as integer nanoseconds and preallocated before measurement. Percentiles use the
nearest-rank definition: rank `ceil(p / 100 * n)`, clamped to `[1, n]`.
P90 requires 10 samples, P95 requires 20, P99 requires 100, and P99.9 requires
1,000; otherwise the metric is unavailable (`null`). No outliers are removed.
The maximum observation is not a proven worst-case execution time.

Throughput is measured in batches to reduce clock-call overhead. It reports
operations, wall duration, operations per second, average wall time per
operation, and, for executor workloads, simulated logical motion time and its
ratio to wall time. Throughput and tail latency are distinct observations.

Timer calibration reports clock overhead, observable resolution, and
`black_box` overhead as metadata. Latency samples are never adjusted by
subtracting calibration values.

## Allocation instrumentation

A thread-local counting allocator wraps the standard allocator. Instrumentation
is disabled during latency and throughput runs and enabled only around
allocation-measurement operations. The allocator records successful
`alloc`, `alloc_zeroed`, `realloc`, and `dealloc` calls without logging or
allocating from callbacks. A failed allocation is not counted.

`realloc` is one allocation request and one old-block deallocation; the new
requested size is added to reallocated bytes and the old layout size to
deallocated bytes. Counters describe allocator requests, not resident memory,
fragmentation, or total process memory. Allocation mode includes destruction
that occurs inside the measured operation, including executor steps and
snapshots.

## Logical time and execution budget

The logical tick supplied to `MotionExecutor::tick()` is simulated motion time.
The worker never sleeps for it. Wall-clock time is the measured computation
cost. The execution budget is an independently configurable kernel allowance,
which may be smaller than the logical cycle.

Budget reporting includes median, P95, P99, and P99.9 utilization, maximum
observed utilization, remaining budget, overrun count, and overrun ratio. An
overrun means the measured operation exceeded the configured allowance. It does
not prove that a physical CNC deadline was missed; fieldbus, feedback,
diagnostics, and scheduling are outside this measurement.

## Result schema

Results use one canonical JSON schema with a version. A run records:

- run identifier and UTC creation time;
- orchestrator revision and environment metadata;
- global configuration;
- timer calibration;
- one definition result per `.bldb` file;
- ordered checkpoint rows with name, reference, resolved commit, annotations,
  status, build provenance, measurement, and error.

A measurement distinguishes latency, throughput, allocations, budget summaries,
and per-repetition records. Unsupported checkpoints and failed workloads are
explicit. Typed parsing rejects unsupported schemas, duplicate identities,
invalid statistics, inconsistent counts, nonfinite values, and malformed
checkpoint/provenance combinations.

## Environment metadata

Each run records the orchestrator revision including commit, object format,
branch and dirty state; the worker build provenance; operating system and
version; kernel; architecture; CPU model and vendor when available; logical
processor count; physical core count when available; memory; Rust compiler
version and host; compilation target; emitted target features; build profile;
optimization description; Cargo features; compiler flags; CPU governor; and
the result schema version. Unavailable values remain `None`. The fields are
platform-optional and do not assume macOS or Linux. They describe measurement
comparability and never convert a result from one CPU into an estimate for
another.

Environment comparison checks hardware identity (operating system, kernel,
architecture, CPU model and vendor, processor counts), build configuration
(compiler version, host and target, target features, build profile,
optimization, Cargo features, compiler flags) and runtime observations (CPU
governor and affinity). `Environment::compatibility_with` returns a structured
report with reasons such as `DifferentCpuModel`, `DifferentCompiler`,
`DifferentBuildProfile`, `DifferentTargetFeatures`, `DifferentKernel` or
`IncompleteMetadata`; `is_compatible_with` remains the boolean convenience view.
Fields present on only one side are reported as incomplete rather than equal.
Two records that both omit the same legacy field remain comparable when every
observed field agrees. Run comparisons expose the reason list and still treat
explicit cross-environment comparisons as descriptive and non-blocking.

## History and baselines

Runs are stored under:

```
.benchmarks/
├── runs/<environment-id>/<run-id>.json
└── baselines/<environment-id>/<profile>.json
```

Existing results are never silently overwritten. Identifiers are validated as
single path components; traversal attempts are rejected. Writes are staged and
published without replacing an existing file. Baseline documents reference an
exact stored run, not a moving branch. Dirty or unknown revisions produce an
untrusted baseline and a visible warning.

## Comparison and policy

Checkpoint history compares each measured row with the preceding comparable row
and identifies the first comparable row as the historical reference. Run
comparison matches workload identifier, version, normalized parameters,
measurement configuration, and environment.

Metrics distinguish lower-is-better and higher-is-better directions. Zero-valued
baselines are handled explicitly: a new allocation is reported as an absolute
increase with no percentage, never as infinity. Statuses include improved,
unchanged, regressed, new, missing, incompatible, unsupported, insufficient, and
failed.

Cross-environment comparisons require an explicit flag and remain descriptive.
They never produce a blocking strict-policy decision.

Default thresholds:

| Metric | Relative | Absolute |
| --- | ---: | ---: |
| Median latency | 10% | 50 ns |
| P95 latency | 15% | 100 ns |
| P99 latency | 20% | 200 ns |
| Throughput decrease | 10% | configurable |
| Allocations per operation | 0% | 0 |

Timing regressions require both the relative and absolute tolerances unless a
zero baseline requires an absolute decision. `warn` reports performance changes
without failing; `strict` returns exit status 4 for a blocking regression.
Correctness failures fail in both modes. Shared CI runners default to warning
mode. Threshold comparisons are not presented as statistical significance.

## Command line

```bash
cargo run --release -p boundless-benchmark -- list
cargo run --release -p boundless-benchmark -- list --category execution
cargo run --release -p boundless-benchmark -- run testing/benchmarks/execution/steady_constant_3.bldb
cargo run --release -p boundless-benchmark -- run --checkpoints
cargo run --release -p boundless-benchmark -- run --head-only
cargo run --release -p boundless-benchmark -- run --worktree
cargo run --release -p boundless-benchmark -- run --ref <git-ref>
cargo run --release -p boundless-benchmark -- compare --base <ref> --head <ref>
cargo run --release -p boundless-benchmark -- check --base <ref> --head <ref> --policy strict
cargo run --release -p boundless-benchmark -- compare-results --baseline <run> --candidate <run>
cargo run --release -p boundless-benchmark -- run --against-baseline
cargo run --release -p boundless-benchmark -- history
cargo run --release -p boundless-benchmark -- baseline set --run <run-id>
cargo run --release -p boundless-benchmark -- show <run-id>
```

Exit statuses are 0 for success, 2 for invalid arguments or configuration, 3 for
benchmark execution or correctness failure, and 4 for a blocking strict-policy
regression.

## Continuous integration

The ordinary verification workflow compiles the benchmark crate and executes a
smoke run without persisting results. The separate manual benchmark workflow
accepts a profile, filter, mode, policy, and optional base/head references. It
builds both revisions on the same runner, executes them, uploads JSON and
Markdown artifacts, and publishes a job summary. It does not modify or commit
repository files.

GitHub artifact retention follows the repository or account setting (the default
is 90 days). A baseline artifact therefore cannot be assumed to remain
available indefinitely; select a baseline deliberately or rerun the historical
comparison to reproduce the measurements.

## Adding a checkpoint

1. Commit the production or benchmark change.
2. Resolve the full commit with `git rev-parse HEAD`.
3. Add an ordered `[[checkpoints]]` entry with a stable name, full reference,
   short annotation, and optional explanation.
4. Verify the revision is compatible by running that checkpoint alone.
5. Keep the checkpoint only when the workload semantics and measurement
   boundaries are equivalent.

Do not invent commit identifiers or compare incompatible workloads as
equivalent.

## Benchmarking a change before and after a refactor

1. Add a definition for the affected primitive or profile, or extend an existing
   definition with a new parameter set.
2. Record a checkpoint before the refactor and commit the definition.
3. Perform and commit the refactor.
4. Run `boundless-benchmark run <definition>`. The ordered table shows the
   before row, the after row, and percentage changes. Use `--profile extended`
   for tail analysis.
5. For uncommitted work, run `--worktree`. Treat the result as development
   evidence, not as a trusted baseline.

## Measurement limitations

- A fast benchmark does not prove hard real-time suitability.
- Maximum observed latency is not a certified worst-case execution time.
- Operating-system preemption and scheduler jitter affect results.
- CPU frequency scaling and thermal throttling affect results.
- Shared CI runners introduce environmental noise.
- Timing and allocation instrumentation have their own cost.
- Benchmarks characterize only the workloads actually executed.
- Third-party primitives, profiles, and validators may behave differently.
- A logical interpolation cycle is not a physical scheduling guarantee.

Do not describe Boundless as hard real-time certified or production-ready on the
basis of these measurements.

## Current historical state

Production revisions before the benchmark infrastructure was introduced do not
contain `crates/boundless-benchmark`. They are reported as `UNSUPPORTED` rather
than measured with a substitute workload. The first revision containing a
compatible worker and a later committed checkpoint are measurable in detached
worktrees, and HEAD is appended automatically.

The controlled integration test under
`crates/boundless-benchmark/tests/historical.rs` creates two commits, builds
both workers, reuses the cached build, caches a failed build, verifies cleanup,
and confirms that the caller's checkout is unchanged.

## Motion sequence workloads

The 1,000-segment forward/backward definitions at 32 and 64 axes exercise
the cost of per-axis junction validation. Use the regular measurement profile
for timing comparisons. The [affine join investigation](../../STREAMING_LOOK_AHEAD_REPORT.md#affine-join-follow-up)
also measures planning without plan destruction on the original offline fixture.

The version-one definitions under `testing/benchmarks/motion_sequence`
measure the single constrained planner, exact-stop and forward/backward
batches, isolated nonzero profile construction, and steady and transition
ticks on preactivated planned queues. Each batch operation includes creating
and dropping the plan. Divide segment count by seconds per operation for
throughput. Allocation bytes measure cumulative allocated storage per
operation, not peak resident memory. Execution fixtures are built before
timing. Run the current checkout without saving history with

```bash
cargo run --release -p boundless-benchmark -- run testing/benchmarks/motion_sequence --profile smoke --worktree --no-save
```

Use the same worker, parameters and machine for comparisons. Single smoke
runs show scaling and exercise correctness checks. They do not establish
tail latency or hard real-time guarantees.

## Consolidation workloads

Use schema 1 definitions with workload version 1. Run a directory of local
definitions with `cargo run --release -p boundless-benchmark -- run DIR --worktree --no-save --json`.
Rebuild at each revision so the worker and checkout agree. Check each JSON
checkpoint and measurement status before comparing results.

| Workload ID | Representative parameters | Measured operation |
| --- | --- | --- |
| planning.affine_construction | axis_count = 5 | Build an affine path from prepared endpoints |
| planning.affine_projection | axis_count = 5 | Project axis limits |
| consolidation.junction_preparation | axis_count = 3, segment_count = 100, mode = "stop" or "continuous" | Prepare through cap calculation, then validate the expected empty strategy result |
| planning.lookahead_only | axis_count = 5, segment_count = 100 | Forward/backward propagation on prepared inputs |
| planning.sequence_diagnostics | axis_count = 3, segment_count = 100, diagnostics = true or false | Build and drop a plan with optional reports |
| execution.queue_insertion | count = 100 | Enqueue a prepared group on a fresh executor |
| execution.sample_diagnostics | axis_count = 6 | Evaluate position, velocity and acceleration |
| execution.group_boundary | none | A 2 ns tick completes one active group and starts the next |
| execution.multi_transition_tick | none | A 10 ns tick completes six primitives |

The paired junction cases include shared front-end work and sentinel handling.
Compare them on the same straight chain. The difference includes branching
and cap handling as well as tangent evaluation. No profile is generated.
The consolidation suite’s owned tick fixtures consume an initial 1 ns before timing and retain steps
for subsequent event verification. These tiny logical budgets isolate
transitions and do not simulate a target controller cycle. Limit prepared
pools to 4,096 operations and queue fixtures to 65,536 primitives in total.
Use batch size 1 for latency and separate allocation measurements.

## Prepared execution workloads

The generator at testing/benchmarks/generate_prepared_execution.py writes the
release matrix into an empty scratch directory. It covers owned and prepared
sampling and one-cycle execution on 1, 3, 6 and 12 axes, optional velocity
observation, validators, a custom primitive, S-curve phases, linear and
circular boundaries, activation, completion, protected groups, multiple
transitions, final completion, standard validation failure, allocating custom
fault reporting, all prepared capacity outcomes, and deferred reclamation.
Modes and timing are separate. The default fixture settings use 128 warmups,
2,048 observations, seven repetitions and batch size 128. Executor fixtures
are capped at 4,096 warmups plus measured calls per repetition.

    definitions=$(mktemp -d)
    python3 testing/benchmarks/generate_prepared_execution.py "$definitions"
    cargo build --release --locked -p boundless-benchmark
    target/release/boundless-benchmark run "$definitions" \
        --worktree --no-save --mode allocations --json

Repeat with latency and throughput. Preparation and queue construction occur
outside each measured operation. Prepared retirement is measured as its own
drain, never folded into the completing tick. Generated definitions and JSON
results remain scratch artifacts. See [EXECUTION_REPORT.md](../../EXECUTION_REPORT.md) for baseline measurements, scopes and remaining
limitations.

## Jerk-limited workloads

The source definitions under `testing/benchmarks/s_curve` use five
version-one workloads. They accept `law = "s_curve"` or `"trapezoidal"`.
Only the S-curve fixtures configure finite jerk.

- `profiles.standard_law_generation` covers full, reduced, short, nonzero
  and quantized cases. Generation includes dropping the boxed profile.
- `planning.standard_law_reachability` measures either direction at an
  interior speed or the propagation cap. The slow, nominal and fast cases
  scale derivatives by successive powers of 0.01, 1 or 100.
- `profiles.standard_law_sampling` measures one public sample and component
  extraction, or two samples straddling a phase boundary.
- `planning.standard_law_sequence` measures planning and destruction of a
  connected affine batch. Vary `segment_count` from 10 through 100,000
  and `axis_count` from 1 to 12 for scaling comparisons. The checked-in
  examples use 100 blocks and three axes. Use one iteration and batch size
  one for large plans. Reusable blocks and machine limits are prepared first.
- `execution.standard_law_sequence` preplans and enqueues groups before
  timing an ordinary tick or a moving junction crossing.

Use separate runs for timing and allocation measurements.

```bash
cargo run --release -p boundless-benchmark -- run testing/benchmarks/s_curve --profile smoke --worktree --no-save --json
cargo run --release -p boundless-benchmark -- run testing/benchmarks/s_curve --profile smoke --worktree --no-save --mode allocations --json
```

A single planning observation cannot establish tail latency. At timer
resolution use batched throughput to interpret very short operations.

## Executor locality experiments

Use a fresh scratch directory for each run. The optional axis sweep retains
the version-one public cycle workload, independent executor per operation,
all-moving affine path, 1 ms tick and 250 µs comparison budget. It emits
55 definitions for 1, 2, 3, 4, 6, 8, 12, 16, 24, 32 and 64 axes. Each
dimension has both interfaces with and without limits and a prepared
unvalidated case with velocity suppressed. The default 79 definitions
remain unchanged.

```sh
scratch=$(mktemp -d)
python3 testing/benchmarks/generate_prepared_execution.py --axis-sweep "$scratch/sweep"
cargo build --release --locked -p boundless-benchmark
for mode in latency throughput allocations
do
    target/release/boundless-benchmark run "$scratch/sweep" --worktree \
        --no-save --mode "$mode" --json > "$scratch/$mode.json" || exit 1
done
```

Generate definitions once and use the same files from each matching
revision's checkout. Run each binary from its own source root. The worker
records the build revision. For order controls, pass one definition path
per invocation and alternate the interfaces on successive passes.

## Streaming

`testing/benchmarks/streaming/publication.bldb` measures a bounded
selection and publication through the historical worker. Use the
[standalone matrix](../../crates/boundless-benchmark/examples/streaming_compare/README.md)
for offline, recomputed, incremental, certified and adaptive comparisons.
Timing and heap runs are separate. See the [report](../../STREAMING_LOOK_AHEAD_REPORT.md)
for inputs, measurement boundaries and limitations.
