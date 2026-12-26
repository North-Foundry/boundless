# Benchmarking and historical performance

`boundless-benchmark` is the centralized, Git-aware engineering system for
measuring, reporting, comparing, and replaying Boundless performance. Production
crates never depend on it. It is a development tool and does not introduce
metering or telemetry into production or real-time CNC execution.

The architecture follows the checkpoint model used by ECK, adapted for Rust:

- centralized reusable measurement, statistics, comparison, reporting and
  orchestration infrastructure in `boundless-benchmark`;
- decentralized benchmark implementations and histories inside each benchmarked
  crate;
- declarative `.blb` (Boundless Benchmark) definitions beside each Rust
  benchmark;
- Git as the source of truth for subject revisions;
- detached temporary worktrees for historical source checkouts;
- historical execution compiles a selected benchmark implementation and the
  shared measurement toolkit against each selected historical revision of the
  subject crate; normal runs use the current checkout, while true replay
  restores the benchmark implementation and toolkit commits recorded in the
  original report;
- explicit compatibility/reporting when historical APIs no longer compile;
- one structured `BenchmarkReport` model from which both Markdown and JSON are
  generated.

The agent decides **what** to measure. The toolkit guarantees **how** it is
measured. Agents must not create local timing/allocation frameworks, manual Git
checkout scripts, hand-calculated percentage tables, or fabricated historical
reports.

## Repository structure

Crate-specific performance benchmarks live below `benches/performance/`:

```text
crates/<crate>/
├── Cargo.toml
├── src/
└── benches/
    └── performance/
        └── <benchmark>/
            ├── <benchmark>.rs
            ├── <benchmark>.blb
            └── logs/
                └── YYYY-MM-DDTHH-MM-SSZ.md|json
```

The directory, Rust file, `.blb` stem, and Cargo benchmark target share the
same name. Cargo requires explicit targets for nested paths:

```toml
[package]
autobenches = false

[dev-dependencies]
boundless-benchmark = { path = "../boundless-benchmark" }

[[bench]]
name = "memory"
path = "benches/performance/memory/memory.rs"
harness = false
```

`boundless-state` has two migrated benchmarks: `memory` and `registry`.
Conflicting values from the migrated baseline are kept as separate metrics or
variants rather than silently averaged.

`boundless-benchmark` has no dependency on application crates. Benchmark
executables depend on `boundless-benchmark` from their crate's `dev-dependencies`
and on their own crate.

## `.blb` grammar

The format is intentionally line-oriented and close to ECK's `.eckb` syntax.

```text
# State allocations and memory

Measure allocation requests, retained and peak storage, and slow-observer
memory plateaus.

>>> checkpoint cached_values <full-git-object-id>
Cache serialized values and reduce lock hold time.

>>> checkpoint compact_observers <full-git-object-id>
Compact observer state and snapshot rendering.

>>> parameter leaf_count 10000
>>> setting modes allocations,memory
>>> setting iterations 1000
>>> setting repetitions 7
>>> setting timeout_ms 600000
>>> version 1
```

Implemented rules:

- The first line must be `# <title>`; the title is nonempty.
- Non-directive text after the title and before directives is the required
  multi-line description.
- `>>> checkpoint <name> <git-reference> [inline annotation]` declares a
  checkpoint. Non-directive lines after it form its description until the next
  directive. Declaration order is preserved. `HEAD` and `WORKTREE` are reserved
  names; `HEAD` is appended automatically when absent.
- `>>> parameter <name> <toml-scalar>` adds an integer, finite float, boolean or
  string parameter. Duplicates are rejected.
- `>>> setting <name> <value>` supports `warmup_operations`, `iterations`,
  `repetitions`, `max_samples`, `sampling_budget_ms`, `relative_sample_error`,
  `batch_size`, `seed`, `timeout_ms`, and comma-separated
  `modes` (`latency`, `throughput`, `allocations`, `memory`, `workload`,
  `custom`). Zero counts, negative values and duplicate modes are rejected.
- `>>> version <positive integer>` sets the benchmark definition version
  (default 1).
- Unknown `>>>` directives/settings, unsafe or whitespace Git references,
  duplicate checkpoint names, bad parameter types and malformed layouts report
  line-numbered errors.
- Crate name, benchmark name, stable identifier `<crate>:<benchmark>`, Rust
  implementation path, target name and `logs/` path are derived from the path
  `crates/<crate>/benches/performance/<benchmark>/<benchmark>.blb` instead of
  being duplicated in the file.
- Discovery recursively scans `crates/*/benches/performance/*/*.blb`, skips
  `logs/`, `target/`, `.git/`, `node_modules/`, rejects symlinks, sorts paths,
  and rejects duplicate identities.

Checkpoints must reference real committed revisions. Do not add a checkpoint
for an uncommitted change and do not invent hashes. A clean run appends the
current committed `HEAD`, resolving every reference to a full immutable Git
object identifier for results.

## Shared toolkit primitives

Reusable primitives are public modules of `boundless-benchmark`:

- `measurement::allocations`: `CountingAllocator`, thread-local counters,
  `AllocationTracker`, baseline/peak snapshots, `measure_operation`,
  `measure_operation_snapshot`, and `sample_allocations`.
- `measurement::sampling`: monotonic `Instant` timing (`measure_once_ns`,
  `sample_average_ns`, `sample_prepared_average_ns`,
  `sample_prepared_individual_ns`, `measure_batch`) with warm-up outside the
  timed interval and preallocated sample storage.
- `measurement::adaptive`: `SamplingPlan` derived from effective request
  settings, adaptive acquisition (`sample_adaptive_average_ns`,
  `sample_adaptive_prepared_ns`), adaptive evidence (`AdaptiveSamplingRecord`),
  and relative standard error measurement.
- `measurement::calibration`: timer overhead, resolution, and `black_box`
  calibration metadata.
- `metric`: `MetricDefinition`, units, `LowerIsBetter` / `HigherIsBetter` /
  `Neutral`, tolerances, comparability, sample summaries, comparisons and
  `Improved`, `Regressed`, `Unchanged`, `NotComparable`, `Unavailable`,
  `Inconclusive`, `Informational` classification.
- `report`: structured `BenchmarkReport`, Markdown rendering, deterministic
  comparison summaries and build-compatibility checks.
- `history`: per-benchmark log discovery, collision-safe writing and official
  baseline selection.
- `external`: versioned request/response protocol and `ExternalBenchmark` trait.
- `blb`: parser, validation and discovery.
- `external_runner`: Git worktree preparation, isolated build/execution,
  timeout/crash handling, caching, cleanup and report persistence.
- `replay`: true historical replay from recorded subject/implementation/toolkit
  commits, fingerprint verification, reproducibility assessment and structured
  refusal when restoration is not possible.

### Allocation semantics

The global allocator is installed only by a benchmark executable
(`#[global_allocator] static ALLOCATOR: CountingAllocator = CountingAllocator;`),
never by the library. Counters are thread-local and inactive during latency and
throughput loops. `AllocationTracker` additionally records signed live-byte
deltas and a high-water peak relative to a baseline; `mark_baseline` preserves
already-live allocations while restarting peak growth from that baseline.

- Successful `alloc`, `alloc_zeroed` and `realloc` increment `allocation_count`;
  `alloc_zeroed` also increments `zero_initialized_count`.
- Successful `realloc` increments `reallocation_count`, adds the full requested
  `new_size` to `reallocated_bytes`, records one old-block deallocation, and
  adjusts live bytes by `new_size - old_size`. Shrinking reallocations therefore
  release live bytes without lowering the observed peak.
- `dealloc` increments `deallocation_count` and adds its layout size to
  `deallocated_bytes`.
- Failed allocation/reallocation attempts are not counted. Counters and live
  bytes saturate rather than wrap; current bytes may become negative if a block
  allocated before tracking is released during the interval; peaks are floored
  at zero.
- Requested bytes approximate heap traffic, not RSS, allocator metadata or page
  residency.

Timing uses `std::time::Instant`. Calendar timestamps identify runs only. Timer
calibration is recorded metadata and is never subtracted from samples. High
percentiles are unavailable when the sample count is insufficient; for example
seven observations do not produce a meaningful P99.

Timing workloads use the centralized adaptive sampler from `SamplingPlan`. A
plan starts from `repetitions` (the minimum sample count), evaluates relative
standard error after each sample at or above the minimum, and stops when the
configured `relative_sample_error` target is reached, `max_samples` is reached,
or `sampling_budget_ns` elapses. The sampler acquires samples sequentially. The
recorded evidence includes the minimum, maximum, actual sample count, observed
relative standard error, budget, elapsed time and stop reason. Deterministic
allocation and memory counts are not adaptively resampled; they use fixed
single-value observations with explicit warm-up/iteration metadata.

Comparison tolerance and statistical significance are separate. Timing and
throughput changes require at least three observations and at most 10% relative
standard error on both sides; otherwise the comparison is `Inconclusive` even
if the observed difference is larger than the performance tolerance. This guard
never applies to metrics declared `deterministic` (for example type layouts,
allocation counts and memory plateaus). Metrics with high dispersion do not
claim an improvement or regression based on an extreme percentile.

Pairwise comparisons (`compare`/`check`) run two sequential passes in opposite
checkpoint order (baseline then candidate, then candidate then baseline).
Per-repetition timing observations from the two passes are merged exactly before
summary statistics are recomputed. Single-observation and deterministic metrics
cannot be merged this way and retain the first pass; the report records the
executed order, whether order balancing was applied, and any single-observation
metric that could not be merged.

Comparisons require compatible units, improvement direction, tolerance,
aggregation, reliability class, parameters, methodology, instrumentation mode,
build settings and hardware/runtime environment. Absolute and relative
tolerances must both be exceeded. Timing and throughput additionally require
sufficient sample count and relative standard error, and can require separation
beyond a combined standard-error noise guard; a difference that clears tolerance
but not the reliability or noise guard is `Inconclusive`. Deterministic
allocation/memory counts use zero tolerance. Neutral metrics never become
regressions. Baseline zero never produces an infinite percentage; the absolute
delta and lack of percentage are reported explicitly.

## Authoring a crate-owned benchmark

Implement `ExternalBenchmark` and call `run_main` from `main`:

```rust
use boundless_benchmark::external::{
    ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult, run_main,
    MEASUREMENT_METHODOLOGY_VERSION,
};
use boundless_benchmark::measurement::{SamplingPlan, sample_adaptive_average_ns};
use boundless_benchmark::metric::{
    MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricUnit,
    MetricTolerance, MetricValue,
};

struct Memory;

impl ExternalBenchmark for Memory {
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-state:memory".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![/* requested modes */],
        }
    }

    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        // Prepare fixtures, execute warm-up/sampling, verify correctness
        // outside timing, and construct MetricDefinition + MetricSummary values.
        let definition = MetricDefinition::new(
            "operation_latency",
            "Operation latency",
            MetricUnit::Nanoseconds,
            MetricDirection::LowerIsBetter,
            MetricTolerance::noisy(0.10),
            MetricComparability::new(
                "boundless-state:memory",
                1,
                1,
                MEASUREMENT_METHODOLOGY_VERSION,
                boundless_benchmark::metric::MetricMode::Latency,
                MetricAggregation::Median,
            ),
        ).expect("definition");
        let plan = SamplingPlan::from_settings(&request.settings);
        let samples = sample_adaptive_average_ns(&plan, || { /* workload */ }).expect("samples");
        let value = MetricValue::from_samples(definition, &samples.samples)
            .expect("value")
            .with_sampling(samples.record);
        ExternalResult::passed(&self.identity(), vec![value]).expect("result")
    }
}

fn main() { run_main(Memory); }
```

Keep preparation, setup, logging, serialization, and correctness verification
outside the measured region. Use `std::hint::black_box` at the boundary so the
compiler cannot remove the measured work, without adding it indiscriminately to
every inner operation. Verify the result and iteration count. Derive measurement
counts and limits from `request.settings` through `SamplingPlan` instead of
hardcoding repetitions or warm-up. Workload-specific scale factors and fixture
sizes may remain local when they are recorded in
`MetricComparability::parameters` together with the actual warm-up, iteration
and sample counts. Mark deterministic metrics with `.deterministic()` and
declare the measurement mode (`latency`, `throughput`, `allocations`, `memory`,
`workload`, `custom`). Do not mix instrumented latency with uninstrumented
latency as if equivalent. Use one process per isolated benchmark execution;
do not parallelize measurements to shorten suite runtime.

`ExternalRequest` and `ExternalResponse` are versioned JSON documents. The
runner verifies protocol, benchmark identity/version, implementation version,
methodology version, and response consistency. A benchmark executable can also
be invoked directly (`cargo bench -p <crate> --bench <name>`) for a local smoke
check, but official reports and logs must come from the runner.

## Online motion

The [core benchmark](../../crates/boundless-core/benches/performance/online_motion/online_motion.blb)
uses the runner's isolated harness. The runner supplies both crates, keeping
the core manifest free of benchmark dependencies. Run the current sources with

```bash
cargo run --release --locked -p boundless-benchmark -- run --crate boundless-core --benchmark online_motion --worktree
```

For the six single-axis cases the default plan measures one public tick per timing observation. It takes
2,048 to 4,096 observations per scenario subject to the time budget. The
JSON summaries include the mean, median, P95, P99 and observed maximum.
Timer resolution and preemption can dominate individual readings.
The maximum is not a proven execution bound. A separate fixed pass counts
allocations, reallocations and deallocations over 20,000 calls per scenario.
Snapshots keep the starting conditions fixed across repetitions. The rapid
retargeting case cycles through consecutive states of an eight-request trace.
Five cases use 1 ms, and one 2 s call traverses all five phases.
The seventh case measures a complete forward and reverse traversal on a
three-axis line with 10 ms ticks. It checks endpoint rest and excludes
construction. Its fixed allocation pass checks 20,000 round trips for
zero allocations, reallocations and deallocations.
Dirty runs return exit 5 and produce excluded `.invalid` reports.
Use `--head-only` on a clean committed version for an official checkpoint.

## Reactive path tick latency

Run `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-cnc --benchmark reactive_path --worktree`.
A dirty checkout yields excluded `.invalid` reports and exit 5. The
[reactive path workload](../../crates/boundless-cnc/benches/performance/reactive_path/reactive_path.blb)
measures individually prepared 1 ms ticks during cruise and at the tick
that switches to endpoint braking. Construction, priming and feedback
exchange are excluded. The adaptive latency report includes median, P95,
P99 and observed maximum. Timer overhead and preemption can affect it.
A separate fixed 20,000-tick allocation pass asserts zero allocations,
reallocations and deallocations. The benchmark requires one iteration per
latency observation.

The CNC preflight clones the primed line tracker for each diagnostic tick,
records search invocations and the midpoint-probe histogram, and compares
both axes against the ordinary CNC tick. See the metric parameters
`diagnostic_ticks`, `search_invocations` and `probe_histogram`. Counting is
compiled out of the timed evaluation. The 40.5 ms switch lies halfway
through the measured millisecond, so one midpoint can suffice. This case
does not measure worst-case search cost.

The additional `bisection_diagnostic` keeps the same direction and bounds
with a 0.04037 line. The switch falls 0.37 ms into the measured tick.
Preflight requires multiple probes and checks the velocity after 0.63 ms
of braking. The original 0.0405 line remains a midpoint control.

## CNC reactive polyline worker

Run `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-cnc --benchmark reactive_polyline --worktree`.
The [workload](../../crates/boundless-cnc/benches/performance/reactive_polyline/reactive_polyline.blb)
uses the real worker and an unpaced mirror bus. The same XY path runs
alone and alongside independent reactive Z. Each timing spans wake through
feedback, publication and preparation. The worker distribution pools ticks
2 through 130. Untimed preparation identifies cruise, first braking,
departure from the first corner and the first negative velocity after
the reversal request. Each phase contributes one tick per recorded trial.
The adaptive trial duration includes setup and shutdown. Allocator checks
use a separate fixed window. Maximum elapsed times include preemption and
cannot certify deadlines. Dirty measurements are diagnostic only.

## Reactive traversal sequences

Run `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-cnc --benchmark reactive_sequence --worktree`.
The benchmark varies the number of prepared paths (4, 16, 64, 256, 1024).
Each path contains ten mixed XY elements. It measures worker ticks from
the second exchange through the first settled handoff. Reactive, returning
and handoff samples include the whole corresponding worker tick. A fresh
520-tick trial includes construction and teardown in its own distribution.
The handoff confirms success and prepares the next reference. Separate
batched measurements exercise the flag write with count increment and the
timeout queue rotation with head selection. Synthetic flag writes cycle
through indices. Fixed heap passes are independent of adaptive timing.
Report observed distributions and sampling stops. Dirty snapshots are
diagnostic only and maxima cannot establish WCET.

## Periodic retraction

Run `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-cnc --benchmark periodic_retraction --head-only`
on clean committed sources. The mirrored worker uses ten mixed elements,
a 1 ms period, a 180 ms total budget, a 60 ms interval and a 20 ms dwell.
Preflight locates reactive, transition, return, feedback confirmation,
dwell and resume ticks. Timing spans wake through preparation. Pooled
worker ticks exclude setup and teardown. Adaptive sampling targets whole
trials and a separate batched timer charge and deadline test. Fixed passes
check heap activity. Use the unchanged timed and sequence scenarios for
historical comparisons with the policy disabled. The new workload has its
own baseline. These measurements do not certify WCET.

## Partial periodic retraction

Run `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-cnc --benchmark partial_retraction --head-only`
on a clean commit. The matched origin and partial workloads share the
periodic fixture, geometry, limits, demand and logical timers. The partial
case selects an interior stop on the initial straight run. Preflight finds
the trigger, reverse motion, braking, feedback confirmation, dwell and
first resumed evaluation. A separate reversal exercises the explicit
infeasible-stop fallback. Compare pooled worker exchanges separately
from total trial time, since the distances and exchange counts differ.
Prepared scalar operations isolate target calculation, installation,
rejection, braking, removal and renewed reverse motion. Fixed heap passes
cover the worker and prepared operations. Use the existing periodic, timed,
sequence and core bound workloads for Git comparisons. Timing includes
clock resolution and scheduling noise. Observed maxima are not WCET.

## Timed traversal

Run `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-cnc --benchmark timed_traversal --worktree`.
The unpaced worker uses ten mixed XY elements, a 1 ms logical period,
constant positive demand and either an 85 ms timeout or a 1000 ms budget.
Preflight locates preparation ticks for cruise, the outcome transition,
return cruise and the last reference. Each phase sample measures the
whole worker tick from wake to finish. Worker distribution and heap
checks cover tick two through reference completion. Adaptive sampling
targets the complete 520-exchange trial including setup and teardown.
Separate batched measurements exercise the integer period update.
Logical active and return durations count reference periods independently
of sampling latency and feedback settlement. Dirty worktree reports remain
diagnostic only. Observed maxima provide no WCET guarantee.

## External control and reversal

Run `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-cnc --benchmark external_control --worktree`.
The [workload](../../crates/boundless-cnc/benches/performance/external_control/external_control.blb)
separates three modes.

- Latency measures isolated image handling and scaling in batches,
  plus the worker from wake through preparation on ticks 2 to 520.
  A separate preflight identifies the sign request inside the arc,
  a braking tick and the first strictly opposite velocity. Repeat with
  independent Z. Adaptive error on whole trials includes setup and
  teardown. It does not certify individual phase distributions or WCET.
- Allocations use fixed independent passes over the same worker window
  and the isolated operations. Diagnostic traces are excluded from timing.
- Workload records deterministic reference motion with a preallocated
  untimed trace. The law records the exchange, velocity request and ideal
  drive feedback. Offline replay verifies every outgoing axis reference
  against the core and uses global scalar state for all distances.
  A second replay holds the previous demand to find the first distinct
  preparation. The corresponding transmission is one exchange later.

The twelve cases include rest, cruise, both acceleration signs, immediate
return, a protected join, an endpoint, a circular interior and different
sampling periods and limits. Linear tracking uses the smaller acceleration
and deceleration magnitude. Times start at acquisition. Exact sampled zero
has equal lower and upper times. Otherwise consecutive samples bracket
the crossing. Strict sign uses the floating-point velocity without a dead
band. Residual is the greatest sampled displacement in the old direction
through the first opposite sample. Travel sums absolute scalar increments
through that sample. These exclude unobserved between-sample extrema.
Acquisition and application share the same starting position. A missing
target time is reported by an attainment flag and checked against a
stationary return endpoint. No case defines a universal machine limit.
Dirty worktree reports remain diagnostic only.

## CNC cyclic reactive control

Run `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-cnc --benchmark cyclic_control --worktree`.
The [workload](../../crates/boundless-cnc/benches/performance/cyclic_control/cyclic_control.blb)
compares the same exchange images and signed requests on an axis, mixed
XY and mixed XY with independent Z. External commands update at the two
sign changes. Cyclic control receives only the activation and scales
channel zero every running tick. Worker distributions span wake through
preparation on ticks 2 to 520. The adaptive error criterion applies to
whole trials including setup and teardown. Measure isolated mathematical
ticks at cruise after 25 priming ticks. Isolated control statistics are
per-call averages over batches and include measurement barriers.
Allocation passes are deterministic and separate. Dirty reports are
diagnostic only. Timing distributions cannot certify WCET.

## CNC mixed geometric worker

Run `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-cnc --benchmark reactive_geometric_path --worktree`.
The [mixed workload](../../crates/boundless-cnc/benches/performance/reactive_geometric_path/reactive_geometric_path.blb)
varies the first line subdivision from 10 to 10,000 total elements with
fixed travel, limits and requests. Preflight checks both stationary arrivals
and the immediately following departures. Compare wake through preparation
for individual phases and all ticks 2 through 520 with and without a Z peer.
The adaptive target applies to entire trials including setup and teardown.
Individual tick distributions have no independent convergence guarantee.
Heap counts use one deterministic window. Dirty worktree reports remain
diagnostic and timing observations cannot certify WCET.

## CNC reactive circular worker

Run `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-cnc --benchmark reactive_circular_path --worktree`.
The [worker comparison](../../crates/boundless-cnc/benches/performance/reactive_circular_path/reactive_circular_path.blb)
uses a full turn, an axis-aligned line and two equal collinear legs.
Each travels 0.2 mm with the same circular scalar caps. The mirrored bus
runs at a logical 1 ms with Z held or independently commanded. Preflight
identifies the preparation ticks for acceleration, cruise, first braking,
endpoint arrival, hold and moving reversal. The worker distribution spans
wake through preparation for ticks 2 through 520. Separate fixed allocation
checks cover that interval. Trial durations include setup and shutdown.
A dirty worktree yields diagnostic data only. No timing certifies WCET.

## Reactive mixed geometric path

Run `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-core --benchmark reactive_geometric_path --worktree`.
The [workload](../../crates/boundless-core/benches/performance/reactive_geometric_path/reactive_geometric_path.blb)
prepares a Z line, XY arc and Z line with 0.04037 mm travel each and
identical effective scalar limits. Preflight checks both sides of each
timed tick. Distinguish arrival at rest from departure on the next tick.
The measured inversion crosses into negative velocity. Timings include
reading axis references and the active index, excluding preparation.

Selection alone uses a fixed interior reference near the end of one
collinear run of 10, 100, 1,000 or 10,000 unit lines. Individual calls
can approach timer resolution. A second distribution uses per-call
averages over 256 repeated lookups on that reference. Its percentiles
describe batch means. The independent fixed allocation check exercises
one million ticks, including both directions of every junction, different
radii, full circles, endpoint holds and rapid retargeting. Dirty worktree
observations are diagnostic and observed maxima do not certify WCET.

## Reactive circular path

Run `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-core --benchmark reactive_circular_path --worktree`.
The [workload](../../crates/boundless-core/benches/performance/reactive_circular_path/reactive_circular_path.blb)
compares a 1 mm radius, 0.04037 radian arc with an axis-aligned line of
equal length. Both trackers use identical effective scalar limits. Preflight
checks both scalar states before and after each measured operation.
With 1 ms ticks, observations include the first acceleration tick, cruise,
braking onset, the first negative velocity, braking on a zero request and
the tick reaching exact endpoint rest. Fixture construction is excluded.
Separate `Path::sample` observations isolate normalized position evaluation.
The timer's resolution limits comparisons of very short calls.

The fixed allocator batch interleaves four prepared arcs with 512-request
patterns containing full trips, stops and rapid changes. The default counts
one million ticks. Dirty reports are diagnostic and excluded from history.
Maximum observations do not certify worst-case execution time.

## Reactive polyline tick latency

Run `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-core --benchmark reactive_polyline --worktree`.
The [polyline benchmark](../../crates/boundless-core/benches/performance/reactive_polyline/reactive_polyline.blb)
measures a prepared cruise tick and the first tick leaving a stationary
corner. Fixed allocator checks also cover repeated forward and reverse
travel including braking. A dirty checkout produces excluded diagnostic
results with exit 5.

## Composite CNC execution

Run `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-cnc --benchmark composite_motion --worktree`.
Use `--head-only` for official measurements after committing a clean source
snapshot. A dirty checkout produces excluded `.invalid` reports and exit 5.

The [composite workload](../../crates/boundless-cnc/benches/performance/composite_motion/composite_motion.blb)
compares four standalone workloads and three paired phases. Streaming
publishes once after each timed interval with one cycle of validity. Process motion
reads channel zero from each simulated exchange. The external
runner calls a hidden workload entry point in the CNC crate so the generic
worker and its lifecycle remain private. Report raw elapsed worker time
from wake to the end of preparation over 240 consecutive 1 ms ticks after
300 prelude ticks. Unpaced trials use adaptive whole-run sampling including
setup and shutdown for the trial metric only. Each sampled window retains
its individual worker times. Use one iteration per trial. A fixed number
of portable-scheduler windows records wake delay, scheduled worker time
and the number of cycles finishing at or beyond the next deadline.
A separate fixed unpaced window counts allocations, reallocations and
deallocations. The JSON summaries include the mean, median, P95, P99 and
observed maximum. OS preemption may affect any wall-clock interval.

## Historical execution

The runner follows the ECK principle. Normal execution compiles the current
benchmark definition, implementation and measurement toolkit against each
selected historical **subject crate source**. True replay compiles the original
benchmark implementation and toolkit commits against the original subject
revisions. For each revision it:

1. resolves the reference to a complete Git object ID;
2. creates a detached temporary worktree below a unique runner-owned container;
3. copies the selected benchmark Rust implementation into an isolated temporary
   harness crate whose path dependency points to the subject crate inside that
   worktree and to the selected toolkit crate;
4. compiles the harness in release mode with a shared per-run target directory
   (reusing dependencies between checkpoints), stages the repository Cargo
   configuration, and records effective Cargo compiler-artifact profile data,
   observed target features, dependency/lockfile/config fingerprints, toolchain
   and command;
5. copies the executable to a runner-owned binary cache and cleans the
   worktree/harness immediately;
6. executes the benchmark process sequentially through `--request`/`--response`
   with a timeout, capturing stdout/stderr and distinguishing normal exit,
   timeout, signal crash, malformed response and benchmark correctness failure;
7. records internal benchmark timing separately from runner-observed process
   wall time;
8. cleans runner-owned resources even after errors and reports cleanup
   failures.

Pairwise comparisons run two sequential passes in opposite checkpoint order and
merge raw per-repetition observations exactly. The report records the full
execution order and whether order balancing was applied.

The caller's checkout is never checked out, reset, or stashed. Worktree removal
targets only paths created by the current run. Missing subject crates yield
`Unsupported`; Rust API compile errors yield `Incompatible`; build/toolchain/
timeout/crash failures are explicit errors. No historical source is patched to
make a benchmark compile, and no partial delta is produced for a failed or
incompatible checkpoint. Independent checkpoints continue when one fails.

## Command line

All commands use the single `boundless-benchmark` binary:

```bash
cargo run --release -p boundless-benchmark -- list
cargo run --release -p boundless-benchmark -- list --crate boundless-state --json

cargo run --release -p boundless-benchmark -- run --crate boundless-state --benchmark memory --profile smoke
cargo run --release -p boundless-benchmark -- run --crate boundless-state --all --profile smoke
cargo run --release -p boundless-benchmark -- run --crate boundless-state --benchmark registry --checkpoints
cargo run --release -p boundless-benchmark -- run --crate boundless-state --benchmark memory --head-only
cargo run --release -p boundless-benchmark -- run --crate boundless-state --benchmark memory --checkpoint compact_observers
cargo run --release -p boundless-benchmark -- run --crate boundless-state --benchmark memory --ref <git-ref>

cargo run --release -p boundless-benchmark -- compare --crate boundless-state --benchmark memory --from first --to HEAD --profile smoke
cargo run --release -p boundless-benchmark -- compare --crate boundless-state --benchmark memory --from last --to HEAD --profile smoke
cargo run --release -p boundless-benchmark -- compare --crate boundless-state --benchmark memory --from <commit-a> --to <commit-b> --profile smoke
cargo run --release -p boundless-benchmark -- check --crate boundless-state --benchmark memory --from first --to HEAD --profile smoke

cargo run --release -p boundless-benchmark -- history --crate boundless-state --benchmark memory --json
cargo run --release -p boundless-benchmark -- baseline show --crate boundless-state --benchmark memory
cargo run --release -p boundless-benchmark -- replay <report-json-or-md-path>
```

`run` options include `--crate`, `--benchmark`, `--all`, `--profile`,
`--config`, `--filter`, `--mode`, `--timeout-ms`, `--iterations`,
`--repetitions`, `--warmup`, `--batch-size`, `--max-samples`,
`--sampling-budget-ms`, `--relative-sample-error`, `--environment`, `--policy`,
`--no-save`, `--output <json>`, `--markdown <md>`, and `--json`. `--all` after
`run` runs every discovered `.blb` benchmark. Positional `.blb` paths or
directories can also be supplied. `compare --from/--to` accepts declared
checkpoint names, `first`, `last`, `HEAD`, `WORKTREE`, short/full commit
references, and branches/tags. Normal `run`/`compare`/`check` execution uses the
current benchmark implementation and toolkit; `--from`/`--to` select subject
revisions. `replay` restores the implementation and toolkit commits recorded in
the report instead.

### Exit codes

| Code | Meaning |
| ---: | --- |
| 0 | Execution completed; result valid and no blocking regression (or descriptive non-blocking comparison) |
| 2 | Invalid command line or configuration |
| 3 | Benchmark execution, build, timeout, crash, protocol or correctness failure |
| 4 | Blocking performance regression under strict policy |
| 5 | Result is invalid/incomplete (for example dirty source or failed checkpoint); report is written with `.invalid` naming |
| 6 | Incompatible comparison or replay configuration that cannot be restored |

A technical benchmark failure (code 3) is never reported as a performance
regression. Comparison incompatibility (code 6) is not a regression. Markdown
and JSON output identify the same structured status.

## Reports, logs and baselines

Every run creates one `BenchmarkReport` (schema version 2; schema 1 reports
remain readable but lack toolkit/workload provenance and cannot be truly
replayed) containing:

- benchmark identity, version, implementation version, title and description;
- source metadata (subject checkpoints, benchmark implementation commit/ref,
  dirty status and paths, definition path/fingerprint, workload fingerprint,
  implementation fingerprint and methodology version);
- toolkit provenance kept separate from the subject (toolkit package version,
  commit, dirty flag, source fingerprint, methodology version and methodology
  fingerprint);
- effective build metadata (Rust/Cargo versions, rustup toolchain, target
  triple, actual Cargo artifact profile, optimization/debug/LTO/codegen/panic
  settings, features, effective RUSTFLAGS and their source, target CPU and
  features, Cargo config/dependency/lockfile fingerprints, build command);
- execution metadata (UTC timestamps, environment identifier, OS/architecture/
  CPU model/vendor/extensions/frequency/governor/affinity/cores/memory, kernel,
  advisory system load, profile, effective request settings including adaptive
  sampling limits, parameters, modes, sequential process count, execution order
  and order-balanced flag);
- methodology metadata (timer/sampling/percentile/allocation/comparability
  policy, adaptive sampling and reliability policy, timer calibration);
- checkpoint rows with resolved full commits, status, errors/diagnostics,
  source/build/process metadata, measurements, adaptive sampling evidence and
  workload notes/details; raw per-repetition observations are retained in JSON
  for exact order-balanced merging;
- metric definitions, values/statistics, tolerances and computed comparisons
  (`versus previous`, `versus first`, `pairwise`);
- validity status and reasons, explicit errors, and replay metadata.

The Markdown report is rendered from this same structured object; it does not
recalculate comparisons. Reports visibly list improved, regressed, unchanged,
inconclusive, not-comparable, unavailable and informational counts without
collapsing distinct metrics into an arbitrary global score.

Reports are written as a pair under the benchmark's own `logs/` directory:

```text
YYYY-MM-DDTHH-MM-SSZ.md
YYYY-MM-DDTHH-MM-SSZ.json
```

A collision within the same second receives a lexicographically sortable
`-01`, `-02`, ... suffix. Existing files are never overwritten. Invalid or
experimental results receive `.invalid` before the extension:

```text
2026-12-15T12-30-00Z.invalid.md
2026-12-15T12-30-00Z.invalid.json
```

Invalid names are generated automatically, cannot be selected automatically as
baselines, and are ignored by Git via root `.gitignore`. Dirty source (tracked,
untracked or configuration inputs) invalidates the report. Cleanliness is
checked before report generation. Only generated report files under
`benches/performance/*/logs/` are excluded from the status check so that
generating a report does not recursively invalidate the next run.

`BenchmarkHistory::load` discovers pairs and reports first official, last
official, commit-associated, compatible and invalid entries plus incomplete or
unparseable artifacts. Chronological log order is not treated as Git revision
order. Official baseline selection requires a valid filename and report, an
official Markdown/JSON pair, compatible environment/build, matching benchmark
identity/implementation/methodology/configuration, and never falls back to an
invalid or incompatible result. `history` and `baseline show` expose automatic
selection and issues explicitly.

## Replay

`boundless-benchmark replay <report>` reads the JSON report (or its companion
JSON when given the `.md` path) and performs true historical replay. It resolves
the recorded subject commits, benchmark implementation commit and toolkit commit
again, materializes the original implementation and toolkit in detached
temporary Git worktrees, and verifies the recorded definition, workload and
implementation fingerprints before compiling. It restores parameters, warm-up,
iteration, adaptive sampling limits, batch, seed, timeout, modes, toolchain,
Cargo version, target, profile, feature set, RUSTFLAGS and Cargo configuration,
then builds the original benchmark implementation with the original toolkit
against the original subject revisions and writes a fresh report pair with a
`ReplayReproducibility` record. The original report's order-balanced pairwise
schedule is reproduced when it recorded a pairwise comparison.

Replay statuses are explicit:

- `configuration_restored`: original implementation/toolkit/workload and
  software configuration matched and environment
  compatibility passed.
- `environment_differs`: software configuration restored, but hardware/runtime
  environment observed differences.
- `partially_restored`: an explicitly accepted difference (for example the
  current toolchain accepted with `--allow-current-toolchain`) is recorded.
- `not_reproducible`: a required commit, toolchain, target, profile, feature set,
  methodology, workload or implementation fingerprint cannot be restored, or
  the original implementation/toolkit was dirty and cannot be proven identical.
  The command refuses to substitute the current implementation silently, emits
  a structured refusal with reasons and exits 6. Dirty subject snapshots remain
  invalid even when replayed.

`--allow-current-toolchain` and `--allow-changed-implementation` are explicit
opt-ins. The latter permits the current implementation only when the original
workload/implementation sources cannot be restored; the result is marked
`partially_restored` and records both original and current fingerprints. The
default behavior never falls back to current sources.

Environment differences are never hidden when reporting a replay result. Build,
runtime and component-specific environment differences are reported separately
from advisory observations such as current CPU frequency and system load. The
replayed measurement is a new measurement on the current machine, not a claim
of exact hardware reproduction.

## ECK comparison and limitations

ECK's `.eckb` format, checkpoint ordering, detached worktrees,
current-implementation-against-historical-runtime model, and `git worktree`
cleanup were used as the architectural reference (MIT license; no code copied).
Differences:

- ECK executes one interpreted source file through runtime revisions and
  reports median wall time of complete process launches (two untimed launches
  plus seven timed launches) with simple consecutive percentages. Boundless
  builds Rust benchmark harnesses against historical subject crates, excludes
  process startup and compilation from internal measurements, and records
  per-operation/per-repetition statistics, adaptive sampling evidence,
  p95/p99 sample gates, calibrated timer metadata, metric directions,
  tolerances, reliability guards, order-balanced pairwise passes and noise guards.
- Boundless's `.blb` references the Rust implementation and crate by directory
  layout, so parameters/settings are optional directives rather than duplicated
  paths. ECK has prepare/source sections specific to interpreted sources.
- Boundless supports allocation/memory isolation through a separately installed
  counting allocator and separate measurement modes. ECK's runtime benchmark
  focuses on wall time.
- Historical Rust APIs can cease to compile. Boundless reports `Incompatible`
  rather than modifying historical source or comparing semantically different
  metrics. Old revisions whose crate dependencies cannot be resolved offline
  fail explicitly.

No benchmark is a hard real-time certification. Maximum latency is an observed
value, not proven worst-case execution time. Shared runners, CPU frequency
changes, scheduler preemption, thermal effects and instrumentation affect
results. Cross-machine results must not be interpreted as code deltas without
same-machine historical execution. Replay can be partial or non-reproducible
when a toolchain, dependency or dirty snapshot is unavailable.

Workloads that record one whole-scenario observation (for example the
whole-registry setup totals) deliberately keep a sample count of one. Their
deltas are reported, but timing comparisons involving them are classified as
`Inconclusive` because a single observation cannot establish statistical
reliability. Dependency and lockfile fingerprints are recorded in build
metadata for auditability; historical checkpoints may legitimately carry
different subject lockfiles across revisions. Ambient CPU frequency and system
load observations are advisory; unavailable platform observations are reported
explicitly as unavailable rather than inferred.

## Verification commands

```bash
cargo test -p boundless-benchmark
cargo test -p boundless-state
cargo bench -p boundless-state --no-run
cargo run --release -p boundless-benchmark -- list --crate boundless-state --json
cargo run --release -p boundless-benchmark -- run --crate boundless-state --benchmark memory --profile smoke --worktree --no-save
```

End-to-end tests create a controlled temporary Git repository, build two
historical revisions with forward/reverse sequential passes, compare them,
check dirty `.invalid` behavior, verify log discovery/baseline exclusion, replay
the saved structured report from the original implementation and toolkit
commits, advance the benchmark implementation and replay again to prove the
original sources are restored, and check an API-incompatible revision. Unit
tests cover adaptive min/max/budget/target boundaries, configurable operation
counts, deterministic versus statistical comparability, percentile gates and
structured report/environment metadata.

## Temporary scalar bounds

Use `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-core --benchmark reactive_bound --head-only --no-save`
for a diagnostic on a clean commit. The prepared snapshots place construction,
positioning and disposal outside the measured operation. The line cases
isolate acceptance, refusal during negative acceleration, removal, the
braking switch and cruise with and without a floor. A line/arc/line fixture
sets a floor on the first element while advancing in the last and separately
times a reverse request. The 1 ms logical ticks use signed requests of
magnitude 4. Read the individual median, P99 and maximum alongside the
per-operation mean of prepared batches for short updates. Fixed allocation
passes check each operation. Clock resolution can produce zero samples.
Compare unmodified historical scenarios independently of these new metrics.

## Radial vector geometry

The standard strategy benchmark is now `boundless-standard:radial_vectors`.
Run `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-standard --benchmark radial_vectors --head-only`
on clean committed sources. The fixture generates 8, 32, 128 and 1,024
independent lines in a translated XYZ cone. The per-vector cost is the
generation time divided by the count. Fixture setup and result destruction
are outside the measurement. Separate fixed passes report allocator calls,
requested bytes, retained bytes and peak bytes. These measurements describe
preparation only. No worker or hardware exchange runs in this benchmark.

The original report pair remains in
`crates/boundless-core/benches/performance/radial_vectors/logs/` under its
original `boundless-core:radial_vectors` identity. The move creates a new
identity; the core reports are not automatic baselines for the standard
benchmark. Do not edit historical reports or move them to the new log directory.

To replay the core report, use a checkout containing the original core benchmark
definition and runner, then run `cargo run --release --locked -p boundless-benchmark -- replay crates/boundless-core/benches/performance/radial_vectors/logs/2026-12-25T15-39-52Z.json`.
The current replay planner first looks up the report's identity in the checkout;
a checkout containing only the standard definition cannot replay the core report.
Replay restores the recorded implementation, toolkit and subject commits from Git.

The external harness builds its origin with the SDK's `AxisSpace` reexported
by `boundless_standard::edm`. The harness needs only the subject and toolkit.

## Traversal observation

The `reactive_sequence` benchmark includes `report_retry` for the cyclic
side of sparse publication when a report cannot be delivered. It measures
two consecutive item writes, the sequence summary and buffer take/restore.
It excludes channel submission, the actor and external readers. Use its
own definition revision as baseline for this new operation. The original
worker trial continues to exercise direct sequence execution without public
observation. Run `cargo test --release -p boundless-cnc --test traversal_publication`
to check actual heap activity across a million observed exchanges.

## Mixed CNC programs

For cross-revision testing use
`cargo run --release --locked -p boundless-benchmark -- compare --crate boundless-cnc --benchmark mixed_stream --from 63531b7 --to HEAD`.
Both sides construct the same declarations through the vector API. The
worker observations include individual ticks, 32-tick means and the ticks
at interior endpoints (including holds). Recovery measures the first
advancing tick after a simulated consumer stall. Saturation follows from
the workload and is not instrumented. Declaration construction, controller
admission, and complete trial time are separate metrics. Only complete trial
time drives adaptive sampling. Check dispersion on each secondary series.
Caller-thread setup peaks exclude the planner thread and are not process RSS.

Measure that producer separately with
`cargo run --release --locked -p boundless-benchmark -- run --crate boundless-runtime --benchmark stream_producer --head-only`.
The lazy span includes chunk construction, compilation, VM interpretation,
lookahead and command generation. It excludes queue waiting and hardware.
The producer measures its own peak heap growth for each span length.
This workload requires PlanningSession and has no pre-streaming baseline.

Run `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-cnc --benchmark mixed_operations --head-only`
on clean committed sources. The [workload](../../crates/boundless-cnc/benches/performance/mixed_operations/mixed_operations.blb)
compares the same verified cruise exchange of a prebuffered planned clock
with and without the operation dispatcher. It measures the first activation
handoff, finite reactive cruise and traversal cruise separately. Each probe
covers preparation, feedback mirroring and settlement. It excludes the OS
scheduler, HAL latency and actor publication. The complete trial includes
setup and teardown and drives adaptive sampling. A separate deterministic
pass checks heap activity. Differences near the platform timer resolution
cannot establish a precise overhead or a real-time deadline guarantee.

### Explicit sibling dependencies

When a benchmark composes several crates, add each sibling to the owning
crate's dependencies or dev-dependencies and write a top-level line such as
`extern crate boundless_sdk;` in the benchmark source. The isolated runner
recognizes this exact single-line form for Boundless siblings. It uses
`crates/boundless-sdk` from the measured revision, including during replay.
Missing siblings fail the build. The subject and toolkit remain automatic.

## Symbolic process mapping

Run `cargo run --release --locked -p boundless-benchmark -- run --crate boundless-cnc --benchmark process_mapping --head-only`
on clean committed sources. The public controller and a typed virtual loopback
exercise planned, reactive and traversal motion with 2/1 and 128/64 numeric
input/output slots, with and without state mapping. A separate marker probe on
the last mapped input measures end-to-end publication after each timing window.
It includes the actor, scheduler and polling. Compare the worker distributions
within each layout. Whole trials include startup, shutdown and mapping-specific
verification, so their difference cannot isolate the cost of a worker tick.

The adaptive target of 3% applies to trial duration. Keep the 256-cycle window
means, individual latencies, maxima and fixed worker heap counts separate.
A Valid report may exhaust its budget or sample count before reaching the
target. The unpaced host supplies no deadline guarantee.

## Executable instructions

The [executable benchmark](../../crates/boundless-cnc/benches/performance/executable/executable.blb)
uses the standard runner on clean commits. The Step 5A checkpoint
`f31ee0e` predates the executable API. Compare the shared workloads across
that boundary and measure instruction-specific costs on the new commit.

```bash
cargo run --release --locked -p boundless-benchmark -- run --crate boundless-cnc --benchmark executable --head-only --repetitions 448 --max-samples 768 --sampling-budget-ms 460000 --timeout-ms 540000
cargo run --release --locked -p boundless-benchmark -- compare --crate boundless-cnc --benchmark mixed_stream --from f31ee0e --to HEAD --repetitions 128 --max-samples 512 --sampling-budget-ms 180000 --timeout-ms 240000
cargo run --release --locked -p boundless-benchmark -- compare --crate boundless-runtime --benchmark stream_producer --from f31ee0e --to HEAD --repetitions 128 --max-samples 512 --sampling-budget-ms 180000 --timeout-ms 240000
```

Save or commit each generated report before running the next clean comparison.
Adaptive sampling targets 3% relative standard error of the whole trial.
Individual submetrics share those trials and require separate uncertainty
checks. For a metric with positive mean use its sample standard deviation
divided by the square root of the count and by the mean. Adjacent ticks can
be correlated. This descriptive estimate assumes independent observations.

Worker observations include individual cycles, P99 and maxima, and separate
32-cycle averages. Dispatch, publication, transmission, synchronization,
completion, shutdown and producer peak allocations have distinct metrics.
Logical waiting for an external condition is separate from dispatch cost.
Desktop measurements include scheduling effects and do not establish hard
real time guarantees. Use the runner's report and comparison status for
reproducible results; do not infer significance from tolerance alone.

## Feature-gated probes

A definition may opt into a subject crate feature with
`>>> feature process-timing`. Use one directive per feature. The isolated
harness enables the requested features on the subject dependency. The
definition fingerprint includes each directive and replay uses the recorded
build features. A historical revision without the feature cannot supply these
observations. Use an unchanged shared workload for historical comparison.

## Balanced build isolation

The build manager retains a separate executable per cache entry for the
entire forward and reverse comparison. An earlier runner keyed the binary
filename by the workload alone. Building a candidate could replace the file
referenced by the baseline cache entry. Historical balanced comparisons from
that runner need remeasurement before reuse, even if marked Valid. Single
checkpoint measurements do not revisit a replaced binary. The end-to-end
test checks both passes using two implementations with known distinct return
values and verifies replay.

The process-latency workload timestamps the complete input transaction under
the registry write lock immediately before release. This measures logical
availability. Lock release and reader scheduling count toward macro resumption.
A probe after unlocking can race a macro already awake on a worker tick.
The earlier commit-start probe at 57a4c03 gives only a lower bound. Keep
those decompositions separate. Total HAL-to-macro time uses neither probe.
