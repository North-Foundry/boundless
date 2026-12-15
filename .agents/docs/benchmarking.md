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
- the current benchmark implementation and shared methodology compiled against
  each selected historical revision of the subject crate;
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
  `repetitions`, `batch_size`, `seed`, `timeout_ms`, and comma-separated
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
- `replay`: configuration recovery, reproducibility assessment and rerun plan.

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

Comparisons require compatible units, improvement direction, tolerance,
aggregation, parameters, methodology, instrumentation mode, build settings and
hardware/runtime environment. Absolute and relative tolerances must both be
exceeded. Timing and throughput can additionally require separation beyond a
combined standard-error noise guard; a difference that clears tolerance but not
the noise guard is `Inconclusive`. Deterministic allocation/memory counts use
zero tolerance. Neutral metrics never become regressions. Baseline zero never
produces an infinite percentage; the absolute delta and lack of percentage are
reported explicitly.

## Authoring a crate-owned benchmark

Implement `ExternalBenchmark` and call `run_main` from `main`:

```rust
use boundless_benchmark::external::{
    ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult, run_main,
    MEASUREMENT_METHODOLOGY_VERSION,
};
use boundless_benchmark::measurement::sampling::sample_average_ns;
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
        let samples = sample_average_ns(100, 1_000, 7, || { /* workload */ }).expect("samples");
        let value = MetricValue::from_samples(definition, &samples).expect("value");
        ExternalResult::passed(&self.identity(), vec![value]).expect("result")
    }
}

fn main() { run_main(Memory); }
```

Keep preparation, setup, logging, serialization, and correctness verification
outside the measured region. Use `std::hint::black_box` at the boundary so the
compiler cannot remove the measured work, without adding it indiscriminately to
every inner operation. Verify the result and iteration count. Record exact
fixture/sample-plan parameters in `MetricComparability::parameters` and declare
the measurement mode (`latency`, `throughput`, `allocations`, `memory`,
`workload`, `custom`). Do not mix instrumented latency with uninstrumented
latency as if equivalent. Use one process per isolated benchmark execution;
do not parallelize measurements to shorten suite runtime.

`ExternalRequest` and `ExternalResponse` are versioned JSON documents. The
runner verifies protocol, benchmark identity/version, implementation version,
methodology version, and response consistency. A benchmark executable can also
be invoked directly (`cargo bench -p <crate> --bench <name>`) for a local smoke
check, but official reports and logs must come from the runner.

## Historical execution

The runner follows the ECK principle: the **current benchmark definition,
implementation and measurement methodology** are run against the selected
historical **subject crate source**. For each revision it:

1. resolves the reference to a complete Git object ID;
2. creates a detached temporary worktree below a unique runner-owned container;
3. copies the current benchmark Rust implementation into an isolated temporary
   harness crate whose path dependency points to the subject crate inside that
   worktree;
4. compiles the harness in release mode with a shared per-run target directory
   (reusing dependencies between checkpoints) and records effective Cargo
   compiler-artifact profile data, lockfile/config fingerprints, toolchain and
   command;
5. copies the executable to a runner-owned binary cache and cleans the
   worktree/harness immediately;
6. executes the benchmark process sequentially through `--request`/`--response`
   with a timeout, capturing stdout/stderr and distinguishing normal exit,
   timeout, signal crash, malformed response and benchmark correctness failure;
7. records internal benchmark timing separately from runner-observed process
   wall time;
8. cleans runner-owned resources even after errors and reports cleanup
   failures.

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
`--config`, `--filter`, `--mode`, `--timeout-ms`, `--environment`, `--policy`,
`--no-save`, `--output <json>`, `--markdown <md>`, and `--json`. `--all` after
`run` runs every discovered `.blb` benchmark. Positional `.blb` paths or
directories can also be supplied. `compare --from/--to` accepts declared
checkpoint names, `first`, `last`, `HEAD`, `WORKTREE`, short/full commit
references, and branches/tags. The current benchmark implementation is always
used for execution; `--from`/`--to` select the subject revisions.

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

Every run creates one `BenchmarkReport` (schema version 1) containing:

- benchmark identity, version, implementation version, title and description;
- source metadata (full commit, implementation commit/ref, dirty status and
  paths, definition and implementation fingerprints, methodology version);
- build metadata (Rust/Cargo versions, target triple, actual Cargo artifact
  profile, optimization/debug/LTO/codegen/panic settings, features, RUSTFLAGS,
  target features, Cargo config and lockfile fingerprints, build command);
- execution metadata (UTC timestamps, environment identifier, OS/architecture/
  CPU/cores/memory, profile, effective request settings, parameters, modes,
  sequential process count);
- methodology metadata (timer/sampling/percentile/allocation/comparability
  policy and timer calibration);
- checkpoint rows with resolved full commits, status, errors/diagnostics,
  source/build/process metadata, measurements and workload notes/details;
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
JSON when given the `.md` path) and recovers the original resolved commits,
benchmark definition/implementation fingerprint, version, parameters, warm-up,
iteration, repetition, batch, seed and timeout settings, modes, toolchain,
Cargo version, target, profile, features and RUSTFLAGS. It resolves each
original full commit again, restores matching `RUSTFLAGS` and build-profile
environment overrides, and attempts to select a recorded Rust toolchain already
installed through `rustup`. It then builds the same benchmark implementation
against those historical revisions and writes a fresh report pair with a
`ReplayReproducibility` record.

Replay statuses are explicit:

- `configuration_restored`: software configuration matched and environment
  compatibility passed.
- `environment_differs`: software configuration restored, but hardware/runtime
  environment observed differences.
- `partially_restored`: an allowed or unavoidable difference (for example
  original invalid/dirty snapshot, changed implementation with
  `--allow-changed-implementation`, or current toolchain explicitly accepted
  with `--allow-current-toolchain`) is recorded.
- `not_reproducible`: a required commit, toolchain, target, profile, feature set,
  methodology or implementation fingerprint cannot be restored. The command
  refuses to substitute silently and exits 6 unless the relevant explicit flag
  permits the substitution.

Environment differences are never hidden when reporting a replay result. The
replayed measurement is a new measurement on the current machine, not a claim
of exact hardware reproduction.

## ECK comparison and limitations

ECK's `.eckb` format, checkpoint ordering, detached worktrees, current-source-
against-historical-runtime model, and `git worktree` cleanup were used as the
architectural reference (MIT license; no code copied). Differences:

- ECK executes one interpreted source file through runtime revisions and
  reports median wall time of complete process launches (two untimed launches
  plus seven timed launches) with simple consecutive percentages. Boundless
  builds Rust benchmark harnesses against historical subject crates, excludes
  process startup and compilation from internal measurements, and records
  per-operation/per-repetition statistics, p95/p99 sample gates, calibrated
  timer metadata, metric directions, tolerances and noise guards.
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

## Verification commands

```bash
cargo test -p boundless-benchmark
cargo test -p boundless-state
cargo bench -p boundless-state --no-run
cargo run --release -p boundless-benchmark -- list --crate boundless-state --json
cargo run --release -p boundless-benchmark -- run --crate boundless-state --benchmark memory --profile smoke --worktree --no-save
```

End-to-end tests create a controlled temporary Git repository, build two
historical revisions, compare them, check dirty `.invalid` behavior, verify log
discovery/baseline exclusion, replay the saved structured report, and check an
API-incompatible revision.
