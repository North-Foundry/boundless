# boundless-benchmark

Standalone historical benchmarking and performance regression infrastructure for
Boundless. The crate is a development tool with `publish = false`; production
crates never depend on it.

## What it does

- Discovers declarative `.bldb` definitions under `testing/benchmarks/`.
- Resolves named historical Git checkpoints and appends committed HEAD.
- Builds compatible workers in detached temporary worktrees.
- Reuses successful and failed builds during one orchestration run.
- Measures the actual public Boundless APIs in a separate worker process.
- Reports latency, throughput, allocations, timer calibration, and
  execution-budget utilization.
- Compares mathematical least-squares implementations, complete inverse solves
  and continuous trajectory tracking with accuracy notes.
- Persists versioned JSON history and explicit baselines.
- Compares checkpoint history and arbitrary base/head revisions.
- Applies warning-only or strict regression policy.

## Commands

```bash
cargo run --release -p boundless-benchmark -- list
cargo run --release -p boundless-benchmark -- run --worktree --profile smoke
cargo run --release -p boundless-benchmark -- run --checkpoints
cargo run --release -p boundless-benchmark -- run --head-only
cargo run --release -p boundless-benchmark -- run --ref <commit>
cargo run --release -p boundless-benchmark -- compare --base <ref> --head <ref>
cargo run --release -p boundless-benchmark -- check --base <ref> --head <ref> --policy strict
cargo run --release -p boundless-benchmark -- compare-results --baseline <run> --candidate <run>
cargo run --release -p boundless-benchmark -- run --against-baseline
cargo run --release -p boundless-benchmark -- history
cargo run --release -p boundless-benchmark -- baseline set --run <run-id>
cargo run --release -p boundless-benchmark -- show <run-id>
```

Exit statuses: 0 success, 2 invalid arguments or configuration, 3 benchmark or
correctness failure, 4 blocking strict-policy regression.

## Definition format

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
logical_tick_ns = 1000000
execution_budget_ns = 250000

[[checkpoints]]
name = "profiles"
git = "<full-commit>"
annotation = "independent temporal profiles"
comment = "Optional multiline explanation."
```

HEAD is appended automatically. `HEAD` and `WORKTREE` are reserved checkpoint
names. Definitions with the same workload, version, parameters, and measurement
configuration are rejected as duplicates.

## Measurement model

- Two process-level warm-up repetitions are not used; the worker performs the
  configured operation warm-up and measured repetitions in one process.
- Latency samples are integer nanoseconds from a monotonic clock.
- Nearest-rank percentiles: P90 needs 10 samples, P95 20, P99 100, P99.9 1,000.
- Throughput uses batch timing.
- Allocation counting is thread-local and disabled during timing runs.
- One-shot end-to-end and simulation workloads report an operation limit and are
  repeated through independent fixtures.
- Timer calibration is metadata; it is never subtracted from samples.
- Mathematical solver workloads distinguish construction, workspace growth and
  repeated solves. Isolated successful solves report zero allocations after
  preparation; complete inverse solves include configuration and result work.
- Trajectory workloads require zero warm-up because each fixture is a finite
  sequence of targets seeded by the previous solution.

## History

```
.benchmarks/
├── runs/<environment-id>/<run-id>.json
└── baselines/<environment-id>/<profile>.json
```

Runs are never silently overwritten. Baselines reference exact stored runs.
Dirty working-tree measurements are marked untrusted.

## Adding a workload

1. Implement `BenchmarkWorkload` under `src/workloads/`.
2. Register it in that module's `register` function.
3. Add one or more `.bldb` definitions.

The orchestrator, storage, statistics, and comparison code do not need changes.

## Limitations

A benchmark is not a hard real-time certification. Observed maximum latency is
not a proven worst-case execution time. Shared runners, CPU frequency changes,
scheduler preemption, and instrumentation overhead affect results. A logical
interpolation cycle is not a physical scheduling guarantee.

See [.agents/docs/benchmarking.md](../../.agents/docs/benchmarking.md) and
[.agents/docs/performance.md](../../.agents/docs/performance.md).

