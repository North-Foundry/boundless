# boundless-benchmark

Standalone benchmark toolkit, Git-aware runner and reporter for Boundless.
The crate has `publish = false`; production crates never depend on it and no
instrumentation is linked into CNC production code.

## Architecture

- Centralized generic primitives: monotonic timing/sampling, thread-local
  allocation and live/peak byte accounting, statistics, metric definitions and
  directions, tolerances, noise guards, comparison classification, structured
  reports, per-benchmark history and replay.
- Decentralized workloads and histories: each crate owns
  `benches/performance/<name>/<name>.rs`, `<name>.blb`, and `logs/`.
- Git-aware execution: selected subject revisions are checked out into
  detached temporary worktrees and compiled against the selected workload and
  toolkit. Normal runs use the current checkout; true replay restores the
  original benchmark implementation and toolkit commits. The caller's checkout
  is never modified.
- One structured `BenchmarkReport` is validated and serialized as JSON and
  rendered as deterministic Markdown. Dirty or incomplete runs get
  `.invalid.md`/`.invalid.json` names and never become official baselines.

The crate has no dependency on application crates. Crate benchmarks depend on
it from their `dev-dependencies`.

## Commands

```bash
cargo run --release -p boundless-benchmark -- list
cargo run --release -p boundless-benchmark -- list --crate boundless-state --json

cargo run --release -p boundless-benchmark -- run --crate boundless-state --benchmark memory --profile smoke
cargo run --release -p boundless-benchmark -- run --crate boundless-state --all --profile smoke
cargo run --release -p boundless-benchmark -- run --crate boundless-state --benchmark registry --checkpoints
cargo run --release -p boundless-benchmark -- run --crate boundless-state --benchmark memory --head-only

cargo run --release -p boundless-benchmark -- compare --crate boundless-state --benchmark memory --from first --to HEAD --profile smoke
cargo run --release -p boundless-benchmark -- compare --crate boundless-state --benchmark memory --from <ref> --to <ref> --profile smoke
cargo run --release -p boundless-benchmark -- check --crate boundless-state --benchmark memory --from first --to HEAD --profile smoke

cargo run --release -p boundless-benchmark -- history --crate boundless-state --benchmark memory --json
cargo run --release -p boundless-benchmark -- baseline show --crate boundless-state --benchmark memory
cargo run --release -p boundless-benchmark -- replay <report-json-or-md-path>
```

`run` defaults to the current working tree. Use `--head-only`, `--checkpoints`,
`--checkpoint <name>`, `--ref <git-ref>`, or `--worktree` to select targets.
`compare --from/--to` accepts checkpoint names, `first`, `last`, `HEAD`,
`WORKTREE`, and arbitrary Git references. `--json`, `--output`, `--markdown`,
`--no-save`, `--profile`, `--config`, `--filter`, `--mode`, `--timeout-ms`,
`--iterations`, `--repetitions`, `--warmup`, `--batch-size`, `--max-samples`,
`--sampling-budget-ms`, `--relative-sample-error`, `--environment` and
`--policy` are supported. Pairwise comparisons run forward and reverse passes
sequentially and merge raw per-repetition observations exactly.

Exit codes: `0` success/valid, `2` usage/configuration error, `3` execution,
build, correctness, timeout or crash failure, `4` strict blocking regression,
`5` invalid/incomplete result, `6` incompatible comparison or non-reproducible
replay.

## `.blb` format

```text
# State allocations and memory

Measures allocation requests and retained memory.

>>> checkpoint initial <full-git-object-id>
Initial implementation.

>>> setting modes allocations,memory
>>> setting timeout_ms 600000
```

The first `#` line is the title, following prose is the description, and
`>>> checkpoint`, `>>> parameter`, `>>> setting`, and `>>> version` directives
are supported. `HEAD` is appended automatically; `HEAD`/`WORKTREE` names are
reserved. See [.agents/docs/benchmarking.md](../../.agents/docs/benchmarking.md)
for the complete grammar and runner methodology.

## Reports and logs

Each benchmark stores its own history in
`benches/performance/<name>/logs/YYYY-MM-DDTHH-MM-SSZ.{md,json}`. Simultaneous
reports receive collision-free `-01`, `-02`, ... suffixes. Invalid runs use
`.invalid.md` and `.invalid.json`, are ignored by Git and cannot become official
baselines. `history` and `baseline show` expose first/last official,
commit-associated, compatible and invalid entries.

Reports contain source/build/execution metadata, effective Cargo profile facts,
toolkit provenance, adaptive sampling evidence, metric definitions/values,
tolerances, comparisons, errors and replay metadata. Dirty source snapshots are
marked invalid automatically.

## Replay

`replay <report>` loads structured JSON (or the companion JSON for a `.md`
path), resolves the original subject, implementation and toolkit commits, and
materializes the original implementation and toolkit in detached temporary Git
worktrees. It verifies definition/workload/implementation fingerprints, restores
settings, parameters, features, target, `RUSTFLAGS` and profile settings, and
reports one of `configuration_restored`, `environment_differs`,
`partially_restored`, or `not_reproducible`. A missing commit or changed source
produces a structured refusal and exit 6; the current implementation is never
substituted silently.

## Limitations

Benchmarks are not hard real-time certification. Process startup and compile
time are excluded from internal operation timing; observed maxima are not
proven worst-case latencies. Historical incompatibilities, unavailable
toolchains/dependencies, unavailable environment observations, hardware
differences and statistical inconclusiveness are reported explicitly rather
than hidden. See the full documentation at
[.agents/docs/benchmarking.md](../../.agents/docs/benchmarking.md).
