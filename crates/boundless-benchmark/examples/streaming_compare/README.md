# Streaming benchmarks

`streaming_baseline` measures offline batch planning and isolated prepared executor probes. `streaming_compare` reads the same indexed affine workloads and measures four bounded window variants.

| Variant | Operation |
| --- | --- |
| `naive` | Run public finite batch planning, including fitting every profile, after every micro-batch. Carry the selected physical boundary speed to the next window and sum the fitted durations of retired prefixes. |
| `incremental` | Run the standard incremental strategy with immediate publication after each micro-batch and certification disabled. |
| `certified` | Use the same fixed publication policy with certification enabled. Compare with `incremental` to measure the cost and effects of certification. |
| `adaptive` | Enable certification and use the standard adaptive policy. Default target and commit horizons are 2 s and 50 ms. |

## Run

Build release examples with a dedicated target directory. Supply baseline NDJSON from an archived revision if production code has already changed.

```sh
scratch=$(mktemp -d)
CARGO_TARGET_DIR="$scratch/target" cargo build --release --locked -p boundless-benchmark \
    --example streaming_baseline --example streaming_compare
"$scratch/target/release/examples/streaming_baseline" timing > "$scratch/baseline-timing.ndjson"
"$scratch/target/release/examples/streaming_baseline" allocations > "$scratch/baseline-allocations.ndjson"
python3 testing/benchmarks/streaming/run_matrix.py \
    "$scratch/target/release/examples/streaming_compare" "$scratch/streaming" \
    --profile representative --baseline "$scratch/baseline-timing.ndjson"
```

The matrix runner supports `smoke`, `representative`, `scaling` and `overlap`. It records the binary and reference file hashes, the commands for failures, and machine and toolchain details alongside the NDJSON. Repeat `--baseline` to supply exact reference durations for additional cases. Cases with no matching offline reference report a null trajectory ratio. For a single case, the last three arguments are the optional offline reference duration in nanoseconds (or `-`) and the target and commit horizons in milliseconds.

```sh
"$scratch/target/release/examples/streaming_compare" timing certified \
    1000 3 s_curve cam 64 8
"$scratch/target/release/examples/streaming_compare" allocations adaptive \
    1000000 3 trapezoidal collinear 64 16 - 2000 50
```

## Measurement boundaries

- The offline planner starts with materialized blocks and immutable machine limits. Its startup measurement is the first planning call after fixture construction. It warms two plans before repeated timing and verifies plan shape, exact endpoints, source mapping, and mandatory stops outside the measured interval.
- The streaming runner generates each block by index and holds at most one input micro-batch in addition to the planner window. It fills until capacity pressure or end of input, then advances the published prefix. Adaptive runs can drain fewer than a full micro-batch when fewer movements are published. At end of input it stages the end signal and drains every remaining movement.
- Streaming startup runs from session setup through the first fitted continuation for `naive` and through the first actual publication for the other variants. Planning CPU and throughput include block admission and projection for production streaming, plus velocity selection, fitting, and validation in staging. Input generation, publication, interpolation, and reclamation have separate observations. Planning latency per update sums the measured admission and staging intervals.
- The naive planner fits open fragments through the public batch API. Its trajectory duration is modeled from fitted profiles and its directional work counts are inferred from the current standard passes. Its output has no executor publication or prepared tick observations. Streaming work counts come from `StreamingStats`.
- Streaming measurement uses separate prepared observations for zero-budget activation, an interior tick and an exact completion. The interior and completion budgets are the smaller of 1 ms and one eighth of each movement. An additional advance tick skips the middle of the movement and is measured separately. The offline baseline boundary probe crosses from one movement into the next. Compare the steady probes separately from the different boundary probes.
- Timing and allocation collection run in separate processes. Allocation figures track successful requested heap bytes on the calling thread. Reallocation counts as a new request and release of the original request, with one atomic change to requested live size. The high-water mark cannot see allocator-internal copy storage, fragmentation, or RSS. Peak retained bytes are the maximum requested live total at operation boundaries. Setup, live execution, and teardown are included in the streaming lifetime accounting. The bounded timing reservoir and correctness checks sit outside heap measurement.
- Throughput uses the sum of operation wall intervals. Timing uses `Instant` with counting disabled. Thread CPU timing is available on macOS and 64-bit Linux. Nearest-rank streaming percentiles use a deterministic sample of at most 8,192 observations per operation, with P95 requiring at least 20 samples and P99 at least 100. Counts, totals, and maximum observed latencies cover every operation. Use repeated runs on the same host and release toolchain for timing comparisons.

## Reproduce the report tables

Run from the repository root in a clean checkout. Use a fresh scratch directory.
The original tree needs only the offline example. The example uses its existing SDK.
The overlap sweep advances eight entries in a 64-block window. Its 10,000-block
point comes from the representative matrix. The scaling sweep drains whole windows.

```sh
set -e
scratch=$(mktemp -d)
mkdir -p "$scratch/original"
git archive 41719ecea6c6c5feed7e6240f952458b49e3e1b38f89ba73072c7f321fea3900 | tar -x -C "$scratch/original"
mkdir -p "$scratch/original/crates/boundless-benchmark/examples"
cp -R crates/boundless-benchmark/examples/streaming_baseline "$scratch/original/crates/boundless-benchmark/examples/"
(cd "$scratch/original" && CARGO_TARGET_DIR="$scratch/before" cargo build --locked --release -p boundless-benchmark --example streaming_baseline)
CARGO_TARGET_DIR="$scratch/after" cargo build --locked --release -p boundless-benchmark --example streaming_baseline --example streaming_compare
for rev in before after
do
    program="$scratch/$rev/release/examples/streaming_baseline"
    "$program" timing > "$scratch/$rev.ndjson"
    "$program" allocations > "$scratch/$rev-heap.ndjson"
    for law in trapezoidal s_curve
    do
        "$program" timing 10000 3 "$law" collinear 21 batch >> "$scratch/$rev.ndjson"
    done
done
runner=testing/benchmarks/streaming
compare="$scratch/after/release/examples/streaming_compare"
python3 "$runner/run_matrix.py" "$compare" "$scratch/representative" --profile representative --baseline "$scratch/before.ndjson"
python3 "$runner/run_matrix.py" "$compare" "$scratch/scaling" --profile scaling --variant incremental --variant adaptive --baseline "$scratch/before.ndjson"
python3 "$runner/run_matrix.py" "$compare" "$scratch/overlap" --profile overlap --variant adaptive --baseline "$scratch/before.ndjson"
python3 "$runner/summarize.py" --before "$scratch/before.ndjson" "$scratch/after.ndjson" > "$scratch/batch.csv"
python3 "$runner/summarize.py" "$scratch/representative/results.ndjson" "$scratch/scaling/results.ndjson" "$scratch/overlap/results.ndjson" > "$scratch/results.csv"
```

The CSV files in `testing/benchmarks/streaming` are one machine's observations.
Empty cells indicate an unavailable measurement or too few percentile samples.
Offline CPU totals span all warm repetitions. Each streaming CPU total covers
one program. Re-run the process for paired comparisons on your host.
