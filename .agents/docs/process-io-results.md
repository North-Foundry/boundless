# Operational process I/O measurements

## Diagnosis at 45e5c5f

[Initial run](../../crates/boundless-cnc/benches/performance/executable/logs/2026-12-26T14-25-04Z.md)
on the clean checkpoint before implementation, with a 1 ms virtual bus and 64 trials,
gave medians of 10.993 ms from write to HAL, 9.001 ms from HAL to macro
continuation and 0.584 µs per worker tick. No device delay was requested.

In that revision, `cycle.rs` sent the process frame to the actor on state
changes or every ceil(10 ms / period) exchanges. Only after receiving that
frame did `Publisher::observe` publish inputs and transmitted versions,
then `refresh` sampled registry outputs and recycled the frame. The worker
could only acquire that refreshed frame when preparing a subsequent exchange.
This explains both waits in the stable part of the macro. At 1 ms the two
medians correspond to about 11 and 9 nominal periods. The historical probes
did not capture per-phase exchange ordinals. Actual counts cannot be inferred
from elapsed time on a desktop scheduler.

[Operational contract](process-mapping.md) describes the replacement. The
worker acquires accepted versions directly before its single exchange,
confirms them on success and signals a latest-image subscriber. Reactive
feedback stays on the worker. The subscriber publishes mapped inputs outside
the cyclic path. Periodic reporting no longer owns either transfer.

## Like-for-like comparison

[Official balanced run](../../crates/boundless-cnc/benches/performance/executable/logs/2026-12-26T15-57-02Z.md)
uses the unchanged executable workload without timing features, release Rust
1.101.0 on aarch64-apple-darwin, 45e5c5f → 2fd5993 → 2fd5993 → 45e5c5f,
64 trials per pass. The table gives median / P99 / maximum in µs. Individual
samples are in the adjacent JSON. The runner reports Valid and an overall
regression, with two improvements, four regressions and five unchanged metrics.

| Metric | 45e5c5f | 2fd5993 | Median change |
| --- | ---: | ---: | ---: |
| Write to successful HAL return | 10984.375 / 11199.125 / 11228.250 | 987.125 / 1224.458 / 1231.250 | −91.01% |
| HAL return to macro continuation | 9008.750 / 9180.667 / 9218.209 | 5.708 / 20.042 / 22.750 | −99.94% |
| Worker tick | 0.583 / 8.375 / 229.292 | 1.625 / 12.166 / 153.917 | +178.73% |
| Mean of 32 ticks | 1.128 / 3.393 / 10.709 | 2.401 / 5.078 / 9.712 | +112.93% |
| Transition tick | 1.916 / 13.458 / 20.792 | 2.708 / 16.125 / 72.208 | +41.34% |
| First publication poll | 5.375 / 9.666 / 11.541 | 6.042 / 15.583 / 17.500 | +12.41% |

The new worker does bounded per-exchange work including observation transfer
and notification. These measurements do not separate the costs of each
operation. The median tick rose by 1.042 µs. The peak requested by the
producer remained 322384 bytes. The mean's relative standard error (RSE)
for the candidate HAL-to-macro phase was 3.64%. The 3% sampling target
applies to the whole trial. Neither a Valid report nor a tolerance crossing
establishes that every phase met this precision target.

An earlier balanced run was discarded because the candidate executable
replaced the cached baseline binary before the reverse pass. The corrected
runner retains both executables and tests their distinct results in both
passes and replay. See [benchmarking](benchmarking.md). An exploratory input
probe after registry unlock also failed an ordering check when a macro
already awake could read before the probe. The [intermediate run](../../crates/boundless-cnc/benches/performance/process_latency/logs/2026-12-26T16-07-49Z.md)
at 57a4c03 measured commit start only. It cannot establish publication time.

## Phase measurements

[Official phase run](../../crates/boundless-cnc/benches/performance/process_latency/logs/2026-12-26T16-33-11Z.md)
and [raw samples](../../crates/boundless-cnc/benches/performance/process_latency/logs/2026-12-26T16-33-11Z.json)
use clean 7cb3a06 with process-timing, 100 trials per configuration,
16 confirmed writes and 16 device waits per trial. Each trial includes
movement. The 3% whole-trial target was met in all ten groups (maximum RSE
0.51%). Short phases have much higher uncertainty. Instrumented results use
a different workload from the comparison above and include probe overhead.
The input timestamp is taken under the registry write lock after applying
the complete image. Acceptance, cutoff and acknowledgement probes immediately
precede their atomic operations. The timing resolution limits interpretation
of sub-microsecond differences.

Medians in µs by configured period and requested reporting interval.
At 4 ms a 10 ms request rounds up to 3 exchanges (12 ms). The last column
counts write requests crossing exactly one HAL return out of 1600.

| Period µs | Report ms | Write to HAL | HAL to macro | Input to registry | Input to macro | Adjacent confirmations | One exchange |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 250 | 10 | 244.125 | 5.958 | 8.084 | 12.500 | 250.458 | 1597 |
| 250 | 40 | 245.417 | 4.375 | 6.791 | 9.875 | 250.416 | 1600 |
| 500 | 10 | 494.000 | 5.833 | 8.625 | 12.709 | 500.333 | 1598 |
| 500 | 40 | 495.333 | 4.791 | 7.709 | 10.709 | 500.291 | 1599 |
| 1000 | 10 | 992.875 | 5.500 | 8.584 | 12.250 | 999.125 | 1600 |
| 1000 | 40 | 992.708 | 5.750 | 8.500 | 12.375 | 999.167 | 1599 |
| 2000 | 10 | 1989.458 | 4.958 | 8.042 | 11.333 | 1995.417 | 1600 |
| 2000 | 40 | 1989.375 | 5.583 | 8.583 | 12.125 | 1996.500 | 1600 |
| 4000 | 10 | 3981.792 | 5.917 | 9.375 | 13.291 | 3989.166 | 1600 |
| 4000 | 40 | 3988.708 | 5.500 | 9.042 | 12.917 | 3995.833 | 1600 |

At 1 ms with 10 ms reports, timings in µs and actual successful exchanges
in (start, end]. Each phase has 1600 observations except adjacent returns
(1500), ticks (33758) and complete windows (1001).

| Phase | Median | P99 | Max | Exchanges min–max | RSE % |
| --- | ---: | ---: | ---: | ---: | ---: |
| Request to acceptance | 1.541 | 10.458 | 110.208 | 0 | 3.93 |
| Acceptance to acquisition | 990.792 | 1231.000 | 1281.292 | 0 | 0.30 |
| Acquisition to HAL | 0.167 | 1.541 | 10.291 | 1 | 4.44 |
| HAL to acknowledgement | 0.083 | 0.791 | 12.375 | 0 | 8.01 |
| Acknowledgement to macro | 5.458 | 352.959 | 9935.750 | 0–9 | 29.46 |
| HAL input to registry | 8.584 | 51.875 | 199.208 | 0 | 2.45 |
| HAL input to macro | 12.250 | 828.375 | 3373.833 | 0–3 | 10.35 |
| Adjacent confirmed returns | 999.125 | 1330.917 | 10060.000 | 1–10 | 1.03 |
| Worker tick | 2.417 | 18.167 | 476.500 | 1 | 0.85 |
| Mean of 32 ticks | 3.147 | 12.236 | 21.833 | 32 | 1.87 |

Across the ten groups, 15993 requests crossed one exchange and seven crossed
two. Five crossed an exchange before acceptance and two crossed one between
acceptance and the first eligible cutoff. All 16000 had zero extra cycles
from eligible cutoff to acquisition, one exchange to transmit and zero
additional exchanges to confirm. All input requests reached the virtual bus
in one exchange. Four input publications crossed another exchange.
The longest virtual bus call was 382.292 µs. No physical device was timed.

Macro scheduling remains a limitation. Of 16000 waits per direction, 184
output and 276 input continuations crossed at least one further exchange.
Of 15000 adjacent confirmed returns, 14823 were one exchange apart and the
largest gap was 40. At 250 µs with 10 ms reporting the worst HAL-to-macro
output took 9986.583 µs, including just 0.250 µs to acknowledgement.
The worst input took 10044.583 µs, including 45.792 µs to publication.
At 1 ms even with 40 ms reporting a continuation took 9840.542 µs.
The macro waits on a bounded notification channel. The observations locate
these tails after availability but do not distinguish OS scheduling, channel
wake, contention and executor polling. The earlier commit-start run showed
much shorter tails. There is no evidence for a fixed reporting gate in the
new path or for a uniform bound on resumption. Across all configurations the
largest observed worker wake lateness was 10243.875 µs and the longest
instrumented tick was 6909.375 µs. Desktop measurements do not guarantee
deadlines or sub-millisecond operation.

## Pressure and lifecycle

In each fixed saturation test one of 1024 writes was accepted and 1023
returned OutputBusy. An independent output and a subsequent recovery write
both succeeded. Worker heap activity was zero. Off-cycle rejected writes
allocated and freed 327360 requested bytes in 2046 allocations with zero
retained growth at midpoint and end. Peak growth was 320 bytes.

A release stress run recorded 1533705 exchanges, 644647 accepted paired
transactions and 72600 reverse-motion cycles with zero cyclic allocations,
reallocations or deallocations. Stop and failed-exchange cancellation were
exercised in separate runs of the same test. A focused pressure run checked
1744 reactive reversals. Earlier subscriber timeouts exposed a lost park
token. The subscriber now checks an atomic ready predicate before parking.
The full release suite including ignored tests and doctests passed on 7cb3a06.
