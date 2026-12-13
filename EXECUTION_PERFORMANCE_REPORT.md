# Execution performance and memory-locality report

## Executive summary

The reported validated twelve-axis slowdown reproduces in the original
2,176-fixture cycle workload. It does not reproduce for one continuously active
executor.

The confirmed trigger is prepared position-limit fault storage. A successful
validation never reads those templates, but the original implementation kept
two complete boxed fault templates for every bounded boundary of every axis.
At twelve axes with both bounds configured this retained 17,416 requested bytes
per fixture, compared with 2,890 for the validated owned fixture. Keeping those
cold templates next to every resident executor changed the cost of repeated
successful prepared ticks.

A fixed-pool control held the workload, tick count, checks, and fixture count
constant while reserving zero to twelve axis pairs. Six alternating passes gave
medians of 312.5, 417, 500, 500 and 500 ns for 0, 3, 6, 9 and 12 pairs. All
twelve coordinates continued to check both bounds. The evidence identifies the
retained reservation and memory layout as the trigger. It does not establish a
specific cache-miss mechanism.

Preparation now reserves one terminal position-limit fault instead of one fault
per boundary. The scan, validator order, transactional rejection, typed cause,
mixed units, arbitrary names, and zero-allocation failure path remain. On the
matched 2,176-fixture cycle the validated twelve-axis median moved from 625 to
333 ns, p99 from 917 to 583 ns, and measured throughput from 2.03 to 2.87
million ticks/s, each the median of three alternating runs. Requested retained
bytes for that fixture fell from 17,416 to 8,268.

The regression does not appear in a single-channel CNC workload. Across three
repeat runs with a logical 1 ms cycle, validated twelve-axis prepared ticks were
faster than owned ticks for uniform, trapezoidal, and S-curve motion. Prepared
remained faster with 4 and 16 simultaneously resident executors. The largest
prepared median was 351 ns per tick for 16 S-curve channels, against a 591 ns
owned median.

No owned-path regression was confirmed. The pre-prepared and current owned
S-curve steady median was 750 ns in paired runs. The transition median moved
from 1,251 to 1,271 ns, while measured throughput moved from 1.23 to 1.21
million ticks/s. Both remain inside the variation observed on this host.

## Revisions and environment

| Item | Value |
|---|---|
| Pre-prepared production baseline | cb052dc614f105cb7c6ec216fd96dbb7c011abaa7e89db7a2829de4d9b7a99f9 |
| Prepared-experiment baseline | 1dabedee2bdd4f9115a18ed6cb7b229e6b2197476b663b548693e0b1fd6903bc |
| Performance implementation before this report | 9f764b3ccf7909e589a68df54d713bd1e61e5a0767f57df7c18950fda84f4ed6 |
| Starting working tree | No tracked modifications, 90 pre-existing untracked entries |
| Host | macOS 27.2.1, Darwin 27.2.0, arm64, 12 logical processors |
| Compiler | rustc 1.99.0, LLVM 23.1.1, aarch64-apple-darwin |
| Builds | Cargo release workers, locked dependency graph, default release profile |
| Clock | Timer calibration reported 41 ns resolution and about 42 ns read overhead |

The pre-existing untracked entries were left untouched. They include
.DS_Store, a viewer directory, and kinematics benchmark databases. No benchmark
database, temporary trace, or profiling artifact is committed.

Each historical binary was built from a separate clone of the matching
revision. The performance worker verifies the commit embedded at build time.
All compared executions used the same generated definition files.

## Measurement method

The existing version-one execution.prepared_cycle workload remains the
authoritative end-to-end cycle benchmark. It constructs each fixture and
preactivates it outside measurement, advances the public owned or prepared API
by one logical millisecond, and verifies position, velocity, time, state,
events, completion positions, faults, and allocator counters. Allocation,
latency, and throughput remain separate measurement loops.

The default prepared generator still emits its original 79 definitions. A new
--axis-sweep option emits 55 definitions for 1, 2, 3, 4, 6, 8, 12, 16, 24,
32 and 64 axes. Every dimension tests both interfaces without limits and with
limits on every axis. A prepared no-velocity case is included. Existing default
definitions are byte-for-byte unchanged.

The release sweep used 128 warmups, 2,048 observations, seven repetitions,
batch size 128, a 1 ms logical tick and the original 250 microsecond budget.
Three complete runs per revision were made in alternating revision order. The
reported cycle medians and tails are medians across those runs. Throughput came
from a separate mode.

The locality example repeats a single-preparation executor for axis scaling,
then constructs resident pools from 1 through 4,096 executors. It measures
sequential and fixed-seed shuffled access, individual-call latency, batched
throughput and heap counters. The pool's cold-access result differs from the
cycle workload and is labelled separately.

The channels example advances 12-axis validated executors for 100,000 measured
1 ms ticks per channel, after 1,000 warm-up ticks. Preparation, queue building,
and profile planning are outside timing. Every tick checks state, consumption,
remaining time, positions, available velocity, events and logical timestamps.
The workload constructs owned and prepared schedules with the same geometry and
law. Their observation digests must match exactly. Uniform, trapezoidal and
S-curve schedules cross many movement boundaries. Three runs were made, with
ordered inside each schedule and reverse schedule order between passes.

No sleep or wall-clock pacing enters either throughput workload. Minimum and
maximum values describe this host and process, not a certified worst case.

## Root-cause analysis

The prepared path performs one axis-space compatibility check and one ordered
scan of every position. For a successful twelve-axis limit validator this is 24
coordinate visits and 48 inclusive bound comparisons for a start plus one
waypoint. The validator does not traverse the prepared fault templates on
success. A source trace shows preparation visits the templates, while the
steady tick reaches only the bounds vector and coordinate slice.

The cost is therefore not a redundant error read or virtual dispatch in the
successful callback. The templates materially changed the installed footprint
of each fixture. The fixed-pool control confirmed that this footprint changes
successful-tick latency even when every validation operation is unchanged.

The following conclusions are kept separate.

| Classification | Finding |
|---|---|
| Confirmed | The large independent-fixture cycle regression reproduces. |
| Confirmed | Per-bound prepared fault reservations explain the controlled large-pool effect. |
| Confirmed | Compact reservations remove the measured twelve-axis cycle regression. |
| Confirmed | A continuously active executor does not show that regression. |
| Strongly supported | The effect is working-set sensitivity driven by object placement and retained state. |
| Unconfirmed | A particular L1, L2, last-level cache, TLB or allocator mechanism. |
| Confirmed benchmark distinction | Reducing fixture count alone changes warm-up, repetition structure, independent objects and measured call count. It is not equivalent to changing only the working set. |

The available CPU Counters recording could not produce a usable paired
attribution for these short release processes. No hardware-counter conclusion
is claimed. Controlled fixed-pool and resident-pool experiments are the
evidence for locality.

## Axis scaling

Values are median nanoseconds in the independent cycle workload. The sequence
is before the compact validator followed by after it. P-V suppresses physical
velocity publication.

| Axes | Owned | Prepared | Prepared P-V | Owned limits | Prepared limits |
|---:|---:|---:|---:|---:|---:|
| 1 | 333 -> 333 | 167 -> 167 | 167 -> 167 | 333 -> 333 | 208 -> 208 |
| 2 | 333 -> 333 | 167 -> 167 | 167 -> 167 | 333 -> 333 | 208 -> 208 |
| 3 | 333 -> 333 | 208 -> 208 | 208 -> 208 | 334 -> 334 | 209 -> 208 |
| 4 | 333 -> 333 | 208 -> 208 | 208 -> 208 | 375 -> 375 | 250 -> 209 |
| 6 | 334 -> 334 | 209 -> 209 | 208 -> 209 | 375 -> 375 | 292 -> 250 |
| 8 | 375 -> 375 | 250 -> 250 | 209 -> 209 | 375 -> 416 | 333 -> 250 |
| 12 | 416 -> 417 | 291 -> 291 | 291 -> 292 | 458 -> 417 | 625 -> 333 |
| 16 | 458 -> 458 | 333 -> 333 | 292 -> 333 | 500 -> 459 | 500 -> 375 |
| 24 | 500 -> 500 | 417 -> 416 | 417 -> 375 | 583 -> 583 | 709 -> 500 |
| 32 | 583 -> 583 | 542 -> 542 | 500 -> 500 | 666 -> 625 | 791 -> 709 |
| 64 | 834 -> 833 | 959 -> 958 | 833 -> 875 | 1083 -> 959 | 1250 -> 1208 |

Unvalidated prepared execution remains faster through 32 axes. At 64 axes the
extra coordinate and workspace traffic makes prepared slower than owned even
without limits. Validation adds a measured 34 to 48 ns at twelve axes in the
fixed single-executor locality run. Its relative cost grows as axis count grows.
At 64 axes the compact validated case is still 26% slower than owned, while
remaining about 3% faster than the previous prepared median. The remaining
trade-off is retained bounded workspace and physical position checks, not
per-bound fault templates.

The complete min, p50, p95, p99, p99.9, maximum and throughput values appear in
the appendix. Every prepared cycle definition at every measured dimension had
zero allocations, reallocations and deallocations. Owned definitions retained
three allocations and three deallocations per call.

## Realistic CNC channels

Values are median batch nanoseconds per aggregate tick and the medians of three
complete runs. The p99 is the p99 of 100-tick aggregate batches. One channel
used 100,000 measured ticks. Sixteen channels produced 1.6 million measured
ticks per run.

| Channels | Law | Owned ns | Prepared ns | Prepared p99 | Prepared million ticks/s | Owned / prepared |
|---:|---|---:|---:|---:|---:|---:|
| 1 | Uniform | 443.8 | 303.8 | 480.4 | 3.17 | 1.46x |
| 1 | Trapezoidal | 569.2 | 327.1 | 506.7 | 2.90 | 1.74x |
| 1 | S-curve | 563.8 | 330.8 | 503.8 | 2.87 | 1.70x |
| 4 | Uniform | 452.6 | 315.3 | 407.6 | 3.07 | 1.44x |
| 4 | Trapezoidal | 582.5 | 328.5 | 403.1 | 2.99 | 1.77x |
| 4 | S-curve | 572.1 | 336.6 | 452.0 | 2.89 | 1.70x |
| 16 | Uniform | 466.6 | 316.7 | 464.0 | 3.08 | 1.47x |
| 16 | Trapezoidal | 598.6 | 345.8 | 403.1 | 2.86 | 1.73x |
| 16 | S-curve | 591.0 | 350.6 | 410.6 | 2.82 | 1.69x |

The twelve-axis prepared regression is absent for one active executor and
remains absent for a realistic multi-channel resident set. Prepared overhead
from one to sixteen channels is about 1 to 6%, while prepared retains a 30 to
48% latency advantage over the ordinary owned interface. All matched owned and
prepared observation digests were identical. Every run crossed movement
boundaries and retained exact logical time and lifecycle events.

## Working-set analysis

The locality pool gives every resident executor one measured cold tick after
activation. It reports the following validated twelve-axis prepared medians.
The two access columns use the same fixed-seed shuffle order.

| Fixtures | Before seq | After seq | Before shuffled | After shuffled | Before MiB | After MiB |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 291 | 291 | 291 | 291 | 0.02 | 0.01 |
| 4 | 291 | 292 | 291 | 292 | 0.07 | 0.03 |
| 16 | 291 | 292 | 291 | 292 | 0.27 | 0.13 |
| 32 | 291 | 292 | 291 | 292 | 0.53 | 0.25 |
| 64 | 292 | 292 | 292 | 292 | 1.06 | 0.50 |
| 128 | 291 | 292 | 292 | 292 | 2.13 | 1.01 |
| 256 | 291 | 291 | 292 | 292 | 4.25 | 2.02 |
| 512 | 292 | 291 | 292 | 333 | 8.50 | 4.04 |
| 1024 | 292 | 292 | 333 | 292 | 17.01 | 8.07 |
| 2048 | 292 | 292 | 375 | 333 | 34.02 | 16.15 |
| 4096 | 416 | 292 | 542 | 459 | 68.03 | 32.30 |

The before results rise at 4,096 fixtures in sequential and shuffled access.
After compaction the prepared median remains 292 ns through 4,096 sequential
fixtures. Shuffled access still adds a small cost in the largest pools, but it
is lower than before. The observed change corresponds to reduced per-executor
retained state and changed allocation placement. The data cannot distinguish a
cache threshold from allocator placement or address spacing.

The cycle workload remains the authoritative hot executor measurement. Its
large-pool regression and its removal are documented above. A fixed pool with
zero fault reservations produced the same direction as the production fix,
while the source path established that success-time validation work was
unchanged.

## Retained memory

These are measured live requested payload bytes per fixture, from a temporary
tracking allocator around prepared-fixture creation and destruction. They are
not cumulative allocation traffic, RSS, allocator metadata or page residency.
Every retained-byte result was validated by exact release on drop.

| Axes | Owned + limits | Prepared before | Prepared after | Before excess | After excess |
|---:|---:|---:|---:|---:|---:|
| 1 | 1,271 | 5,289 | 4,885 | +4,018 | +3,614 |
| 3 | 1,561 | 7,483 | 5,495 | +5,922 | +3,934 |
| 6 | 1,996 | 10,774 | 6,410 | +8,778 | +4,414 |
| 12 | 2,890 | 17,416 | 8,268 | +14,526 | +5,378 |
| 32 | 5,930 | 39,656 | 14,508 | +33,726 | +8,578 |
| 64 | 10,794 | 75,240 | 24,492 | +64,446 | +13,698 |

At twelve axes the compact result halves the prepared excess over owned. At 64
axes the excess falls by nearly 80%. The core verified-scope workspace accounts
for 3,104 bytes at twelve axes in the reference one-movement capacity. The
validator account now scales with the longest axis name and optional custom
unit, while the limits vector continues to scale with axis count.

The remaining footprint is intentional. It includes checked sampled and
committed positions, reusable velocity and diagnostic buffers, event-indexed
completion positions, a bounded retirement list, name storage, a terminal fault,
and alternating proposal state. The trade-off is reasonable for a bounded
cyclic executor. It should be considered when sizing a process with thousands
of unrelated resident fixtures.

## Validator cost

At twelve axes with both bounds configured, the successful scan checks each of
two positions in axis order. The stage probe measured 23.4 ns for one complete
successful first_violation call when spaces shared the same immutable backing.
Two complete checks plus callback and pipeline overhead account for a prepared
validator increment around 34 to 48 ns in a fixed tick.

The same backing axis space compared in about 2 ns. Deep equality of
independently allocated but equal twelve-axis descriptions took about 79 to 97
ns depending on the probe arrangement. Production fixtures share their axis
space, so this deep path is not charged on every ordinary tick. Custom
applications that build independently equal spaces still need value equality.

With 128 separately prepared validators and a 12-axis rejection in the stage
probe, owned validation took about 466 to 519 ns. Prepared validation took about
39 to 87 ns, and moving a prepared template into the error without surrounding
pipeline work took about 12 to 13 ns. The compact implementation retains that
advantage while removing the large per-bound reservation.

The former design constructed a full nested fault for each lower and upper
bound. The new design constructs one mutable terminal violation and one
incompatible-space diagnostic. Success never touches either. Rejection fills
the selected axis identity, boundary, value, bound, name and unit into the
single-use template. The typed AxisLimitsCheckError cause is updated in the
same uniquely owned box. Custom-unit text is retained in separately reserved
buffers before it is moved into the fault.

The scan comparison, validator registration order, initial validation, start
position and ordered waypoint checks are unchanged. Custom validators still use
the existing prepared contract and ordering. The executor remains the only
owner of queue, time, commitment, events, capacity and retirement semantics.

## Owned-path regression

The S-curve workload implementation and its definitions are unchanged from the
pre-prepared baseline. Six runs per revision were alternated through all revision
orders. Times are nanoseconds.

| Operation | Pre-prepared p50 / p99 | Prepared baseline p50 / p99 | Compact p50 / p99 |
|---|---:|---:|---:|
| Steady S-curve tick | 750 / 1,813 | 750 / 1,313 | 709 / 1,480 |
| S-curve transition | 1,251 / 3,667 | 1,271 / 2,687 | 1,271 / 1,855 |

Throughput for the steady tick was 1.23, 1.21 and 1.28 million ticks/s in the
same order. The transition direction is within the variation seen between the
eight additional passes used during the investigation. No deterministic owned
allocation increase exists. Steady allocation requests fell from six to five
and transition requests fell from fourteen to twelve.

The earlier reported 20 to 25% throughput reduction is not reproducible under
these alternating, matched runs. Its original five-observation result remains a
historical observation from a different fixture population. A possible small
under 5% current-path cost remains possible, but this investigation does not
confirm a production regression or justify changing the shared state machine.

## Implementation

The production change is limited to three files.

| File | Change |
|---|---|
| boundless-standard/src/validation/position_limit_validator.rs | Replaces per-bound templates with one bounded terminal violation and separate custom-unit reservation. |
| boundless-core/src/motion/diagnostics.rs | Fills both structured details and typed cause from a prepared single-use template. |
| boundless-core/src/motion/validation/error.rs | Exposes the hidden validator-to-executor fill bridge. |

No unsafe code, fixed machine dimension, validator policy change, new motion
law, allocation, or owned-state-machine duplicate was introduced. A dedicated
allocation test checks every axis and both boundaries with mixed standard,
rotary and custom units.

## Verification

The following commands completed successfully on the integrated tree.

~~~text
cargo fmt --all -- --check
cargo check --workspace --all-targets --all-features --locked
cargo clippy --workspace --all-targets --all-features --locked -- -D warnings
cargo test --workspace --all-targets --all-features --locked
cargo test --workspace --doc --all-features --locked
cargo build --workspace --all-features --locked
cargo test --release --locked -p boundless-standard --test cam_stress -- --include-ignored --nocapture --test-threads=1
~~~

The focused prepared suite passed 20 tests. The prepared derivative, capacity,
equivalence, group, S-curve, contour, SDK extension and sampling suites passed
80 tests. The release CAM suite passed its standard and ignored cases through
100,000 programmed blocks.

All 33 prepared definitions in the three-run 64-axis allocation sweep reported
zero allocations, zero reallocations and zero deallocations. The locality
exercise made 88 prepared variant measurements, all with zero of each heap
counter. Standard activation, transitions, completion, capacity stops and
rejection continue to use the existing zero-allocation tests.

The mixed-unit rejection test verifies both lower and upper limits on every axis,
the typed cause, human-readable details, preserved logical time, and zero heap
activity after rejection.

The prepared simulation example completed its S-curve and blended-trapezoid
sequences at [30, 40, 10] mm. The CLI linear simulation emitted a header plus
2,001 samples, from X0 Y0 Z0 at zero to X10 Y20 Z30 at 2,000,000,000 ns.

## Delegation and independent review

Luna investigated benchmark methodology, fixture-pool behavior, axis scaling,
resident pools, memory footprint and retained state. Sol substituted for the
unavailable Terra role and audited the executor call graph, owned allocation
changes, validator templates, reference-count behavior and the owned-path
question. A separate Luna task implemented the retained-byte measurement. A
separate Sol task built the isolated stage and validator probes. Luna also
produced initial drafts of the locality and CNC examples. The main agent
corrected, expanded, and ran those workloads.

Sol independently proposed the compact validator after the fixed-pool control,
then reviewed its allocation, custom-unit, fault-detail, ordering and equivalence
guarantees. Luna independently reviewed the pool hypothesis and attempted to
provide access-order and placement evidence. The final integration reran the
public benchmarks and the complete verification suite.

The Terra role was explicitly unavailable in the model inventory. Sol was the
documented substitute. Usage limits stopped Luna before its final cross-review
and stopped the CNC and stage workers before a final narrative. Sol completed a
cross-review of the pool hypothesis. Existing artifacts and evidence were used,
and the main agent completed the missing integration, measurements, and checks
rather than claiming unfinished delegated work.

## Recommendation and limitations

Boundless is ready to proceed to the hardware-independent cyclic runtime and HAL
milestone from the execution-performance perspective. The validated prepared
path now has a reproducible advantage for typical single-channel and small
multi-channel twelve-axis work, remains heap-free, and no longer requires two
fault templates per configured bound.

The decision remains scoped to measured standard paths. Third-party validators,
primitives, profiles, paths, allocators, operating systems and hardware still
need their own resource and latency bounds. Neither the maximum observations nor
the logical-cycle benchmark prove a physical deadline or real-time safety
guarantee.

The remaining prepared excess at large axis counts and large unrelated fixture
pools is a deliberate checked-workspace trade-off. The exact microarchitectural
cause was not established, and high-axis workloads above 32 axes still need
application-specific evaluation. The owned S-curve result is stable on this host
but retains some environmental sensitivity.

## Appendix A. Complete independent-cycle scaling

Entries are before -> after medians across three alternating runs. Times are
nanoseconds. Prepared heap counts were zero for every row.

| Axes | Case | Min | p50 | p95 | p99 | p99.9 | Max | M ticks/s |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | O | 250 → 208 | 333 → 333 | 375 → 375 | 417 → 417 | 1125 → 833 | 22250 → 14958 | 3.26 → 3.22 |
| 1 | P | 83 → 125 | 167 → 167 | 250 → 209 | 292 → 250 | 375 → 417 | 12583 → 20750 | 5.80 → 5.66 |
| 1 | P-V | 83 → 83 | 167 → 167 | 250 → 209 | 292 → 250 | 4375 → 4208 | 10541 → 21083 | 5.43 → 5.30 |
| 1 | OL | 250 → 250 | 333 → 333 | 375 → 375 | 458 → 458 | 6417 → 8583 | 12542 → 15708 | 3.11 → 3.12 |
| 1 | PL | 125 → 125 | 208 → 208 | 292 → 250 | 334 → 333 | 1125 → 458 | 12958 → 13458 | 4.97 → 5.24 |
| 2 | O | 208 → 208 | 333 → 333 | 375 → 375 | 417 → 417 | 1375 → 3333 | 13334 → 16959 | 3.26 → 3.27 |
| 2 | P | 125 → 125 | 167 → 167 | 250 → 209 | 292 → 292 | 417 → 458 | 10666 → 10917 | 5.68 → 5.12 |
| 2 | P-V | 83 → 83 | 167 → 167 | 250 → 250 | 292 → 333 | 4458 → 4500 | 12500 → 16000 | 5.68 → 5.40 |
| 2 | OL | 250 → 250 | 333 → 333 | 375 → 417 | 458 → 459 | 542 → 5709 | 13458 → 13708 | 3.11 → 2.97 |
| 2 | PL | 125 → 125 | 208 → 208 | 292 → 250 | 375 → 334 | 4375 → 541 | 22166 → 14292 | 4.72 → 4.77 |
| 3 | O | 250 → 250 | 333 → 333 | 375 → 416 | 458 → 459 | 1791 → 959 | 13042 → 29250 | 3.10 → 3.10 |
| 3 | P | 84 → 125 | 208 → 208 | 250 → 250 | 333 → 292 | 4417 → 584 | 14125 → 13792 | 5.25 → 5.21 |
| 3 | P-V | 125 → 125 | 208 → 208 | 292 → 292 | 334 → 375 | 792 → 4042 | 15125 → 12041 | 4.94 → 5.47 |
| 3 | OL | 250 → 250 | 334 → 334 | 417 → 417 | 459 → 500 | 5792 → 8542 | 14833 → 21792 | 2.95 → 2.87 |
| 3 | PL | 166 → 125 | 209 → 208 | 334 → 292 | 417 → 375 | 4167 → 917 | 20667 → 18417 | 4.46 → 4.57 |
| 4 | O | 250 → 250 | 333 → 333 | 375 → 416 | 458 → 459 | 5042 → 5333 | 26709 → 17916 | 2.96 → 3.02 |
| 4 | P | 125 → 125 | 208 → 208 | 250 → 250 | 375 → 334 | 4833 → 4083 | 15375 → 13916 | 4.82 → 5.09 |
| 4 | P-V | 125 → 125 | 208 → 208 | 291 → 250 | 333 → 333 | 458 → 4209 | 13167 → 20000 | 4.98 → 4.95 |
| 4 | OL | 250 → 250 | 375 → 375 | 417 → 417 | 500 → 500 | 2250 → 5083 | 19583 → 22500 | 2.78 → 2.73 |
| 4 | PL | 166 → 125 | 250 → 209 | 375 → 292 | 542 → 375 | 5042 → 4042 | 11667 → 22542 | 4.04 → 4.65 |
| 6 | O | 250 → 250 | 334 → 334 | 458 → 458 | 500 → 500 | 5292 → 5125 | 16041 → 19333 | 2.87 → 2.77 |
| 6 | P | 125 → 166 | 209 → 209 | 291 → 292 | 333 → 334 | 458 → 500 | 15958 → 10375 | 4.62 → 4.74 |
| 6 | P-V | 125 → 125 | 208 → 209 | 292 → 292 | 334 → 375 | 458 → 4666 | 10375 → 18042 | 4.59 → 4.22 |
| 6 | OL | 291 → 291 | 375 → 375 | 459 → 500 | 542 → 542 | 4459 → 4834 | 13083 → 12583 | 2.59 → 2.58 |
| 6 | PL | 166 → 166 | 292 → 250 | 458 → 333 | 542 → 417 | 4958 → 750 | 13709 → 17084 | 3.04 → 4.13 |
| 8 | O | 291 → 250 | 375 → 375 | 458 → 458 | 541 → 500 | 5625 → 2666 | 54708 → 16833 | 2.72 → 2.75 |
| 8 | P | 166 → 166 | 250 → 250 | 292 → 292 | 416 → 417 | 542 → 4833 | 11375 → 10625 | 4.24 → 4.29 |
| 8 | P-V | 166 → 166 | 209 → 209 | 333 → 333 | 416 → 375 | 1792 → 750 | 13750 → 16708 | 3.76 → 4.48 |
| 8 | OL | 292 → 250 | 375 → 416 | 500 → 500 | 583 → 625 | 5042 → 4584 | 15209 → 18000 | 2.37 → 2.47 |
| 8 | PL | 208 → 166 | 333 → 250 | 542 → 417 | 666 → 541 | 1709 → 4541 | 12250 → 46417 | 2.55 → 3.74 |
| 12 | O | 333 → 292 | 416 → 417 | 500 → 583 | 542 → 667 | 5625 → 7750 | 22125 → 19333 | 2.23 → 2.39 |
| 12 | P | 208 → 208 | 291 → 291 | 375 → 375 | 500 → 459 | 3792 → 1167 | 15916 → 23916 | 3.41 → 3.58 |
| 12 | P-V | 167 → 167 | 291 → 292 | 416 → 417 | 500 → 500 | 3417 → 5000 | 18041 → 16584 | 3.48 → 3.87 |
| 12 | OL | 333 → 333 | 458 → 417 | 542 → 542 | 666 → 625 | 3459 → 7292 | 21291 → 57583 | 2.25 → 2.28 |
| 12 | PL | 291 → 209 | 625 → 333 | 792 → 458 | 917 → 583 | 5958 → 4667 | 33834 → 21459 | 2.03 → 2.87 |
| 16 | O | 334 → 333 | 458 → 458 | 542 → 625 | 625 → 708 | 5875 → 4417 | 17334 → 18041 | 2.09 → 2.13 |
| 16 | P | 250 → 208 | 333 → 333 | 458 → 500 | 542 → 625 | 5458 → 5708 | 13542 → 15583 | 2.92 → 2.96 |
| 16 | P-V | 208 → 209 | 292 → 333 | 458 → 458 | 541 → 542 | 875 → 4916 | 19167 → 22959 | 2.89 → 2.79 |
| 16 | OL | 375 → 375 | 500 → 459 | 667 → 584 | 875 → 667 | 5333 → 7833 | 19541 → 18667 | 1.84 → 1.81 |
| 16 | PL | 333 → 291 | 500 → 375 | 750 → 542 | 958 → 708 | 7917 → 6375 | 16500 → 14125 | 1.46 → 2.56 |
| 24 | O | 416 → 416 | 500 → 500 | 709 → 667 | 834 → 792 | 7625 → 8125 | 22250 → 16000 | 1.82 → 1.95 |
| 24 | P | 333 → 291 | 417 → 416 | 583 → 583 | 667 → 709 | 5125 → 9041 | 20208 → 16625 | 2.28 → 2.29 |
| 24 | P-V | 291 → 291 | 417 → 375 | 542 → 500 | 625 → 584 | 5083 → 5584 | 21333 → 20917 | 2.34 → 2.42 |
| 24 | OL | 417 → 458 | 583 → 583 | 792 → 750 | 958 → 875 | 7417 → 8792 | 68417 → 32875 | 1.72 → 1.67 |
| 24 | PL | 417 → 375 | 709 → 500 | 1000 → 750 | 1250 → 875 | 8834 → 5458 | 19250 → 19792 | 1.49 → 1.79 |
| 32 | O | 458 → 458 | 583 → 583 | 750 → 792 | 917 → 959 | 7750 → 9916 | 22709 → 42958 | 1.61 → 1.70 |
| 32 | P | 375 → 416 | 542 → 542 | 791 → 791 | 958 → 959 | 8459 → 8792 | 14917 → 17750 | 1.63 → 1.67 |
| 32 | P-V | 375 → 334 | 500 → 500 | 666 → 625 | 792 → 750 | 6583 → 6042 | 19209 → 22459 | 1.90 → 1.94 |
| 32 | OL | 500 → 541 | 666 → 625 | 917 → 875 | 1292 → 1083 | 9291 → 8916 | 23500 → 22625 | 1.42 → 1.42 |
| 32 | PL | 500 → 500 | 791 → 709 | 1125 → 1000 | 1625 → 1333 | 10500 → 9417 | 17584 → 27584 | 1.03 → 1.33 |
| 64 | O | 708 → 708 | 834 → 833 | 1125 → 1125 | 3875 → 1417 | 10917 → 9166 | 22625 → 14416 | 1.14 → 1.15 |
| 64 | P | 708 → 667 | 959 → 958 | 1333 → 1292 | 1625 → 2333 | 9750 → 10625 | 17791 → 59542 | 0.97 → 0.99 |
| 64 | P-V | 666 → 625 | 833 → 875 | 1166 → 1125 | 1375 → 1375 | 10166 → 10042 | 14625 → 29750 | 1.09 → 1.11 |
| 64 | OL | 833 → 833 | 1083 → 959 | 1500 → 1416 | 2833 → 1750 | 11834 → 11417 | 82333 → 61458 | 0.91 → 0.92 |
| 64 | PL | 916 → 833 | 1250 → 1208 | 1708 → 1625 | 1959 → 2000 | 11000 → 10833 | 21041 → 51541 | 0.72 → 0.79 |


## Appendix B. Reproducing the experiments

Axis definitions and the release worker:

~~~sh
scratch=$(mktemp -d)
python3 testing/benchmarks/generate_prepared_execution.py --axis-sweep "$scratch/sweep"
cargo build --release --locked -p boundless-benchmark
for mode in latency throughput allocations
do
    target/release/boundless-benchmark run "$scratch/sweep" --worktree \
        --no-save --mode "$mode" --json > "$scratch/$mode.json" || exit 1
done
~~~

Resident working sets and retained requested bytes:

~~~sh
cargo run --release --locked -p boundless-benchmark --example locality -- /tmp/locality.csv
cargo run --release --locked -p boundless-benchmark --example retained
~~~

Continuous twelve-axis channels:

~~~sh
cargo run --release --locked -p boundless-benchmark --example channels -- \
    /tmp/channels.csv 100000 1,4,16
~~~

The CSV files and release JSON are scratch evidence. They are deliberately not
committed as historical benchmark databases because they describe this host and
these code revisions only.
