# Prepared interpolation engineering report

## Starting point and measurement boundary

Local main began at `cb052dc614f105cb7c6ec216fd96dbb7c011abaa7e89db7a2829de4d9b7a99f9`.
There were no tracked edits. The 90 untracked status entries were
`.DS_Store`, `viewer/` and 88 kinematics benchmark definitions.
The baseline `cargo test --workspace` passed. Cargo warned about the
existing duplicate example target `profiled_linear_movement` in sim and
standard. No existing test failure was observed.

Release worker on macOS 27.2.1, Darwin 27.2.0, aarch64-apple-darwin,
12 logical processors, Rust 1.99.0. The baseline binary came from a clean
local copy at that revision. We used the two `testing/benchmarks/s_curve/execution_*.bldb`
definitions with 100 warmups and 2,000 iterations each in a temporary
directory. All other fields stayed unchanged, including batch size one.
Run `boundless-benchmark run DIR --worktree --no-save --mode MODE --json`
with latency, throughput and allocations in separate passes. The worker
uses independent ten-movement XYZ fixtures, preactivated 1 ns into a move
or 0.5 ms before the join, and retains each returned step for verification.
The requested logical tick is 1 ms. The fixture pool and cache footprint
differ from the five observations in SCURVE_REPORT.md. Do not compare their
medians as a code change.

| Original operation | min ns | median | p95 | p99 | p99.9 | max | ops/s | alloc / realloc / free | requested / freed B |
|---|---:|---:|---:|---:|---:|---:|---:|---|---|
| S-curve tick | 416 | 750 | 875 | 959 | 2541 | 2750 | 1294249 | 6 / 0 / 4 | 198 / 160 |
| S-curve transition | 875 | 1375 | 1750 | 3000 | 9333 | 13291 | 803969 | 14 / 0 / 17 | 666 / 1174 |

Separate default-profile runs with 70,000 samples measured zero allocations
for constant scalar sampling and forward S-curve reachability, one 416 B
box for full S-curve generation, and six requests totaling 198 B for a
trapezoid cruise tick. The cruise workload releases the return value inside
measurement and recorded six frees. The distinct linear-to-linear workload
includes activation-time planning and recorded 21 requests for 1,265 B.
It is not the preplanned S-curve transition.

### Attribution of the original owned path

Per-operation request counts below follow the original call graph on this
64-bit target. Sizes describe requested layouts, excluding allocator
overhead. The sums reproduce the measured totals above.

| Owner and purpose | Bytes each | Tick | Transition | Prepared treatment |
|---|---:|---:|---:|---|
| TimedMovement geometry output or exact endpoint position copy | 24 | 1 | 2 | reusable checked scratch and position |
| Physical axis velocity temporary, three optional f64 values | 48 | 1 | 2 | write reusable components |
| CommandedVelocity shared slice including Arc header | 64 | 1 | 2 | reserve before interpolation |
| ActivePrimitive validated target clone | 24 | 1 | 2 | copy accepted coordinates in place |
| Completion position in lifecycle record | 24 | 0 | 1 | reserved event-indexed position |
| ExecutionEvent vector initial four slots | 256 | 0 | 1 | bounded compact records |
| Activation name and start-event copy | 14 | 0 | 2 | capture name before activation and correlate by ID |
| ExecutionSnapshot commanded position | 24 | 1 | 1 | borrow executor state |
| ExecutionSnapshot active name | 14 | 1 | 1 | borrow active metadata |
| **Total** | | **6** | **14** | |

Profile evaluation itself uses no heap storage. Axis definitions are shared.
Owned position copies increment their axis-space reference count and copy the
coordinate vector. Snapshot velocity clones originally shared an Arc. End
of scope releases the geometry proposal, temporary velocity, prior command
and replaced diagnostics. At a join the first primitive, owned movement,
path, profile, name and their nested storage also become eligible for
destruction. Which release is final depends on other owners. FIFO removal
does not shrink the deque. Validation cost depends on the number of submitted
waypoints, axes and registered callbacks. The original loop bounded only
zero-time completions, leaving positive-time crossings dependent on the queue.
