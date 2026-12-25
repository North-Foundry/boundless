# Boundless runtime

`boundless-runtime` compiles an application-selected G-code dialect into immutable,
linked bytecode and produces commanded positions through the existing streaming
planner and motion executor. It adds no CNC instructions to the generic VM.

## Public contract

```rust
use std::{sync::Arc, time::Duration};
use boundless_runtime::{run, Limits, Runtime};
use boundless_standard::dialects::standard;

let axes = vec!["X".into(), "Y".into(), "Z".into()];
let runtime = Runtime::new(&axes, standard)?;
let program = Arc::new(runtime.compile("G90\nG01 X20 Y10 F600")?);
let worker = std::thread::spawn(move || {
    run(program, &[0.0, 0.0, 0.0], Limits {
        velocity: 50.0,
        acceleration: 200.0,
        jerk: 4000.0,
        cycle: Duration::from_millis(1),
    }, |commanded| {
        // Copy into the application's bounded channel here. Blocking supplies
        // backpressure; return false when the consumer disconnects or cancels.
        assert_eq!(commanded.len(), 3);
        true
    })
});
worker.join().expect("producer panicked")?;
# Ok::<(), Box<dyn std::error::Error>>(())
```

- `Runtime::new(axes: &[String], dialect: ...) -> Result<Runtime, SetupError>`
- `runtime.compile(source: &str) -> Result<Program, Diagnostic>`
- `run(program: Arc<Program>, initial: &[f64], limits: Limits,
  emit: impl FnMut(&[f64]) -> bool) -> Result<(), RuntimeError>`
- `run_controlled` adds a producer gate that is polled between bounded rounds
  of preparation and execution, including rounds that emit no commands.
- `Diagnostic { pub code: &'static str, pub line: usize, pub column: usize }`
- `Limits { pub velocity: f64, pub acceleration: f64, pub jerk: f64,
  pub cycle: std::time::Duration }`

`Program` owns its resolved arguments, source spans, axis configuration, and
program-bound linked dispatch table. It is immutable, `Send + Sync`, independent
of source lifetimes, and retains its linked machine environment. Stateless programs can run concurrently. Stateful runtimes allow one active producer. Every run creates
fresh modal state, VM, handoff, planner, and executor.

See [dialect selection](../../.agents/docs/dialects.md) for the standalone
proprietary example and [instruction admission](../../.agents/docs/instruction-context.md)
for permission checks, reset, retries and unsupported physical reads.

The source modules follow these responsibilities:

| Module | Responsibility |
| --- | --- |
| `setup.rs` | Collect and link all handler declarations for this machine. |
| `program.rs` | Compile source and link the bytecode. |
| `context.rs` | Hold per-run modal state and dispatch resolved invocations into a single pending motion slot. |
| `runner.rs` | Coordinate VM preparation, streaming planning, logical cycles, and delivery to the consumer. |
| `diagnostic.rs` | Define source diagnostics and producer errors. |

All axes are linear millimeter axes, in supplied order. With the conventional factory, axis names become G-code
addresses, normalized case-insensitively by the existing front end. Multi-letter
addresses work. Empty/invalid names, duplicate names or normalized addresses,
and collisions with G01's reserved addresses are rejected. There is no XYZ list.

Conventional G01 interprets F in millimeters per minute. Limits are per axis in mm/s, mm/s², and mm/s³;
acceleration also supplies the deceleration magnitude. All must be positive and
finite, and the cycle must be nonzero. Initial coordinates must be finite and
match the configured dimension.

G01, G90, G91, implicit modal motion, persistent feed, feed-only blocks, comments,
and omitted coordinates follow `boundless-standard::gcode`. The standard dialect
also resolves G04 dwell, but the streaming runtime does not schedule it yet and
reports `boundless.gcode.dwell_failed`. An initial feed is
not invented. Feed-dependent motion and target overflow can fail at runtime
because actual initial coordinates are only supplied to `run`.
Missing feed is therefore checked at runtime: `G90 G01 X10` is valid without F
when replayed at X10, but fails with `boundless.gcode.missing_feed_rate` when
it requires movement. A no-op with an explicit F still establishes modal feed.

## Execution and ownership

The application selects a dialect when constructing the runtime. The runtime
parses the source and passes it with that dialect to
[`boundless-compiler`](../boundless-compiler). The compiler resolves each block
in dialect order and emits a generic host call with the index of the resolved
invocation. Instruction implementations validate their own parameters. The runtime
binds the host call to its bridge through `HostRegistry`. Parsing, resolution,
and linking happen before the producer starts.

The bridge stages one resolved linear `MotionBlock` at a time. While that slot
is occupied it returns `WouldBlock` before applying any instruction effects.
Successful admission removes the staged block exactly once. VM calls share a
128-instruction preparation budget; each planner window holds at most 32
outstanding blocks. `StreamingPlanner` uses `ForwardBackwardLookAhead`,
`SCurveMotionLaw`, and an adaptive 250 ms publication horizon with a cycle-sized
commitment horizon. Conservative commitment can differ from unrestricted
offline planning. Corners and reversals stop according to kernel contracts.

The producer carries unused cycle time through executor capacity yields and
planner refills. It emits exactly one position after each complete logical
cycle, plus the exact final endpoint for a partial last cycle. It emits no
initial sample and no samples for programs without motion. Intermediate block
boundaries do not introduce additional samples. The callback slice is borrowed
only for that invocation; copy it when retaining or transporting commands.

Call `run` on the application's dedicated nonRT producer thread. It advances
logical time synchronously, with no sleeping or hardware I/O. Standard handlers,
planning, publication, and reclamation may allocate. Only the outstanding motion
window is bounded; compiled program storage scales with source size and
coordinate storage scales with axis count. This API makes no hard real-time
scheduling or allocation-free producer guarantee.

## Cancellation, pause, stop, and completion

A blocking callback suspends the producer with its VM and planner state intact.
Returning false immediately returns `Ok(())`, emits nothing further, and drops
all remaining producer work. A disconnected bounded-channel consumer can use
this cancellation path. Already accepted transport samples remain consumer-owned.

The caller supplies the bounded channel and consumer-side time scaling for
controlled pause/resume and stop. This crate does not generate a braking curve
when its callback blocks or returns false. Tests verify callback gating preserves
the exact command sequence and cancellation discards remaining producer work;
they do not certify the consumer's physical pause/stop implementation.

VM Halt closes planner input; it does not end execution early. Normal producer
completion requires planner drain, reclamation, and final endpoint delivery.
Producer completion still does not imply physical completion: the consumer must
drain accepted samples and complete its timed motion before CNC reports success.
Hardware feedback and physical completion are outside this position-only API.

## Diagnostics and source tracking

Parser/resolver diagnostics preserve their original one-based word locations.
Runtime configuration failures are returned as `SetupError` by `Runtime::new`.
Compilation diagnostics without a source location use `0:0`. Standard handler failures report the
explicit selector or the first parameter word of the implicit invocation being
prepared. Codes are stable strings, suitable for frontend localization.

The immutable program retains a source span for every VM invocation. The VM's
preparation location can be ahead of both planner admission and active motion.
The position-only callback does not expose planner-source or active-source
observations. Planner/executor failures retain their underlying errors but do
not claim a G-code line. An HMI must leave active source unavailable with this
API; it must not display a VM/preparation line as the physical execution line.
A future source observer can correlate the kernel's stable source IDs and
replaceable primitive IDs without changing VM genericity.

## Verification

```sh
cargo fmt -p boundless-runtime -- --check
cargo check -p boundless-runtime --all-targets --all-features --locked
cargo clippy -p boundless-runtime --all-targets --all-features --locked -- -D warnings
cargo test -p boundless-runtime --all-features --locked
cargo test -p boundless-runtime --release --all-features --locked
```

Tests cover linked VM dispatch, atomic retry under backpressure, FIFO admission
without duplicates across instruction budgets, G01 and dynamic axes, no-op
absolute replay with and without F, modal state,
concurrent program reuse, input diagnostics, look-ahead across window refills,
S-curve derivative bounds, finite-plan equivalence at every global-cycle sample,
multi-window cycles, exact endpoint draining, bounded transport, callback gating,
cancellation during modal-only preparation, disconnection, G04 diagnostics,
and producer-versus-consumer completion.

## Benchmark

`motion_producer` runs precompiled three-axis programs through the public
producer API with a 1 ms logical cycle. The default 3-move and 96-move fixtures
cover a short run and repeated planner-window refills. The runner reports
elapsed time for the complete producer run, amortized time per emitted command,
allocation calls, and requested bytes. Amortized time includes setup and
teardown. A separate instrumented pass measures time to the first callback and
the p95 and p99 intervals between callback entries. These intervals include
the cost of recording callback timestamps. Scheduling, bus exchange, and
transport are outside this workload.

```sh
cargo run --release -p boundless-benchmark -- run --crate boundless-runtime --benchmark motion_producer --profile standard --worktree --no-save
```
