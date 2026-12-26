# Streaming mixed CNC operations

## Input and ownership

Use `MotionConfig::operations(operations, compatible)` for a collection or
`MotionConfig::stream(boundless_sdk::OperationStream::new(iter, max_traversal_items), compatible)`
for a lazy source. The iterator must implement
`ExactSizeIterator<Item = MotionOperation> + Send + 'static`. The
`compatible: FnMut(AxisOwnership) -> bool + Send + 'static` callback runs on
the producer, outside the cyclic worker. It validates the resolved ownership
of each admitted entry. The application owns the source and callback until
they are transferred to the controller.

Configure `.queue_capacity(usize)` on the motion configuration. The default
is 4; valid capacities are 1 through 256. The declared traversal capacity (0 through 65,536) bounds
the preparation of an individual traversal sequence. Iterator calls must return in bounded time for cooperative cancellation.
The source's exact length supplies the total raw operation count; a lazy iterator need not
materialize all operations. Supply a dialect when the source can contain
planned text. Compilation and preparation run outside the worker.

For example, construct a lazy source without collecting its declarations:

```rust,ignore
use boundless_cnc::{AxisOwnership, MotionConfig};
use boundless_sdk::{MotionOperation, OperationStream};

fn mixed(
    compatible: impl FnMut(AxisOwnership) -> bool + Send + 'static,
) -> MotionConfig<'static> {
    let chunks = ["G90 G01 X1 F60", "G91 G01 X1"]
        .into_iter()
        .map(|line| MotionOperation::Planned(line.into()));
    MotionConfig::stream(OperationStream::new(chunks, 0), compatible)
        .queue_capacity(4)
}
```

The example supplies no traversals, so its declared traversal capacity is zero.
Provide the dialect when building the controller and use a compatibility check
appropriate to the machine's mechanical mapping.

| Operation | Input and exit condition |
| --- | --- |
| `Planned(String)` | Complete G-code source lines on all machine axes. Adjacent planned chunks form one span, preserving program modal state and lookahead across chunks. |
| `Reactive` | Absolute SDK path, physical axis limits, numeric HAL channel and two nonnegative speed magnitudes in mm/s. Settles at the far endpoint with zero scalar velocity and acceleration; no automatic return or timeout. |
| `Traversal` | A traversal sequence and physical limits. Retains retry, timeout and periodic return rules; ends at the common origin. |

## Pipeline and lifecycle

One caller-provided chunk must fit compiler and VM memory. Iterator length must be known, but only the current chunk and bounded planner state need to be resident for a lazy source. A modal-only span with no motion is rejected.

One producer prepares typed operations in order and feeds a bounded queue.
The first entry is prepared before startup. Later invalid entries fault at
handoff. Backpressure retains pending work until it can be admitted; the
producer owns reclamation and destroys completed resources outside the
cyclic worker. An explicit end marker distinguishes program completion from
temporary absence of data. Queue saturation does not imply completion.

Adjacent planned chunks share one planning span. The existing streaming
planner retains lookahead across its internal windows; a window boundary
is not a geometric stop. The path clock uses its existing starvation policy
to brake within its certified horizon when the producer cannot supply work.
A source change requires settlement before the next source can command the
machine. The worker continues one HAL exchange per cycle, using resolved
references and prepared samples. It does not interpret G-code, plan,
allocate, reclaim resources or run extension callbacks.

The planned sample channel capacity is `2 * ramp_width + 256`, rather than
a bound on the total samples in a program. Backpressure applies to sample
production as well as operation admission. The producer's programmed position
may lead the actual command and feedback. Do not treat preparation as
physical application. Each reactive cycle consumes the current HAL input:
exchange N sends the prior command and acquires input for N+1. Invalid,
missing or stale required demand triggers controlled fault braking.

Pause and resume retain queued work. Stop and fault inhibit advancement and
cancel production; release is performed outside the worker. Source changes
and the actual end of the program are distinct from starvation. An external
reactive demand can hold a source indefinitely.

## Observation

`Controller::operation_status()` reports the active span's first raw
operation index and the total raw operation count, together with kind,
child state, overall execution state and any latched fault. Adjacent planned
chunks therefore share a status index. Observations follow the existing
report cadence; slow readers can miss intermediate states. Traversal
status retains the latest started traversal until another starts.

See [affine streaming](streaming.md) for the planner contract and
[executable instructions](executable-macros.md) for the execution fence and
ordered effects. The host mixed stream accepts motion sources; executable
instructions enter through the runtime dialect, and motion children cannot
contain executable instructions.
