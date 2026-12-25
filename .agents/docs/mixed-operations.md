# Finite mixed CNC programs

## Public Rust API

The [executable four-operation example](../../crates/boundless-cnc/tests/mixed_operations.rs)
uses only public contracts. Run it with
`cargo test --release -p boundless-cnc --test mixed_operations`.
It plans to (1, 0), follows a reversible line to (2, 0), traverses two
directions with a timeout and retry, returns to (2, 0) and plans to (3, 2).

Build a nonempty `Vec<boundless_sdk::MotionOperation>` in execution order.
Use `MotionConfig::operations(operations, compatible)` with
`Controller::builder(machine, bus, motion)`. The callback runs during
construction once per successfully bound entry, in order. When there is
planned text, supply the [dialect factory](dialects.md) before building.
Each planned entry is an independent producer run with fresh Program state.
Configuration lasts across entries. Preparation completes before worker startup. It must certify
the actual mechanical mapping and independence of stationary slots.
The worker reserves the union. Entries may reuse slots because exactly one
source commands the batch at any time. Simultaneous composition remains
a separate mode.

| Operation | Input and exit condition |
| --- | --- |
| `Planned(String)` | An independent program for all machine axes. Normal compiler and runtime planning, including the clock's braking margins. Ignores process demand. Ends at the final planned sample. |
| `Reactive` | One absolute SDK path, physical axis limits, numeric channel and two nonnegative speed magnitudes in mm/s. Settles at the far endpoint with zero scalar velocity and acceleration. No return or timeout. |
| `Traversal` | A [traversal sequence](strategy-interfaces.md) and physical limits. Retains retry, timeout and periodic return rules. Ends at its common origin. |

Each reactive operation consumes the current normalized HAL input.
Exchange N sends the previously prepared command and acquires the input for
N+1. Zero brakes, negative demand retracts and positive demand advances.
Invalid, missing or stale input while running causes controlled fault braking,
including while confirming the terminal reference. A zero advance scale or
a stalled demand can prevent completion indefinitely. Only lifecycle commands
can start or resume. Program buffers, velocity commands, a global process
velocity binding and software velocity streaming are unavailable in this mode.

## Admission and handoff

The controller initializes the bus once. A private copy of the stationary
sample advances through the expected exits at setup. It retains all held
coordinates and maps geometry by machine axis name. Each path must start
exactly at its expected command. Initialization rejects a discontinuity
before worker launch. There is no synthetic realignment.

A planned entry must produce motion and at most 262,144 samples. All samples
are prepared synchronously and buffered before launch. The bound is per
entry. Memory grows with total sample count and geometry, and preparation
time includes compilation and planning. Each program starts with fresh
modal state. Only position passes between programs. There is no progressive
VM production, cross-entry look-ahead or blending.

Start or play activates the first entry once. Each source applies its usual
braking and feedback settlement criteria. After intermediate completion the
worker exchanges one extra stationary batch. It processes lifecycle actions
before selecting the successor, verifies the entire command and settled
feedback again and activates at most one source. A lost reference faults the
program. Reactive activation also requires the existing enabled, zero-speed
start condition. Pause at a boundary retains the completed index until
resume. Stop and fault inhibit advancement. Only the final settled source
completes the run. Prepare a new controller to replay a terminal program.

All prepared entries, including consumed streams, remain owned until worker
teardown. Handoffs use indexed dispatch and fixed machine buffers. The
worker never invokes the compatibility callback, plans, serializes or locks
an observer snapshot. The [boundary tests](../../crates/boundless-cnc/src/cycle/operations/tests.rs)
exercise both action opportunities, delayed feedback and report backpressure.

## Status

`Controller::operation_status()` returns an optional copy of
`OperationStatus`. It includes zero-based index, total, SDK `OperationKind`,
child state, overall execution state and any latched fault. Before start the
first entry is empty. At a boundary the child is completed while the program
is running or paused. Terminal observations retain the index.
`Controller::traversal_status()` keeps the latest started traversal until
another one starts. Before the first traversal it returns `None`.

Both use the existing report cadence. A slow reader can miss intermediate
states and two separate calls may observe different reports. The worker
coalesces sparse deltas using storage sized to the largest traversal.
A fresh traversal supersedes unpublished data from its predecessor.
The actor applies deltas and maintains the reader snapshot outside the worker.
