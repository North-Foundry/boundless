# Cyclic CNC execution

Keep the HAL batch contract independent of the standard virtual backend. The controller owns a single cyclic bus, a serialized command actor and at most one active path. Initialize stationary, preserve hold state, and disable outputs on exit. Keep parsing, compilation, allocation of planner workspaces, disk operations, logging and network serialization outside cyclic sampling. Report logical timing and actual lateness separately. The desktop example provides no physical safety or hard real-time guarantee.

`Producer` feeds logical positions through the bounded `Stream` to the
[path clock](../../crates/boundless-cnc/src/cycle/path_clock.rs), which implements
[`MotionSource`](../../crates/boundless-cnc/src/motion_source.rs). After settling
and reporting the previous exchange, the cycle admits at most one action
and evaluates the clock for the next exchange. It copies borrowed setpoints
in configured axis order. During initial buffering or a hold, `Pending`
keeps the previous positions at zero velocity. The endpoint is a command.
`Completed` means the path is drained. Execution completes only after feedback
settles. On a producer fault or underrun the clock latches the cause and
continues issuing braking commands from the reserve while moving. A stationary
fault holds position until the cycle settles or times out.

Controller startup passes the path clock by value to the cyclic worker.
The internal [`MotionExecution` contract](../../crates/boundless-cnc/src/cycle/execution.rs)
defines the start input, action handling, command preparation, settling and
status of one source. The worker owns deadlines, bus exchanges, feedback
validation and reporting. A failed exchange terminates execution immediately
and preserves the last valid feedback. A disconnected action channel requests
a controlled stop and the worker keeps exchanging until motion is inactive.

`Sample::prepare_motion` evaluates a `MotionSource` for one tick and copies
a complete command into the configured axis slots. A terminal preparation
fault disables the bus before the next exchange and reports the last
exchanged command. A source that can still brake stays in `Stopping`.

## Motion source axis ownership

`MotionSource::axis_ownership(axis_count)` declares the command slots a
source reserves at setup. [AxisOwnership](../../crates/boundless-cnc/src/motion_source/axis_ownership.rs)
uses the zero-based indices of `Configuration::axes` in HAL batch order.
The core `AxisId` belongs to a particular `AxisSpace`. Resolve any mapping
from that space to the machine before declaring ownership.

The planned clock reserves the entire machine by default. A reactive
source reserves just its configured slot. Both still receive full feedback
and return full setpoint batches. An unowned slot carries the stationary
reference for the current single-source worker. A zero target, hold or
pending sample never releases an owned slot.

Use `AxisOwnership::new` to validate a nonempty declaration and `indices()`
to visit it in machine order. `validate_disjoint` checks matching widths and
rejects conflicting writers before execution. The caller must supply one
consistent machine ordering. Disjoint bus slots can still be mechanically
coupled, for example through a shared [transmission or joint constraint](kinematics.md).
The standalone composite requires a machine-specific compatibility check.
The production worker still runs a single execution.

## Two-source composition

[`Composite<A, B>`](../../crates/boundless-cnc/src/motion_source/composite.rs)
implements `MotionSource`. At setup, supply a full batch of finite stationary
references and a one-time check of both ownership declarations. Approve only
the same machine order and mechanically independent groups that can move with
the remaining axes held. Reject unknown coupling and observation-only models.
The composite validates widths and disjointness and declares the union.

Each tick evaluates unfinished children once in declaration order with the
same feedback, period and execution state. Validate both complete batches
before changing any reference. Only declared slots contribute to the output.
Gaps keep their setup references, even when measured feedback drifts.

| Child outcome | Effect on the pair |
| --- | --- |
| Command | Copy the owned slots in machine order. |
| Pending | Keep stationary slots. Fault if the last command changed an owned position or supplied nonzero velocity. |
| Completed | Retain terminal positions, clear owned velocities and stop polling that child. |
| Fault | Latch failure and publish no batch. The first child's explicit fault wins a tie. |

A new command or a change to terminal velocity produces one full batch.
Otherwise return `Pending` while a child remains unfinished and `Completed`
once both have finished. Invalid batches fault the pair. An advanced child
cannot be rolled back, so faults prevent further evaluation.

Direct source evaluation observes only returned outcomes. A source may
latch a fault internally while continuing to emit braking commands. Use
the execution lifecycle below for coordinated braking and settling.

## Coordinated composite execution

[Composite execution](../../crates/boundless-cnc/src/motion_source/composite/execution.rs)
implements the internal `MotionExecution` contract for two compatible children.
The existing generic worker drives one statically dispatched pair. Production
startup still selects a standalone clock. Use a fresh pair for each run and
keep direct source evaluation separate from lifecycle execution.

- Start with `(Some(first), Some(second))`. The worker checks the stationary
  references and both inputs before transferring ownership. Each child
  must enter Running without a fault before either can publish. Running
  updates use `None` to leave a peer alone. A clock accepts one stream.
- Pause requests deceleration from running children. Resume is accepted
  after the pair has paused and reaches only paused children. Stop and
  action-channel disconnection brake all active children.
- Each active child prepares once from the same exchanged snapshot. Merge
  only finite owned commands into a fixed-size copy. A completed child
  holds its final stationary command while its peer continues. Completion
  requires two completed children. Stop requires both to be inactive.
  Recheck feedback across the owned union before acknowledging a pause,
  stop or completion, including an earlier endpoint that may have drifted.
  The feedback wait after generated rest is bounded to two seconds.
  Drive health checks still cover every configured slot.
- A child exposes a recoverable fault through `status()` while stopping.
  Latch the earliest code, using declaration order for a tie. Request a
  stop before the healthy peer's next preparation. Exchange both valid
  braking commands, including a peer step already prepared that tick.
  After settling, a faulted child must have a stationary command that can
  be held while the other finishes. A feedback timeout is a fault.
- A terminal action or preparation failure overrides a braking fault.
  Discard the whole staged batch and shut down the bus before any further
  exchange. A failed exchange or unhealthy drive takes precedence over
  motion faults and preserves the last valid feedback. Software shutdown
  cannot guarantee a physical stop. Independent hardware safeguards are
  required when commands or communication fail.

The worker retains a rejected input through shutdown and stops accepting
actions while braking to that fault. A composed clock retains its channel
receivers and ramp until teardown to prevent cyclic deallocation. A blocked
producer may therefore remain blocked until teardown. Compatible children
must validate resource-bearing updates before accepting them and preserve
the same bounded, allocation-free preparation and retirement rules.

For teardown, release the producer control to cancel a held generator and
let the cyclic worker close its stream receivers. Cancellation alone cannot
interrupt a full-channel send. Extra receiver clones can keep that send
blocked. Stopped and Completed describe motion state, not worker teardown.
Drop the action sender, consume or disconnect reports, and join the cyclic
worker before replacing the pair. The planner thread is detached and may
finish asynchronously. Tests observe its channel closure and release of its
cancellation gate separately from the worker join.

## Partial planned paths

Use `Controller::new_with_independent_planned_axes` only for direct linear
coordinates in millimeters that can move independently of the held axes.
The HAL names and initial positions cannot establish mechanical independence.

The controller validates the whole machine, then compiles AUTO and MDI
programs for the selected names in ascending machine order. A program
addressing an unowned axis fails compilation. Downloads must match those
names and their order. The actor gathers measured origins in the same order.
The producer checks dimensions and sends a compact prefix in fixed-size
samples. The stream and clock must agree on the exact ownership set.

The clock interpolates that prefix into the owned machine slots and retains
the existing stationary references elsewhere. Pause, stop and completion
wait for the owned drives to settle. The worker continues to check drive
health and publish feedback for every machine slot.

## Single-axis reactive execution

The internal [Reactive execution](../../crates/boundless-cnc/src/cycle/reactive.rs)
can be supplied to the same worker at construction. Controller startup still
selects `Clock`. There is no runtime switch or external request interface.
The execution owns one [OnlineMotion](motion.md#online-velocity-tracking)
and a fixed command array. It starts at the selected stationary command
seeded by bus initialization and holds every other axis in machine order.
The runtime's `Limits::online_motion` uses the existing per-axis validation.

`Action::Start(velocity)` starts or retargets a running reference. The worker
admits one action after each exchange. Finite requests saturate at the velocity
limit. A zero target leaves execution running. Pause and stop override the
target with zero and inhibit updates through braking. Resume restores the
retained target. Stop and pause acknowledgements require both zero reference
velocity and acceleration and settled feedback on every configured drive.
The two-second feedback timeout begins at generated rest.

Non-finite requests latch `INVALID_REQUEST` and brake before faulting.
Unsettled starts, period or axis mismatches and numerical failures terminate
before another exchange. Feedback timeout reports `SETTLE_TIMEOUT`. Invalid
drive data and bus failures retain the worker's `DRIVE_FAULT` handling.
Disabling outputs on a terminal fault does not establish physical rest.
