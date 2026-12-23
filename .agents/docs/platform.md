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

Controller startup passes the selected execution by value to the cyclic worker.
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

## Controller construction

Use [`Controller::builder(machine, bus, motion)`](../../crates/boundless-cnc/src/controller/builder.rs)
to select a fixed strategy independently of machine identity, axes and limits.
Choose `MotionConfig::default()` for planned execution on every slot,
`MotionConfig::Planned { axes: Some(ownership) }` for a planned subset,
`MotionConfig::Reactive { axis }` for one velocity axis, or
`MotionConfig::composite(planned, axis, check)` for the persistent pair.
The one-time mechanical check may borrow startup data. It runs after
checking disjointness and before initializing hardware.

Call `.scheduler(backend)` and `.cycle_timing(observer)` in either order,
or omit either. The defaults are portable scheduling and no timing observer.
Only `.build()` starts the machine. Startup chooses a statically dispatched
execution and timing path. The [existing constructors](../../crates/boundless-cnc/src/controller/constructors.rs)
remain supported.

## Local motion commands

Use the [explicit command API](../../crates/boundless-cnc/src/controller/commands.rs)
for synchronous local requests. The actor checks admission when it processes
each request, including requests from cloned controllers. An update handle
borrows the controller and can span runs. Obtaining one only confirms that
a software-controlled reactive axis is configured. Each update requires a running execution.

| Execution | Accepted explicit operations |
| --- | --- |
| Empty | Standalone reactive start. Program controllers require a loaded, selected buffer. |
| Ready | Start the selected program, including any composite initial target. |
| Running | Pause, stop, and reactive updates if configured. |
| Pausing | Stop can supersede the pause. |
| Paused | Resume the retained run or stop it. |
| Stopping | Wait for settled feedback and stream retirement. |
| Stopped or Completed | Start a new run or change the program selection where supported. |
| Faulted or shut down | No further motion commands. |

Pending transitions inhibit competing starts, resumes and updates. Permanent
shutdown is available in every state. A terminal worker can disconnect
before a request arrives, returning `Unavailable` instead of `Inhibited`.

`start()` uses zero on a software-controlled reactive axis. Supply signed mm/s with
`start_with(StartInputs::reactive_velocity(value))`. The actor validates a
finite initial value before starting the producer. The worker receives the
target and any stream in one action. A planned-only controller rejects
both explicit velocity inputs and `reactive()`. During motion use
`reactive()?.set_velocity(value)`. Nonfinite live requests brake to a fault.

For compatibility, `play()` starts a selected program or resumes a pause,
`play_with_velocity` starts a composite, and `Controller::set_velocity`
also starts or restarts standalone reactive execution. Published play
availability continues to describe the compatibility command.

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
Composite startup requires a machine-specific compatibility check.
The production worker owns one execution, which can itself be a pair.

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
The existing generic worker drives one statically dispatched pair. Use
`Controller::new_composite` or `new_composite_with_scheduler_and_cycle_timing`
with planned ownership, one reactive machine index and an explicit mechanical
check. Startup verifies the disjoint groups before bus initialization.
Only planned coordinates in ascending machine order are available to the
compiler, downloads and producer. The HAL still exchanges the full batch.

Select AUTO or MDI and load a program. With software control, `start_with`
transfers one stream and one finite target together. Plain `start` uses zero.
With [process control](#cyclic-process-inputs), `start` uses the mapped channel.
Both sources activate on the same tick. The reactive axis can move while
the clock is buffering. Running `reactive()?.set_velocity(value)` updates only the reactive
child. After `pause`, `resume` restores a synchronous target, uses zero for a
revoked software stream or reads the current process channel.
A finished path holds its endpoint while a nonzero reactive target continues.
The controller completes the run when the path has completed, the target,
velocity and acceleration are zero, and feedback has settled across the
owned axes. Updates can still change the target while feedback settles.
An explicit `stop` brakes the pair and publishes Stopped after settling.
Both terminal states permit replay or a new download. A pause keeps the
same run and planned stream. A fault is terminal and cannot be reset by
loading another program.

- Start with `(Some(first), Some(second))`. The worker checks the stationary
  references and both inputs before transferring ownership. Each child
  must enter Running without a fault before either can publish. Running
  updates use `None` to leave a peer alone. A clock accepts one stream per run.
- Pause requests deceleration from running children. Resume is accepted
  after the pair has paused and reaches only paused children. Stop and
  action-channel disconnection brake all active children.
- Each active child prepares once from the same exchanged snapshot. Merge
  only finite owned commands into a fixed-size copy. A completed child
  holds its final stationary command while its peer continues. The generic
  pair requires two completed children. The production controller also
  accepts the idle reactive endpoint described above. Stop requires both
  to be inactive.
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

### Stream retirement and replay

The controller's planned and composite clocks move their stream, including
the ramp and both receivers, into a one-slot return channel after the path
settles. No receiver is cloned. The actor takes that stream at the end of
the run and drops it to disconnect a planner blocked on a full ring. The
actor cancels and joins the planner before publishing restart availability
or acknowledging stop. If the planned endpoint precedes reactive rest,
the slot can hold that single stream until the pair finishes.

The [persistent pair](../../crates/boundless-cnc/src/motion_source/composite/persistent.rs)
keeps the machine assignments, timing and HAL connection across runs.
A fresh activation resets the clock and reactive integrator, checks current
stationary references and admits both inputs together. A late velocity
update cannot reopen a finished run. Each producer has fresh channels.
Direct composite workers without a return channel retain the original
single-run contract.

Shutdown closes actor channels before joining the producer. The worker
brakes on disconnection, disables the bus and drops any remaining stream
or rejected input at teardown. A failed transfer to a full slot faults
the execution. The worker never waits for the planner to exit.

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

## Cyclic process inputs

The bus owner calls [`Bus::cycle_with_inputs`](../../crates/boundless-hal/src/bus.rs)
once per wake. A legacy adapter delegates to its existing `cycle` and returns
an empty image. An adapter with process data must capture it with the same
exchange as the axis feedback. Each `ProcessInputs` holds eight optional
numeric channels, sixteen optional digital channels and a one-based exchange
number. The counter spans pauses, stops and restarts on that bus.

1. Exchange N sends the already prepared setpoints and acquires feedback
   and process inputs. A failed transfer or invalid drive feedback takes
   the existing terminal fault path without evaluating that sample.
2. The worker accepts only the current tag. A mismatched tag yields an
   empty image for N. The adapter must leave unavailable channels empty
   and must never retag cached data as fresh.
3. After settling and lifecycle admission, each evaluated source receives
   the same immutable `CycleContext::inputs` and corresponding feedback.
   Direct callers constructing a context must supply this new field.
   Use `&ProcessInputs::default()` for an offline evaluation without inputs.
4. The first command affected by this input is transmitted at N + 1.
   This takes one logical period, typically 1 ms. Physical response also
   depends on scheduling, motion limits, communication and drive dynamics.

Use `Controller::builder(machine, bus, motion).process_velocity(2).build()?`
for reactive or composite motion. Channel 2 then owns the signed velocity
target in mm/s. Standard velocity updates, explicit initial velocities,
legacy velocity commands and software streams are inhibited. Without this
binding, process data never overrides software motion.

While running, a missing, stale or nonfinite channel requests zero on
that evaluation. The existing generator applies its limits. A fresh value
can retarget a running axis. No process value starts or resumes motion.
Pause and stop override the input. Resume and restart use the current
exchange. The planned peer continues on missing input and coordinated
completion, stopping and faults keep their existing rules.
Use `VirtualBus::default().with_process_inputs(provider)` with a bounded
function of the exchange number to simulate inputs without another thread.

## Streaming velocity input

After an acknowledged start or resume, call
`let tx = cnc.reactive()?.velocity_stream(5)?;` and move the handle to a
software producer. Call `tx.publish(signed_mm_per_second)?;` as needed.
Only one stream can claim a running interval. Clone the handle to share it.
Software streaming applies to standalone and composite axes without a process binding.

- **Publication** validates a finite velocity and replaces any unread value.
  Invalid input returns `Configuration` without refreshing the last target.
  Publishers serialize with each other outside the worker. They never wait
  for an actor or a hardware acknowledgement. Use ordinary commands for
  synchronous updates. A synchronous retarget revokes the active stream.
- **Consumption** samples one latest value during reactive evaluation.
  The [mailbox](../../crates/boundless-cnc/src/velocity_stream.rs) exchanges
  ownership of fixed slots atomically. No retry loop, writer lock or queue
  drain occurs on the cyclic thread. A racing update can wait until the
  next evaluation, be superseded, or be discarded at a transition.
- **Execution** requests zero until the first input. A consumed target
  lasts exactly the configured positive number of running evaluations,
  including the first. Five cycles at 1 ms means 5 ms of logical time.
  Scheduler stalls do not age the input in wall time. Silence or dropping
  all publishers requests zero on expiry. Motion follows ordinary velocity,
  acceleration and jerk limits. Fresh input can retarget a still-running
  source. The planned peer continues and normal composite completion applies.

Pause clears the streamed target. Resume holds zero until a new command or
stream arrives. Stop, completion, restart, fault and shutdown revoke the old
handle. A generation tag rejects even an in-flight write from a previous
run. The worker applies transitions at its existing action boundary.
Streaming cannot start, resume or prolong a completed execution.

## Single-axis reactive execution

The default controller selects `Clock`. Use `Controller::new_reactive` or
`new_reactive_with_scheduler_and_cycle_timing` to bind the same worker to
[Reactive](../../crates/boundless-cnc/src/cycle/reactive.rs) at startup.
The zero-based machine slot must be an independently driven linear axis.
Its index cannot establish mechanical independence. There is no runtime
switch or external velocity transport.

The controller starts stationary in Manual. Use `start_with` to activate a
signed target, then `reactive()?.set_velocity(value)` to change it. Each
acknowledgement follows an exchange with the new action sequence.
Use `pause` and `resume` to hold and resume, or `stop` to end the run.
Mode changes, program compilation and downloads are unavailable. Planned
controllers reject velocity requests.

The execution owns one [OnlineMotion](motion.md#online-velocity-tracking)
and a fixed command array. It starts at the selected stationary command
seeded by bus initialization and holds every other axis in machine order.
The runtime's `Limits::online_motion` uses the existing per-axis validation.

`Action::Start(velocity)` starts or retargets a running reference. The worker
admits one action after each exchange. Finite requests saturate at the velocity
limit. A zero target leaves execution running. Pause and stop override the
target with zero and inhibit updates through braking. Resume restores a synchronous target, requests zero after streaming or reads the configured process channel. Stop and pause acknowledgements require both zero reference
velocity and acceleration and settled feedback on every configured drive.
The two-second feedback timeout begins at generated rest.

Non-finite requests latch `INVALID_REQUEST` and brake before faulting.
Unsettled starts, period or axis mismatches and numerical failures terminate
before another exchange. Feedback timeout reports `SETTLE_TIMEOUT`. Invalid
drive data and bus failures retain the worker's `DRIVE_FAULT` handling.
Disabling outputs on a terminal fault does not establish physical rest.
