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
checking disjointness and before initializing hardware for this pair.
For `MotionConfig::traversals(sequence, limits, check)` the check instead
runs after mapping the stationary bus reference and before worker startup.

Call `.scheduler(backend)` and `.cycle_timing(observer)` in either order,
or omit either. The defaults are portable scheduling and no timing observer.
Only `.build()` starts the machine. Startup chooses a statically dispatched
execution and timing path. Supply [the dialect factory](dialects.md#select-the-runtime-once)
before building planned, composite or mixed configurations with program text.
The builder replaces all previous convenience constructors.

## Local motion commands

Use the [explicit command API](../../crates/boundless-cnc/src/controller/commands.rs)
for synchronous local requests. The actor checks admission when it processes
each request, including requests from cloned controllers. An update handle
borrows the controller and can span runs. Obtaining one only confirms that
a software-controlled reactive axis is configured. Each update requires a running execution.

| Execution | Accepted explicit operations |
| --- | --- |
| Empty | Standalone reactive start or single-use traversal start. Program controllers require a loaded, selected buffer. |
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
`MotionConfig::composite`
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

Use `MotionConfig::Planned { axes: Some(ownership) }` only for direct linear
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

## Cyclic reactive control

Inside the CNC crate, choose the authority once on a newly prepared axis,
line, polyline, arc or mixed path. Bind a required numeric process channel
and a stateful law before passing the source to the worker.

```rust
let source = path.with_control(2, |value, context| {
    Ok(2. * value - 0.1 * context.feedback[1].velocity)
})?;
// After wiring the existing action channel to the worker
sender.try_send(Action::Start(()))?;
```

This example assumes a valid second machine slot. The law receives a
finite channel value and the borrowed `CycleContext` with all drives,
the same process image and configured period. Validate any supplementary
channels before using them. Return a signed scalar in path units per
second or a static fault code. Supply bounded, nonblocking code that
cannot allocate, deallocate, log, panic or perform I/O. Rust enforces
the payload type and static dispatch. The caller must verify the time
and resource bounds of the law.

Setup rejects an out-of-range channel, a bound stream or direct input,
and an already activated source. Cyclic sources accept `Start(())`.
Other sources retain `Start(f64)` and their existing policies. A composite
can start a controlled path and an independent axis with
`Start((Some(()), Some(0.5)))`. An update `Start((None, Some(-0.5)))`
changes only the peer. Existing disjointness and mechanical checks apply.

1. Exchange N sends the previous batch and reads drives and process values
   once. The owner clears stale images, settles the previous motion and
   applies the available action.
2. Only Running evaluates the law, including a valid Start or Resume and
   while holding either endpoint. The signed request drives the usual
   generator immediately during N. Zero brakes in Running.
3. Exchange N + 1 transmits the new references. The logical delay is one
   period. Physical latency also depends on sampling, scheduling, transfer,
   drive dynamics and the imposed kinematic limits.

Pause, Stop and closing override the law before evaluation. Braking uses
zero. Controller memory stays frozen throughout braking and holds outside
Running. Resume preserves that memory and geometric progress but discards
the old target. An accepted restart of the same source also reads fresh
data and retains closure memory. Prepare a new source for a new controller
state. Input alone cannot activate or reset execution.

A missing, stale or nonfinite required input latches `INVALID_INPUT`.
A nonfinite output latches `INVALID_REQUEST`. A law error retains its
static code. Each starts controlled braking immediately and faults after
settling, subject to the existing feedback timeout. An input or control
fault latched during braking takes precedence over a later settle timeout. Composite propagates
braking before the peer's next preparation. An invalid drive exchange or
mathematical failure instead terminates the worker before another batch
is sent. The direct process binding retains its separate zero-on-loss
behavior. Simulated checks do not certify physical machine safety.

## Reactive traversal sequences

Prepare all mapped paths at the same origin with the same ordered machine
IDs, stationary command batch, period and numeric demand channel. Use the
existing geometry constructors to certify each mapping and provide a
separate compatibility check for the union. Budgets, directional scales
and return speeds may vary by entry. Internal CNC setup looks like this:

```rust
let mut result = SequenceStatus::default();
let sequence = ReactiveTraversalSequence::new(
    vec![(line, first_config), (arc, second_config)],
    &mut result,
    certify_union,
)?;
```

Submit `Action::Start(())` once. The initial stationary feedback must agree
with the bound references. Each attempt follows the timed traversal rules
below. When preparation N finishes at scalar home with zero velocity and
acceleration, exchange N+1 sends that command. The source remains pending
until valid feedback meets the existing settlement tolerances. The
two-second settle timeout and coordinated fault policy still apply.
An invalid demand image during running settlement also faults the attempt.
In composition a moving independent peer cannot delay confirmation.

On confirmation the worker records the last outcome. `ReachedEnd` sets the
item flag and increments the count. `TimedOut` keeps it pending. The next
eligible item starts in that same exchange before new actions are applied.
Its first running evaluation uses the current image. At most one handoff
occurs per exchange, even when a stationary timeout lasts one tick. Only a
fresh item or a confirmed timeout at scalar rest can begin internally.
A retry resets only the attempt status and request. The generator stays at
home. No global limit applies. A permanently stalled path can retry forever.

Pause preserves order, flags and current attempt including its logical
clock through braking and hold. Resume continues that attempt. Stop and
fault inhibit further transitions and preserve confirmed flags. After the
last confirmation the sequence holds home and reports completion. A new
sequence requires fresh preparation.

Use [public sequence activation and observations](strategy-interfaces.md)
for standalone controllers. Internal fixtures can also read a borrowed
`SequenceStatus` after worker teardown. `items.len()` is
the total. Each item retains a completion flag, saturating count of accepted
attempts and latest `TraversalStatus`. `active` identifies the selected item
even when interrupted and is empty before activation and after success.
`last_outcome` records the most recent settled attempt. Inspect the active
item for a provisional outcome during a return. Feedback from a simulated
bus does not establish physical arrival.

## Timed reactive traversal

Internal CNC setup for one previously mapped path, with illustrative values
in path units per second and an integer duration:

```rust
let mut result = TraversalStatus::default();
let source = path.with_timed_traversal(TimedTraversalConfig {
    periodic: None,
    channel: 0,
    max_duration: Duration::from_millis(500),
    max_advance_velocity: 2.0,
    max_retract_velocity: 1.5,
    return_velocity: 2.5,
}, &mut result)?;
```

Pass the source to the worker or a compatible composite and activate once
with `Action::Start(())`. Use `source.traversal_status()` while holding the
source or read `result` after the worker releases its borrow. Standalone public
execution wraps each timed source in a sequence with owned observations. Only an unused
command source with a valid numerical channel can bind. The two external
scales must be finite and nonnegative. Duration and finite return speed
must be strictly positive.

* `Idle` holds until activation. `Reactive` applies the normalized external
  demand from exchange N while preparing the reference sent at N+1.
* Each successful reactive Running evaluation charges one whole logical
  period using saturating `Duration` addition, including zero, retreat and
  stationary requests. Expiry is rounded up to the first whole tick at or
  beyond the deadline. This measures operating time, independent of wall
  time, physical braking and any process duty cycle.
* After advancing, scalar `s = L, v = a = 0` wins even on the expiry tick
  (`ReachedEnd`). Otherwise expiry latches `TimedOut`. Cartesian coincidence
  cannot complete a full circle. The outcome remains fixed through return.
* `Returning` requests `-return_velocity` on the next evaluation, without
  waiting for a join. If N closes the reactive interval, N+1 sends its last
  reference and prepares the first return request for transmission at N+2.
  Forward travel can continue during jerk-limited braking. Every running
  return evaluation still validates the current normalized channel. Missing,
  stale, non-finite or out-of-range data trigger controlled fault braking.
* `Completed` requires scalar `s = v = a = 0`, possibly already true at
  timeout. The last reference is held. Execution waits for feedback settlement
  on the subsequent exchanges with the existing two-second timeout. In a
  composite only owned axes must settle. Ideal feedback does not certify
  physical position. Further starts require a fresh source.

Pause freezes phase and time starting with the evaluation accepting Pause,
including deceleration and the paused hold. Resume reconciles a terminal
endpoint reached while braking before applying the current input. A return
that stopped at home during pause checks the channel on resume before
finishing. Stop and fault inhibit progression and automatic return. Read the
CNC lifecycle alongside the retained phase and outcome to detect interruptions.

## Periodic retraction and dwell

Set the optional field on an individual timed traversal or sequence entry.
For example, the following policy could accompany a ten-second reactive
budget. Values are illustrative and use the same path units as the tracker.

```rust
periodic: Some(PeriodicRetractionConfig {
    destination: RetractionDestination::Distance(2.0),
    infeasible: InfeasibleRetractionPolicy::Fault,
    interval: Duration::from_secs(2),
    dwell: Duration::from_millis(100),
    return_velocity: 2.0,
}),
```

Choose `RetractionDestination::Origin` for the original full periodic return.
`Distance(d)` requires a finite, strictly positive scalar distance in path units.
At expiry, capture the generated scalar position s once. The nominal floor is
max(0, s − d). The trigger precedes further forward braking travel, so the
retreat from the peak can be longer than d. Reaching zero because d covers
the current progress is an ordinary geometric return.

The same mapped tracker checks the [stopping reserve](mathematics.md#temporary-lower-travel-bound).
Only `InfeasibleLowerBound` consults the configured policy. `Fault` enters
controlled stopping with `RETRACTION_INFEASIBLE`. `ReturnToOrigin` retains
the unrestricted domain and selects zero. Invalid geometry and numerical
failure always fault. A displacement lost to rounding cannot complete a
retreat. No failure discards the valid reference generated on the trigger tick.

`TraversalStatus.retraction` retains the most recent accepted trigger, nominal
target, effective target, fallback flag and dwell completion until replacement
or attempt reset. The effective coordinate records the published stationary
value on arrival, including conservative rounding. A rejected trigger has no
new accepted destination. Read the execution fault separately.

With `None`, both extra counters remain zero. A positive interval and finite
positive speed are required. Setup rejects durations whose ceiling in whole
configured periods exceeds `Duration::MAX`. Sub-period requests take one
tick. Zero dwell takes no additional tick. The original maximum budget
retains its saturating arithmetic.

1. In Running, each successful Reactive step charges `elapsed` and, when
   configured, `periodic_elapsed`. This includes negative and zero demand.
   Lifecycle and fault handling take priority. At terminal rest the endpoint
   wins, then overall timeout, then periodic expiry. Only the first two
   latch an outcome and select the final return.
2. If evaluation N expires the interval, N+1 exchanges its last reactive
   reference and prepares the first negative programmed request for N+2.
   `PeriodicReturning` follows the same path in reverse with protected
   joins and bounded braking. The external channel must stay valid through
   return, settlement and dwell, even though its direction is ignored.
3. At the selected local lower bound with zero velocity and acceleration,
   `Settling` holds
   zero demand. If evaluation H prepares this reference, H+1 is the first
   exchange that can confirm it. The usual drive tolerances, ownership
   mask in composites and two-second timeout apply. A delayed response
   consumes neither reactive time nor dwell.
4. Confirmation at exchange C permits the first dwell evaluation at C.
   For D whole dwell ticks, C through C+D−1 prepare stationary references.
   At C+D, after validating fresh input, remove the bound and resume from
   the held reference. Either direction is available. The resulting command
   is sent at C+D+1. With zero dwell this evaluation occurs at C. The first
   successful resumed step clears the temporary timers and charges one new
   reactive period. Total reactive time is preserved. The final programmed
   return always reaches the permanent origin before completing an attempt.

Pause freezes all three counters, including during braking. Manual resume
continues the interrupted phase. Stop and fault inhibit further progression.
The temporary cycle leaves attempts, flags and queue order intact. If every
interval is shorter than the time to reach the endpoint, the path can time
out repeatedly. There is no automatic rapid approach, process regulation,
pump control or generation of physical flushing signals.

## Normalized external demand

The simulated device supplies a dimensionless demand in the closed interval
[-1, 1]. Set up two finite nonnegative full-scale magnitudes in path units
per second. The fixture uses the existing internal cyclic interface.

```rust
let scale = Scale::new(2., 1.5)?;
let controlled = path.with_control(0, move |value, _| scale.velocity(value))?;
```

Send `Action::Start(())` once to authorize execution. A half-scale positive
request here gives +1 mm/s. A half-scale negative request gives -0.75 mm/s.
Zero requests controlled braking. A zero scale disables its direction.
Out-of-range demands, nonfinite values, absent channels and stale images
latch `INVALID_INPUT` and initiate controlled braking without reusing the
last demand. Subsequent samples cannot clear the fault. The ordinary
velocity stream and direct physical velocity input retain their existing
contracts. A normalized request has no lifecycle or ownership authority.

The mirror bus returns commanded positions and velocities as feedback
for that exchange. Acquisition and application occur on N. The generator
prepares the command transmitted on N + 1. If two targets initially require
the same jerk, the first visibly different command may come later. This
is distinct from the first opposite velocity and from the time to settle
at the new speed. Physical sampling, network delays, drive response,
following error and mechanical inertia are outside this model. A reversal
or a controlled stop is not a certified emergency function.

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

The planned controller selects `Clock`. Use `MotionConfig::Reactive { axis }` to bind the same worker to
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

## Coordinated reactive path preparation

The internal `ReactivePath` binds a `ReactiveLinearPath`, `ReactivePolyline` or `ReactiveCircularPath` to a configured
machine before the cyclic worker starts. It reuses the existing signed
velocity input, pause, resume, stop, fault and settling machinery. There is
no public controller selection or runtime source switch.

Path dimension is limited to the machine capacity and every path axis is
resolved by exact identifier to one machine slot. Indices need not be
contiguous and path order can differ from machine order. A setup callback
receives the resulting `AxisOwnership` to certify compatibility with the
machine mechanics and units. Disjoint ownership alone does not establish
that certification. Duplicate identifiers, unknown axes, incompatible
references and failed certification prevent construction. Unowned slots
retain their complete stationary command.

Each path tick computes one scalar reference and scatters position and
velocity into the owned slots in machine order. No storage is allocated on
that path. `PathStatus` reports moving while either scalar derivative is
nonzero, Initial or Final when stationary on the exact corresponding
position, Interior when stationary between them, and Stopped or Faulted
for terminal lifecycle states. The scalar reference is distinct from
finished feedback settling. An outward request holds at an endpoint while
execution stays Running. An inward request can depart. Only Stop or a fault
terminates it. After stop, a new activation requires the original start
and a settled machine reference. Pause and resume retain progress.

### Mixed CNC paths

Prepare one `Reactive<MappedPath>` before starting the existing worker.

```rust
let elements = [PathElement::Line(ab), PathElement::Arc(bc), PathElement::Line(cd)];
let source = ReactivePath::on_geometric_path(
    &axes, elements, &limits, period, &sample, certify_mapping,
)?;
```

The core validates the entire [sequence](motion.md#mixed-reactive-travel).
Every coordinate needs a unique machine ID and exact initial reference.
The CNC maps `moving_axes()` once to fixed slots. The caller must certify
direct millimeter coordinates, units, limits and mechanical independence
for every line and plane. The callback receives the complete ownership
and must know the program and machine. Machine IDs alone cannot prove
these properties. Composite checks disjointness and its own certification.
A future YZ arc reserves Z immediately. A constant Z can move independently
with a certified peer. Temporarily inactive owned drives receive their
current geometric holds on every evaluation.

After exchange N the worker can accept one `Action::Start(v)` and prepare
the next batch for exchange N + 1. The signed target persists across
elements. Compatible collinear lines continue. At protected joins the
incoming block ends at rest and the next tick can depart in either direction.
Pause and Resume preserve the global distance and active element. Zero
brakes in Running. Either endpoint holds without wrapping. Stop brakes
without returning home. A new activation requires scalar zero even on
a closed path. Invalid requests use coordinated fault braking. The worker
keeps the complete tracker across holds and faults and releases it after
the cyclic loop and bus shutdown.

### Finite CNC arcs

Given a settled sample, matching machine identifiers and physical limits
in geometry order, prepare the source inside the CNC crate before `drive`.

```rust
let arc = CircularArc::new(center, [0, 1], 2., 0., std::f64::consts::TAU)?;
let source = ReactivePath::on_arc(
    &axes, arc, &limits, period, &sample, certify_mapping,
)?;
```

Every declared coordinate must match the initial command. Only the two
indices from `ReactiveCircularPath::plane()` claim slots and receive writes.
For XY in XYZ, a separately certified `Composite` can move Z independently.
The resulting motion has no prescribed helical pitch. Reject scaling,
coupled transforms and unverified units or drive limits in `certify_mapping`.
The machine axis identifiers alone contain no such calibration.

The worker exchanges the previous batch at tick N, admits at most one action
and calls the core tracker once to prepare N + 1. While running, send
`Action::Start(v)` to update signed travel in mm/s. Zero brakes and holds
in Running. Pause brakes and preserves progress and target for Resume.
An invalid target brakes to a fault, including the independent peer.
A full turn holds at scalar L until retraction. Even though the command
matches the initial point, a fresh activation after Stop requires s = 0.

### Reversible CNC polylines

The internal constructor accepts contiguous, ordered lines in one axis
space. For example, inside the CNC crate, given a settled `sample`, matching
`axes`, `limits`, certified mechanical mapping and two connected lines:

```rust
let source = ReactivePath::on_polyline(
    &axes, [ab, bc], &limits, period, &sample, certify_mapping,
)?;
let (sender, actions) = crossbeam_channel::bounded(1);
sender.try_send(Action::Start(1.0))?;
// Pass source and actions to drive. After admission, the caller can send
// Action::Start(-1.0) on the same sender to retrace the programmed path.
```

The worker exchanges the previous batch, admits at most one action, then
prepares the next exchange. `Action::Start(v)` changes the command target
in Running. Zero brakes in place and leaves execution Running. A pause
brakes to settled feedback and holds the resulting segment and position.
Ordinary updates during pause are ignored and Resume uses the retained
command target. Streaming and process inputs follow their existing
authority rules. Stop brakes without returning to the origin. A fresh
start away from the original reference fails with `UNSETTLED_REFERENCE`.
A nonfinite live command latches `INVALID_REQUEST` and brakes to Faulted.
Numerical evaluation failure is terminal before the next exchange.

`active_segment()` reports the original zero-based segment. An incompatible
turn holds the arriving vertex at zero velocity and acceleration for the
rest of its tick. A later request selects the next leg or retraces the
arriving one. Endpoint holds never retire a composite child. Selection and
braking retain the [core bounds](motion.md#reversible-polylines), plus the
existing bounded machine batch work. Setup owns all geometry allocations.
The [composite test](../../crates/boundless-cnc/src/cycle/reactive/tests/polyline_stress.rs)
shows a complete worker invocation through the shared test harness.
