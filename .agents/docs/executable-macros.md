# Executable instructions

Step 8D.4C.5B adds single-use executable instructions alongside prepared
instructions. A dialect can defer an `ExecutableInstruction` through
`InstructionContext::defer`; preparation resolves the instruction and its
declared bindings without applying effects. Prepared G01 and modal changes
continue to use the existing planner. Executable G and M selectors use the
same contract. The runtime manages the program, CNC orders execution, and the
cyclic worker continues motion control and HAL exchange without polling
application futures.

## Public examples

The public API examples are executable integration tests in
[executable.rs](../../crates/boundless-cnc/tests/executable.rs): `a_bit`
publishes a mapped bit, `b_pressure` waits for feedback while subsequent
moves are prepared, `c_reference` changes a reference across two barriers,
and `d_compound` composes planned, reactive and traversal motion in a G
instruction. The same file includes selector registration and state
declarations. See [lifecycle examples](../../crates/boundless-cnc/tests/executable_lifecycle.rs)
and [stream stress](../../crates/boundless-cnc/tests/executable_stress.rs)
for cancellation, permissions and bounded streaming.

Run the examples with
`cargo test -p boundless-cnc --test executable --release`.
The stress test includes an ignored million-cycle case; run it with
`cargo test -p boundless-cnc --test executable_stress --release -- --ignored`.

## Planning and execution

`ExecutableInstruction::planning` defaults to `PlanningPolicy::Barrier`.
Preparation stops at the instruction until it completes, then resumes from
the updated context. A later barrier can stop it again. With `Continue`,
the producer may prepare subsequent work within bounded queues. The execution
fence still requires settlement before the instruction and prevents later
motion from starting before completion. Prepared work is retained; there is no
blending through the fence. The developer chooses the policy explicitly.
Continue permits writes to Runtime state only and forbids motion requests;
it cannot change planning resources through the context. The contract does not
control effects that proprietary code performs through external channels.

## Execution context and effects

`ExecutionContext` exposes only linked, declared read and write bindings.
Reads check process input quality when mapped; missing, stale and invalid
samples fail. `write` publishes a registry update; `transaction` stages
authorized values and commits them atomically in one generation. A failed
stage aborts the transaction. `write_transmitted` publishes once and waits
for successful HAL exchange of the corresponding version. The atomic commit
returns the update version; an older transmission cannot satisfy the wait.
A pending mapped write cannot be superseded: a second write to its
registration fails while it is busy. The wait requires a process mapping.
Transmission is distinct from physical feedback: use
`wait_until` or read a separate input for device confirmation. Publication,
snapshot acquisition and exchange can occur at different times.

`wait_until` evaluates the supplied predicate on active polls. `sleep`
uses active logical time, and `timeout` optionally limits active execution
time; the default is no timeout. The host polls waits on logical ticks and process notifications.
Pause suspends cooperative waits and active time, preserves effects and
prepared work, and continues HAL exchange. Resume continues the same
invocation. Stop or fault revokes the instance, cancels waits and motion
requests, and uses the existing CNC controlled stop. It does not undo
published outputs or guarantee a physical safe state.

`ctx.complete()` consumes the context and returns an opaque
`InstructionCompletion`. The host accepts the token only for the active
instance and once through the returned value. Errors, cancellation and
caught panics fault or terminate execution rather than acknowledge success.
A successful return requires the token. Late tokens cannot resume a
cancelled or different invocation. Arbitrary Rust code cannot be forcibly
interrupted: extensions must cooperate and keep their own blocking work
bounded. The worker does not execute this code.

## Motion and limits

A Barrier instruction can await consecutive `ctx.motion` calls using
`MotionOperation::Planned`, `Reactive` or `Traversal`. Each child settles
through the existing executor before the next request or program continuation.
Children are motion operations only: they cannot invoke executable
instructions recursively. Ownership, faults and cancellation remain with
the CNC. Planning resumes after settlement with the resulting position.

The host mixed stream uses `OperationStream` with an exact-size, sendable
iterator. Its length is operation count metadata; traversal capacity reserves
space for a single traversal, not the entire program. Queue capacity and
planner windows bound buffering. Iterator calls must return promptly.
The cyclic path consumes prepared representations and performs HAL exchange;
registry access, future polling and resource reclamation stay outside it.
These software contracts do not certify functional safety or hard real time.

## Host and admission

Register the selector with `Instruction::executable() == true` and defer
exactly one task. The selector captures arguments during preparation.
Dynamic reads and modal or geometric edits belong outside this preparation
callback. The ordered host is a planned entry in `MotionConfig::operations`
or `MotionConfig::stream`. Plain planning sessions without an ordered host
reject executable selectors. One such entry may contain several instruction
fences and any number of sequential children. These share the outer index.
`OperationKind::Instruction` identifies the fence to observers.

The mixed producer starts one dedicated cooperative executor lazily.
Coalesced cycle notifications drive polling, including futures supplied by
extensions. A blocking poll can delay that executor indefinitely. Cancellation
revokes its route and the CNC does not join that poll on the lifecycle actor.
A transaction checks cancellation under the store lock at admission. Already
admitted updates may become visible after a stop request. No outputs roll back.
A timeout counts active logical cycles including child motion and can request
controlled braking independently of polling. The SDK directly references the
existing workspace serde dependency for typed registry writes. No separate
async runtime or cyclic serialization is involved.
