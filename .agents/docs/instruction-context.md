# Programmed instruction context

[Configure a dialect](dialects.md) before compiling source. The runtime
collects a fresh `Component` per registered selector, including instructions
absent from the loaded program. Each receives a distinct internal identity.
The owner can call `RuntimeBuilder::authority` and `add_component` for
application providers, and retain their keys for `Runtime::bindings`.
Only the owner sees those keys. Add `allow_read` and `allow_write` with
a selector and a path in any order. Unknown selectors fail immediately.
The owner grants are applied after collection. The [state linker](state-schema.md)
checks declarations, types and grants in a private registry. A failed
configuration exposes neither that registry nor any partial bindings.

## Admission and observations

The compiler resolves parameters and the VM links its host import once per
program. The producer uses the selected handler's already linked grants.
The private VM context lends one `InstructionContext` draft per invocation.
No raw writers, authority tokens, transactions or administrative registry
escape through the facade. Reads see committed state, including after a
staged write. Two writes to the same leaf are an error. Rejected access,
invalid values, failed submissions and handler errors discard the draft
even when an extension ignores a failed context operation. Initial modal
hooks may configure mode and feed only.

A successful modal-only call publishes its authorized transaction before
installing the new modal fields. A movement holds the draft in the one-slot
handoff. While full, the bridge returns `WouldBlock` before invoking another
handler. The VM retains the blocked call. Successful planner admission and
commit publish the state and advance position, mode and feed exactly once.
A failed push drops the draft. A failed commit aborts preparation and drops
the private planner before servicing the new block. A previously admitted
operation keeps its own geometry and feed. There is no rollback of earlier
calls, sent commands or side effects outside this API.

## Execution boundaries

Compilation and download leave values alone. Each new producer run resets
Program values, preserves Configuration, and creates fresh modal fields.
Adjacent planned chunks in a [mixed stream](mixed-operations.md) share a
planning span and modal context.
A stateful runtime rejects overlapping producers with `RuntimeError::Busy`.
Separate machine runtimes have independent environments. Stateless runs
can proceed concurrently. A hold inside the producer gate retains the run.
Cancellation, failure and normal drain release it. Phase is Active during
preparation and Idle after release. These phases do not attest physical
machine idleness. Runtime and ProcessInput leaves can be supplied by application components.
Executable instructions use linked bindings at execution; preparation handlers
remain restricted to Program and Configuration.

`Runtime::external()` observes declared programmed values. Look-ahead can
lead physical motion. Do not infer machine position, safety permission or
output application from that view. The separate process mapping delivers mapped runtime writes at exchange
cutoffs; it does not synchronize programmed state to motion.
Executable instructions acquire current authorized values at execution and
apply ordered effects there. See [conical orbit](conical-orbit.md).

## Shared state and validation

Multiple instructions may explicitly declare and use the same typed state.
Examples include `/edm/enabled`, `/edm/feed`, `/edm/max_feed`,
`/edm/multi_block` and `/edm/active_vector`. These names illustrate application
state; they are not kernel fields. Compatible declarations explicitly marked
as shared identify one state. Reject incompatible declarations with a
structured diagnostic identifying the state and conflict. Registration order
must never decide the winner.

Distinguish declaration and initialization from a required dependency, read
permission and write permission. A dependency does not imply either access
permission. Check dependencies during configuration, linking or preparation
where possible. Report missing dependencies as errors without panicking.
Diagnostics must distinguish nonexistent state, incompatible type,
uninitialized state, invalid value and an unmet operational condition. Apply
value constraints when accepting a write and check phase dependent conditions
at the point of use when they cannot be established earlier.

## Access and authority

Support internal state, externally read only state, externally write only
state and externally readable and writable state. External exposure and
authority to write are independent decisions. Distinguish application
authorities for the program, CNC, HMI, PLC, external bus and machine
configuration. A caller cannot establish authority by passing its own label;
use capabilities or handles issued by the trusted owner. Resolve access to
the appropriate state and permitted operations at setup where possible.

Sequential writes by several authorized instructions are different from
concurrent writes by external sources. Define ownership and arbitration for
concurrent writers before exposing a writable state. Where required, enforce
type, range, ownership, freshness and execution phase constraints. A rejected
write must not change the effective value. Keep modal program state separate
from machine configuration authority and from the actual application of
physical outputs.

## Ordered process I/O

HAL provides typed `ProcessOutputs` complementary to `ProcessInputs`. Example
EDM signals are `/edm/mode_enabled`, `/edm/motion_active`,
`/edm/process_ready` and `/edm/demand`. These names belong to the application;
core mathematics and the generic CNC worker must not hardcode them.
Applications configure signal mappings to bus channels. VirtualBus, EtherCAT
and other HAL adapters can supply the transport when supported.

Separate preallocated indexed cyclic access from noncyclic registry
publication and from HMI or remote communication. Resolve names and mappings
before cyclic execution. The worker must not perform string lookup, blocking
locks or allocation. Specify channel validation, ownership and failure
behavior at the appropriate boundary before enabling output writes.

Executable instructions use context writes and waits at the execution fence.
A write commits registry state and reserves mapped output capacity; a busy
registration rejects the entire transaction. `write_transmitted` also waits
for the matching successful HAL exchange. Instruction ticks wake output waits;
input publication wakes waits through the same notification channel.
`wait_until` checks the latest valid value, not a new edge; missing, stale and
invalid mapped input reads fail. Input feedback remains separate.
The EDM mode instruction likewise changes effective state only at its
execution boundary; it does not directly operate a discharge generator.

See [platform](platform.md) for current HAL inputs and cyclic execution, and
[strategy interfaces](strategy-interfaces.md) for public traversal configuration
and observation. State is linked and authorized per instruction.
Symbolic channel mapping is available independently.

See [process mapping](process-mapping.md) for channel resolution and ownership.

The execution-time instruction contract is documented in [executable macros](executable-macros.md).
