# Extensible instruction context: future design

This document records future decisions for instruction state and process I/O.
Step 8D.4C.1 does not implement a new state registry, permissions, linking,
process outputs or VM integration. The EDM examples are applications of the
generic contracts; see [conical orbit](conical-orbit.md) for the dialect
and strategy decisions.

## Declarations and runtime ownership

An instruction should declare its G-code parameters, required states,
provided states, state types, defaults, validation constraints, read and write
permissions, and required CNC capabilities. The runtime creates and owns the
concrete context. Standard and proprietary instructions use the same public
contracts. A declaration describes requirements and contributions; it does not
by itself initialize a value or confer access to it.

Before choosing an implementation, assess reuse of `boundless-state`, the
current runtime context, `MotionContext`, the G-code instruction schema, the VM
host registry and dependency linking, and the CNC registry. The current
[SDK host linking contract](sdk.md#host-functions-and-linking) resolves named
imports before execution; the runtime currently owns programmed position,
distance mode and modal feed through its motion context. These are existing
boundaries to evaluate, not a requirement to build a parallel registry or
linker. Keep CNC capabilities separate from instruction state values.

## Shared state and validation

Multiple instructions may explicitly declare and use the same typed state.
Examples include `edm.enabled`, `edm.feed`, `edm.max_feed`,
`edm.multi_block` and `edm.active_vector`. These names illustrate application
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

Plan generic process outputs complementary to HAL `ProcessInputs`. Example
EDM signals are `edm.mode_enabled`, `edm.motion_active`,
`edm.process_ready` and `edm.demand`. These names belong to the application;
core mathematics and the generic CNC worker must not hardcode them.
Applications configure signal mappings to bus channels. VirtualBus, EtherCAT
and other HAL adapters can supply the transport when supported.

Separate preallocated indexed cyclic access from noncyclic registry
publication and from HMI or remote communication. Resolve names and mappings
before cyclic execution. The worker must not perform string lookup, blocking
locks or allocation. Specify channel validation, ownership and failure
behavior at the appropriate boundary before enabling output writes.

Future ordered operations may include `SetProcessOutput` and
`WaitForProcessInput`. Preparation may resolve and validate them ahead of
time, but output changes and input waits take effect in actual CNC program
execution order. Look-ahead must not apply external effects early. Define
wait, timeout, stop and fault behavior when implementing the operations.
The EDM mode instruction likewise changes effective state only at its
execution boundary; it does not directly operate a discharge generator.

See [platform](platform.md) for current HAL inputs and cyclic execution, and
[strategy interfaces](strategy-interfaces.md) for public traversal configuration
and observation. Process outputs, ordered I/O operations and the complete
permission and linking system remain future work.
