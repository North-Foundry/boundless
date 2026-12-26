# Symbolic process mapping

The HAL defines typed channels and cyclic images. The SDK describes associations
between state paths and channels. CNC resolves the associations and permissions
at startup and owns exchange and publication. State owns declarations, grants,
transactions and snapshots. Simulation implements the bus and virtual devices.

## Configure at startup

The [CNC example](../../crates/boundless-cnc/examples/process_mapping.rs) links
an application registry and passes its bindings to `ProcessMapping::builder`.
Run it with `cargo run -p boundless-cnc --example process_mapping --offline`.
The supplied registry becomes the controller registry; declare only the
application states and any explicitly requested lifecycle projection.

1. Declare named `f64`, `i64` or `bool` channels with
   `ProcessLayout::builder()`. Build a `ChannelLayout` and give it to the bus.
   Names are unique across directions. Resolve names with `input::<T>` or
   `output::<T>` during setup; handles carry a type specific index and layout ID.
2. Declare states and grants in a component, request the needed access, and
   link the schema against the registry. Pass the resulting bindings and
   registry to the mapping builder.
3. Map HAL inputs to state paths with `.input` and state paths to HAL outputs
   with `.output`. A state can feed multiple outputs. The builder rejects
   empty mappings, mixed layout IDs, duplicate input paths and duplicate slots.
4. Pass the mapping to `Controller::builder(...).process_mapping(mapping)`.
   CNC validates the bus layout, handle ownership, registry membership,
   types, lifetimes and permissions before starting the worker.

Input states require `ProcessInput` lifetime, external write eligibility,
one writer, an explicit write grant and an anytime write policy. Output
states require an authorized read and external readability, with
`Configuration` or `Runtime` lifetime. Program state is not an applied
output: preparation can run ahead of motion. Executable instructions publish
through authorized bindings at their execution fence; see
[executable instructions](executable-macros.md).

## Timing and ownership

See [process I/O measurements](process-io-results.md) for the reporting delay diagnosis,
exchange counts, scheduling tails and worker costs.

The worker starts with initialized outputs. A registry commit validates mapped
scalars and reserves one pending update per registration under the registry
write lock. All mapped updates in a transaction become visible at one
publication watermark. If any slot is busy, the whole transaction fails with
`OutputBusy`; no requested values change. A terminated consumer closes mapped
admission with `OutputClosed`. Unmapped writes retain ordinary state semantics.
Independent registrations can be pending together; there is no FIFO.

The worker samples the watermark immediately before preparing each HAL
exchange. Updates accepted after that cutoff wait for the next exchange.
Fan-out destinations use the same registration and cutoff. A successful
exchange confirms the cutoff and releases its slots directly, without actor
or reporting participation. Failed exchanges do not confirm. The worker holds
the last output between updates. Registry locks, symbolic lookup and input
transactions stay outside the worker.

`write` returns after acceptance; `write_transmitted` also waits for the
specific write version to be confirmed. Equal values still receive distinct
versions. A confirmed transmission is not physical actuation. Sequential
confirmed writes therefore use distinct successful exchanges. A busy write
fails explicitly; callers may retry when appropriate. No accepted write is
silently replaced, and no physical rollback is provided.

The worker transfers input observations through a capacity-one latest mailbox
by swapping a preallocated box with a lock-free `AtomicCell`. Three observation
frames rotate between the writer, mailbox and subscriber. An independent
worker-owned frame holds the commanded outputs. The existing transitive
`crossbeam-utils` dependency is used directly to keep these pointer swaps safe
and to reject targets with a lock fallback at compile time. A bounded channel
receive can leave a slot reserved while its consumer is descheduled.

The non-real-time subscriber parks until signalled. It has no timer, access to
hardware or authority to compute motion. It drains the final observation before
terminal status publication. It publishes validated inputs atomically and wakes the
existing instruction wake channel. Observations may coalesce; missing, stale
and invalid samples clear the corresponding state. Values rejected by state
validation become invalid. Instruction ticks also wake output waits to check
confirmation. `wait_until` evaluates the latest authorized value, including
an already matching value; it is not an edge or new-version wait. Unavailable
mapped inputs fail the read. Sampling and scheduling can miss physical
transitions.

`ProcessStatus` reports acquired and last successfully transmitted batches;
these observations can lag operational delivery. Terminal failure invalidates
inputs and retains successful transmission history. Pause continues exchanges
and input updates; instruction suspension and active time remain cooperative.
Stop or fault cancels instruction waits and revokes instruction authority;
accepted updates remain committed during pause and controlled stop. They can
still reach the device while exchanges continue. Terminal shutdown closes
admission before bus teardown. Unconfirmed versions are cancelled at closure.
An accepted `write` alone supplies no delivery receipt. Use
`write_transmitted` when continuation depends on delivery. No late confirmation
resumes a cancelled instruction. The desktop scheduler and virtual bus
provide no hard real time or physical safety guarantee.

## Lifecycle projection

`Execution::declare_code` declares and grants the controller write access to
`/cnc/execution_code`. Map it to an integer output like any other runtime
state. The actor requests the latest lifecycle state. A busy slot defers this
projection until a later observation. Brief intervening states can be skipped.
The owner can still publish its final code locally after closure without
creating a transmission receipt.
The worker acquires the projection through the same cutoff as other outputs.

| Code | Execution |
| --- | --- |
| 0 | Empty |
| 1 | Ready |
| 2 | Running |
| 3 | Pausing |
| 4 | Paused |
| 5 | Stopping |
| 6 | Stopped |
| 7 | Completed |
| 8 | Faulted |

These explicit codes do not depend on Rust enum discriminants. Pause does not
rewrite application requests. A communication fault can be observed in state
without a successful fault transmission.

## Device boundary

An adapter maps HAL slots to protocol addresses during setup. EtherCAT and
CODESYS adapters remain future work. The adapter owns protocol addressing;
the state registry remains independent of device addresses. See [simulation](simulation.md) for the
virtual device and [state schema](state-schema.md) for grants and lifetimes.

## Ownership and startup constraints

Supply a dedicated registry with unused standard CNC paths. The configuring
owner retains administration and responsibility for registry phase changes.
Use narrow bindings and keep the sole process input writers with the
publisher. A transferred mapping contains the registry itself and must be
treated as owner configuration. Do not remove linked states during execution.
Outputs must be initialized and readable at startup. Mapped slots take
precedence over the initial image, and unmapped slots retain their values.
Raw HAL images carry dimensions only. Validate typed handles against the
bus layout before using their indices. Replacing a named layout after
registering devices is rejected at initialization.

When several opaque callbacks share a virtual bus, each input slot is claimed
by its first writer until reinitialization. A second device writing that slot
fails the exchange even if the first writer reported Missing. This dynamic
check is necessary because callback write sets are unknown at startup.
The table is preallocated for multiple devices only.

The numeric lifecycle projection uses a distinct authorized write. Only use it
when the dedicated output is mapped. The process status and registry are separate observations. Read
`Controller::process_status()` on the owner side to inspect reported quality
and output batches. A cleared registry leaf is unavailable. Neither a retained
sample nor a previously successful transfer proves a live connection.
