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

The worker receives the initial output batch for exchange 1. After exchange N
it prepares the available batch for N+1. A successful exchange confirms
transmission only; device feedback is a separate signal. A failed exchange
cannot confirm the batch or publish partial input data.

One preallocated frame travels with an existing actor report and returns
through a bounded slot. Reports occur on lifecycle changes or at the normal
approximately 10 ms cadence; a busy report path can delay delivery. The worker
keeps the previous output while the frame is away. This mapping therefore does
not promise a one-cycle registry-to-device latency.

The actor handles the ordinary report first, then publishes input values in a
separate authorized transaction. Missing, stale and invalid samples clear
the corresponding state rather than becoming zero. A value rejected by
state validation becomes invalid. The actor captures all mapped outputs from
one registry snapshot and returns the frame. Concurrent changes after that
snapshot await a later report. Registry locks, serialization and path lookup
stay outside the worker. On terminal failure inputs are invalidated; the last
successful transmission remains historical.

`ProcessStatus` distinguishes acquired outputs, their target exchange, and
the last successfully transmitted batch. Requested registry values may already
be newer. None of these observations confirms physical actuation. The cyclic
path uses resolved indices and preallocated storage; the desktop scheduler and
virtual bus provide no hard real time or physical safety guarantee.

## Lifecycle projection

`Execution::declare_code` declares and grants the controller write access to
`/cnc/execution_code`. Map it to an integer output like any other runtime
state. The actor publishes the code with the ordinary lifecycle observation;
the output is acquired through the same snapshot as other outputs. Brief
states can be skipped between acquisitions.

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

The numeric lifecycle projection is published immediately after the normal
CNC transaction in a distinct write. Only use it when the dedicated output
is mapped. The process status and registry are separate observations. Read
`Controller::process_status()` on the owner side to inspect reported quality
and output batches. A cleared registry leaf is unavailable. Neither a retained
sample nor a previously successful transfer proves a live connection.
