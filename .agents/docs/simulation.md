# Simulation

The production runtime and CNC execute programs through the HAL. `boundless-sim`
provides ideal drives and virtual process devices; it has no separate planner,
interpreter or offline controller.

Construct `VirtualBus::default().with_channels(layout).with_device(callback)`.
Use `with_layout` for raw dimensions without symbolic channels.
The callback receives the current outputs and writes typed input samples.
Use `with_observer` to record successful exchanges and `with_fault` to inject
a drive fault. Callbacks run on the bus owner and must be bounded, nonblocking
and allocation free. The [device example](../../crates/boundless-sim/examples/device.rs)
shows a simple output echo. An external producer can provide manual requests
through atomics read by the device callback.

The CNC builder accepts static process outputs with `process_outputs`.
The bus declares its layout at startup. Exchange N sends prepared commands
and outputs and receives feedback and inputs; preparation N affects exchange
N+1. Missing, invalid and stale samples cannot be used as current values.
Shutdown disables virtual drives and preserves their positions. Simulation
does not certify hardware safety.

## Buffer ownership and timing

Use `boundless_sdk::hal` or `boundless_hal`. The two `Channels` counts in
`ProcessLayout` are independent. In each direction the sum of f64 numeric,
i64 integer and bool digital slots is checked for overflow and capped at
1,048,576 to bound memory. Empty directions allocate no slots. Indices
start at zero within each type. Adapter-specific widths are converted by
the adapter. `ProcessOutputs::new` starts with zeros and false. A rejected
write leaves the previous value intact. A custom output image must match
the advertised dimensions exactly.

Before calling `Bus::exchange`, the owner calls `ProcessInputs::begin(n)`.
Every input starts Missing. Drivers must report Invalid for bad samples and
Stale for cached observations. `Sample::tagged(source, n, value)` preserves
the acquisition identity when forwarding a sensor reading. A copied scalar
cannot reveal its age by itself. A wrong batch tag is unusable. Optional
velocity demand falls back to a zero request. A required traversal input
failure triggers the established controlled fault policy.

Each `with_device` appends one callback. Assign one writer per channel.
Callbacks run in registration order. A failure prevents successful
observation of that batch. The bus does not roll back private device state.
The virtual exchange and input reset cost O(axes + input slots + numeric
outputs + device work), plus O(axes) if recording. Individual channel
operations are O(1). Trace storage scales with capacity times axis count.
The CNC hands the same input image to both composite sources without
copying its buffers into actor reports.

Pause, resume and stop preserve application requests. Mapped outputs can
change as the actor acquires new snapshots. Programmed variables can lead motion.
Execution state, the reference seen by the device at exchange N and the
returned sensor measurements are distinct. A failed transfer cannot
confirm hardware application or deactivation. The owner calls shutdown
on failure and normal teardown. No extra polling thread is involved.

## Migration

Replace the former cycle methods with `Bus::exchange`. Import VirtualBus
from boundless-sim. Replace raw indices with layout handles for symbolic mappings;
see [process mapping](process-mapping.md). The offline builder, separate virtual clock, executor
driver and paired metadata exporter have been removed. Use the
[CLI](cli.md) for programs, [exchange traces](trace-format.md) for
observation and boundless-standard examples for mathematical sampling.

## EDM signal simulator

The [EDM example](../../crates/boundless-sim/examples/edm.rs) configures manual
and automatic devices. Run `cargo run -p boundless-sim --example edm --offline`.
Build a layout, pass its typed CNC inputs to `demand_output` and
`ready_output`, then call `edm.attach(VirtualBus::default().with_channels(layout))`.
The device checks ownership against that bus before registering its callback.

The device produces demand and consent toward the CNC. Optional
`enabled_input`, `vector_input` and `execution_input` observe CNC outputs.
Obtain a control handle before moving the device. `set_demand` accepts finite
values in [-1, 1]: negative retracts, zero requests a controlled stop, and
positive advances. `set_ready` sets consent. Defaults are zero and false;
`initial` changes them. A constant manual value is fresh on each exchange.
`inject_demand` can explicitly produce missing, stale, invalid or arbitrary
samples for fault exercises. The simulator does not infer demand from axes.

A scenario is a prepared sequence of `EdmScenarioStep` values with positive
cycle counts, demand samples and consent. The last step is held indefinitely.
Scenario signals take precedence over manual controls. The device advances
by exchanges without allocating for transitions or spawning a thread. It
models signals only; it has no erosion physics or gap regulator. Consent
does not implicitly gate generic CNC motion.

See [process mapping](process-mapping.md) for state binding and publication.
