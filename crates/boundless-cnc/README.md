# Boundless CNC

Configure a controller with the motion strategy, HAL bus and, for programmable
motion, an explicit runtime dialect. The conventional dialect is provided by
`boundless-standard` and selected by the application.

```rust
use boundless_cnc::{Configuration, Controller, Error, MotionConfig};
use boundless_runtime::Runtime;
use boundless_sim::VirtualBus;
use boundless_standard::dialects::standard;

fn create_controller(configuration: Configuration) -> Result<Controller, Error> {
    Controller::builder(configuration, VirtualBus::default(), MotionConfig::default())
        .dialect(|names| Runtime::new(names, standard))
        .build()
}
```

The runtime factory receives the ordered names of the planned axes and runs
once during setup. Partial and composite controllers receive only the axes
owned by the planned source. Mixed operation programs containing planned
entries receive every machine axis. A missing required dialect or mismatched
axis order fails configuration. A linking failure is reported as `Error::Dialect`.
Reactive motion, traversal sequences and mixed programs containing only
reactive or traversal operations require no dialect.

AUTO and MDI snapshots are tied to the controller runtime that compiled them.
A separate controller cannot install those snapshots, even with identical axis
names. Cloned handles of the same controller can share them. Mixed programs are
compiled and fully planned during setup using the selected dialect, and AUTO
and MDI planning uses the noncyclic producer. The cyclic worker only consumes
prepared motion.

## Scheduling

Pass any `CycleScheduler` to `Controller::builder(...).scheduler(...)`, or a
boxed `Box<dyn CycleScheduler>` to select the implementation at runtime. Use
`.cycle_timing(...)` to install a bounded, nonblocking observer. The controller
waits for the worker's preparation result before returning. A startup error
releases the bus before the caller receives the error. A failed runtime wait
disarms the bus and publishes `SCHEDULER_FAULT`.
