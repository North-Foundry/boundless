# Boundless CNC scheduling

Pass any `CycleScheduler` to `Controller::new_with_scheduler`, or a boxed
`Box<dyn CycleScheduler>` to select the implementation at runtime. The controller
waits for the worker's preparation result before returning. A startup error
releases the bus before the caller receives the error. A failed runtime wait
disarms the bus and publishes `SCHEDULER_FAULT`.
