# Motion diagnostics

Boundless reports structured faults from motion infrastructure. It does not
manage general machine alarms, alarm acknowledgement, emergency stops, or
recovery policies; those belong to the integrating application.

`MotionFault` preserves a stable code, source, human-readable message, optional
primitive identity, logical execution time, structured details, and an
optional underlying cause. An attached cause implements `Error + Send + Sync + 'static`.
`FaultCode` and `FaultSource` wrap extensible
strings. Applications can create namespaced values without modifying a closed
core enumeration:

```rust
let code = FaultCode::new("com.example.motion.forbidden_target");
let source = FaultSource::new("com.example.validator");
```

`FaultDetails` stores deterministic string metadata and can also carry a
typed `AxisLimitViolation`. The built-in position validator reports
`boundless.axis.position_limit`; the details identify the axis, requested
coordinate, crossed boundary, configured bound, and declared unit. Fault
codes and sources are diagnostic labels, not dispatch mechanisms.

When a primitive or validator fails during active execution,
`ExecutionError::Faulted` and `executor.fault()` expose the fault. The error
retains its source chain. The accompanying `ExecutionStep` preserves events,
committed position, exact consumed and remaining time, and the faulted state.
The failed invocation's proposed state is not published. An explicit reset is
required before execution can start again; Boundless does not automatically
retry or recover the failed behavior.

Configuration and API errors remain distinct from faults during a running
invocation. A planning error while building a movement does not fault an
unrelated executor. An error from the active primitive, finalizer, or
validator does fault that execution.

## External validator example

The complete
[custom_validator.rs](../../crates/boundless-standard/examples/custom_validator.rs)
example returns an application-defined code and source, attaches metadata,
and checks the original committed position after rejection. Run it with:

```bash
cargo run -p boundless-standard --example custom_validator
```

Motion faults are Rust data structures. The core does not require JSON
serialization or prescribe an HMI representation. See [validation.md](validation.md)
for the automatic validation contract.

## Prepared interpolation

PreparedStep borrows active diagnostics and the retained fault. Inspect codes and details directly. Formatting, cloning and materializing a compact PrimitiveError can allocate.
See [prepared execution](prepared-execution.md) for the full contract.
