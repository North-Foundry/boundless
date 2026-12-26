# Future executable macros

Step 8D.4C.5B is a design boundary. The streaming step does not implement an
async macro runtime, ordered macro process effects, or EDM instructions.

## Preparation and execution

A proprietary instruction may resolve parameters, bindings and permissions
during preparation when possible. It must not publish physical effects during
lookahead. Execution begins at the actual ordered program boundary. The
macro can suspend program advancement while the CNC worker continues its
normal cyclic exchange. Motion requests use the same typed planned, reactive
and traversal sources and the existing motion ownership and settlement rules.

The following is conceptual API, not a compilable interface:

```rust,ignore
async fn execute(&self, ctx: ExecutionContext) -> Result<()> {
    ctx.write(&self.pump_enabled, true).await?;

    loop {
        let pressure = ctx.read(&self.pressure)?;
        if pressure >= self.target_pressure {
            break;
        }
        ctx.sleep(Duration::from_millis(10)).await?;
    }

    ctx.complete()
}
```

Only declared, authorized bindings may be read; writes require their own
authorization. Support atomic transactions for related state changes. Reads
at execution must observe the applicable effective values, including authorized
external writes during a macro. Preserve the actual values during pause.
Programmed state may lead execution; it cannot stand in for applied outputs
or observed machine state. Resolve and validate ahead where possible, and
apply effects in execution order at the supported boundary.

Macros may run proprietary algorithms, loops and conditions, communicate with
external services or devices outside the cyclic worker, and wait for conditions
or acknowledgements. They may request and await multiple consecutive motions,
composing planned, reactive and traversal motion. Waiting for a macro must
not block the cyclic worker.

## Terminal and lifecycle contract

Completion is explicit, terminal and nonduplicable through `ctx.complete()`.
After completion the context cannot authorize further writes or motion.
Distinguish explicit completion, error, cancellation and return without
completion. A fault terminates the macro and program according to the CNC
lifecycle; stop and fault cancel pending waits and invalidate macro capabilities.

Timeouts are optional; do not impose an arbitrary global timeout. Measure
timeouts in active execution time and suspend their clocks during pause.
Pause is cooperative at supported suspension points. Resume retains actual
state and pending work. No mechanism promises to interrupt arbitrary
noncooperative Rust code. Keep external communication and asynchronous waits
outside the cyclic worker.

No async runtime or dependency is required merely to document this boundary.
Ordered process effects, cancellation mechanics and the final public API
remain to be designed and implemented in the later step.
