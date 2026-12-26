# G-code dialects and machine configuration

A dialect chooses instruction implementations. Kinematics describes the
mechanism. The application supplies both independently, together with the
HAL bus, axis names and order, motion limits, process settings and I/O
mapping. Validate each at configuration time. A manufacturer can supply
its own dialect, kinematic model and bus. General kinematic mapping into
the controller and synchronized process I/O remain separate work.

## Compose a dialect

The [complete proprietary example](../../crates/boundless-runtime/examples/proprietary.rs)
uses only SDK and runtime imports. Run it with
`cargo run -p boundless-runtime --example proprietary`. It declares an M42
with a required decimal P, publishes a bounded recipe level, and demonstrates
the difference between a writer request and the owner's grant.

1. Implement `Instruction<InstructionContext>`. Build an `InstructionDefinition`
   with the selector, parameter kinds, groups, execution priority and modal
   rules. `validate` can reject resolved arguments with a static code and a
   source span. For instance, conventional G01 validates its own F word.
2. Use `declare_states` to contribute definitions and requirements to the
   supplied `Component`. The handler gets no authority during collection.
3. In `execute`, read validated `Arguments` and use `context.read::<T>(path)`
   and `context.write(path, value)`. Import `motion_context::MotionContext`
   for programmed coordinates, mode, feed and linear submission.
4. Compose with `Dialect::builder(name).instruction(handler).build()`.
   The compiler and standalone interpreter resolve the same definitions.
   State linking and transactional preparation belong to the runtime.
   Direct users of the generic interpreter supply and initialize their own
   context and have no automatic runtime services.

The official `boundless_standard::dialects::standard` factory accepts an
`AxisSpace`. The other factories take a programmable coordinate mapping
and optionally an initial distance mode. Extend an existing dialect by
consuming it with `into_builder()`. Append new selectors with `instruction`
and use `replace` for one existing selector. Building again checks modal
groups, initial selections, collisions and ambiguity. Replacement of an
unknown selector fails. No live controller can change its dialect.

```rust
use boundless_runtime::{InstructionContext, Runtime};
use boundless_standard::{dialects::standard, gcode::G90};

let runtime = Runtime::new(&["X".into()], |axes| {
    standard::<InstructionContext>(axes)?
        .into_builder()
        .replace(G90::new()?)
        .build()
})?;
let program = runtime.compile("G90 G01 X1 F60")?;
# let _ = program;
# Ok::<(), Box<dyn std::error::Error>>(())
```

See the [replacement test](../../crates/boundless-runtime/tests/custom_dialect.rs)
for a replacement with different behavior. The [instruction context](instruction-context.md)
describes the full link, authorization and admission sequence.

## Select the runtime once

`Runtime::new(names, factory)` links immediately without owner grants.
For stateful handlers, use `Runtime::builder(names, factory)`, configure
the grants and application providers, then return `builder.link()`.
Compilation uses `runtime.compile(source)`. Setup failures identify invalid
axes, schema errors, missing grant targets, state conflicts or unsupported
dynamic dependencies. Runtime diagnostics retain the instruction's static
code and one-based source location. Setup errors have no source word.

The CNC builder invokes its `dialect` closure once with the planned axis
names in machine order. A failed link prevents startup. Both AUTO and MDI
use the instance that compiled their snapshots. Another controller cannot
download those snapshots, even if its axis names are identical.

```rust
use boundless_cnc::{Configuration, Controller, MotionConfig};
use boundless_runtime::Runtime;
use boundless_sim::VirtualBus;
use boundless_standard::dialects::standard;

fn machine(config: Configuration) -> Result<Controller, boundless_cnc::Error> {
    Controller::builder(config, VirtualBus::default(), MotionConfig::default())
        .dialect(|names| Runtime::new(names, standard))
        .build()
}
```

[VirtualBus integration tests](../../crates/boundless-cnc/tests/dialects.rs)
exercise both conventional and manufacturer dialects, including mixed
preparation. Reactive and traversal-only configurations need no G-code.

## API migration

- Replace free runtime `compile` with an explicitly linked `Runtime`.
- Replace `Controller::new*` constructors with `Controller::builder`,
  a `MotionConfig`, optional scheduler and timing observer, and `dialect`
  for programs. Handle `Error::Dialect` and runtime state or busy errors.
- Use `boundless_standard::gcode` for conventional handlers and
  `boundless_standard::dialects` for factories. Motion capability types
  live in `boundless_sdk::motion_context`. The primitives crate keeps
  reusable planning, profiles, streaming policies and timed primitives. Import
  `VirtualBus` from `boundless_sim`.
- Use static codes with `InstructionError::new`. Handle the new schema
  and resolution variants. Invalid conventional F now fails during
  resolution with `InstructionValidation` at the F word, including for
  direct users of the interpreter.
