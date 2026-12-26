# State schema and access control

## Scope

`boundless-state` provides typed state declarations, dependency linking,
capability based access, validation and observation. It uses the existing
hierarchical registry as value storage. The SDK exposes the contracts through
`boundless_sdk::state::*`; direct users can import `boundless_state::*`.

The [SDK extension example](../../crates/boundless-sdk/tests/state_extensions.rs)
shows independent components using the public API. The paths in this guide are
application examples; the state crate does not define machine or instruction
variables.

## Declare state

Use canonical absolute paths such as `/motion/feed`. Segments contain ASCII
letters, digits, underscores or hyphens. A leaf cannot also be a branch.
Keep paths hierarchical when defining new application state.

`StateDefinition::new(path, value)` declares a typed initial value.
`StateDefinition::<T>::uninitialized(path)` declares a value that has not
arrived yet. Values must implement `Clone + PartialEq + Serialize + Send + Sync
+ 'static`. Use Rust types, including serializable enums, for application
contracts. JSON is the observation representation; it does not determine the
type accepted by a handle.

Use these builder methods to define the contract.

| Method | Contract |
| --- | --- |
| `.shared()` | Explicitly permit compatible declarations of the same state. Without it, the declaration is exclusive. |
| `.unit("mm")` | Describe the unit; this does not convert values. |
| `.range(min, max)` | Accept values within the inclusive bounds. |
| `.allowed([values])` | Restrict values to the supplied set. |
| `.lifetime(...)` | Set the reset category, defaulting to `Program`. |
| `.external_access(...)` | Set external visibility and write eligibility, defaulting to `Internal`. |
| `.write_policy(...)` | Restrict writes by phase, defaulting to `Anytime`. |
| `.allow_read(&authority)` / `.allow_write(&authority)` | Grant the named capability read or write access. |

Finite floating point values are required, including inside serialized values.
Invalid initial values and writes are rejected. Publish fresh values instead of
mutating shared interior state: the registry caches the JSON representation,
and interior mutation would bypass validation and observation.

## Ownership and authorities

The registry owner obtains opaque, copyable capabilities with
`registry.authority()` or `registry.external_authority()`. Capabilities belong
to that registry. Keep issuance and phase changes at the trusted owner
boundary; distribute only the capabilities or linked bindings needed by a
component. A caller cannot acquire a grant by naming itself “Controller”.

Internal authorities receive only the explicit grants in the declaration.
Declaring a value or requesting a dependency does not grant access, even to
the provider. A single authority can be used by several components that
should share permissions. Grant different authorities when their rights
should differ.

External access controls observation and eligibility for external writes:

| Access | External observation | External write |
| --- | --- | --- |
| `Internal` | No | No |
| `ReadOnly` | Yes | No |
| `WriteOnly` | No | With an explicit write grant |
| `ReadWrite` | Yes | With an explicit write grant |

An external authority can read externally readable state. External writes
require both a writable external access setting and `allow_write` for that
authority. External access does not grant internal components permission.

The owner retains the trusted registry API, including legacy administrative
operations. Restricted bindings do not provide registration, replacement,
removal, authority issuance or phase selection. Do not hand the registry to
an untrusted adapter. Rust capabilities are an API boundary for cooperating
code; they do not sandbox arbitrary code executing in the same process.

## Collect and link components

Create a `Component::default()`, add definitions with `declare`, and list
dependencies with `require_read::<T>(path)`, `require_write::<T>(path)` or
`require_read_write::<T>(path)`. These methods mutate the component and
return `()`. A requirement supplies no value and confers no permission.

Add each component to a `StateSchema::default()` using
`schema.add(&authority, component)`. Retain the returned `ComponentId` to
obtain that component's bindings after `registry.link(schema)` succeeds.
Linking resolves the collected declarations and requirements together, so a
provider may appear after its consumer. Missing dependencies, type conflicts,
incompatible declarations and insufficient access fail linking. A failed
link does not partially activate the schema.

For example, the trusted owner can share one feed between a writer and a
reader.

```rust
use boundless_state::{
    Component, Error, Registry, StateDefinition, StateSchema,
};

let registry = Registry::new();
let program = registry.authority();
let definition = StateDefinition::new("/motion/feed", 30.0_f64)
    .shared()
    .unit("mm/min")
    .range(0.0, 100.0)
    .allow_read(&program)
    .allow_write(&program);

let mut writer = Component::default();
writer.declare(definition);
writer.declare(
    StateDefinition::new("/motion/enabled", false)
        .allow_write(&program),
);
writer.require_write::<f64>("/motion/feed");
writer.require_write::<bool>("/motion/enabled");

let mut reader = Component::default();
reader.require_read::<f64>("/motion/feed");

let mut schema = StateSchema::default();
let writer_id = schema.add(&program, writer);
let reader_id = schema.add(&program, reader);
let linked = registry.link(schema)?;
let feed_writer = linked.bindings(writer_id)?.write::<f64>("/motion/feed")?;
let feed_reader = linked.bindings(reader_id)?.read::<f64>("/motion/feed")?;
let enabled = linked.bindings(writer_id)?.write::<bool>("/motion/enabled")?;
let bindings = linked.bindings(writer_id)?;
let mut tx = bindings.transaction();
tx.set(&feed_writer, 45.0)?;
tx.set(&enabled, true)?;
tx.commit()?;
assert_eq!(feed_reader.read()?, 45.0);
# Ok::<(), Error>(())
```

## Shared declarations

Multiple providers may declare the same leaf only when all declarations are
explicitly shared and compatible. The linker checks the type, initial value
or its absence, unit, lifetime, validation constraints, access settings,
write policy and grants. Compatible declarations refer to one registration
and one value. A conflict fails the whole link.
Default comparison uses typed equality. Allowed sets ignore order and
duplicates. Units match exactly. Arbitrary validation closures are unsupported.
Reset retains an immutable reference to the initial publication, shared
with the live slot until the first replacement. The legacy `Registry::register` still rejects duplicate paths.

## Typed bindings and transactions

`linked.bindings(id)` returns a reference to cloneable `Bindings`. Use
`read::<T>`, `write::<T>` or `read_write::<T>` to obtain the corresponding
handle. Bindings expose only the access requested by that component and authorized at
link time. A read handle cannot write; a write handle does not reveal the value.
A read/write handle offers `read`, `write`, `reader` and `writer`.
Handles identify a registration, not just its path. Removal or replacement
invalidates old handles; a handle from another registry cannot be used for a
transaction.

Use `bindings.transaction()` to stage several writes, as in the example above.

A staging error poisons the transaction. Staging checks typed constraints and serialization.
Commit validates the exact registration and its current phase under the
same write lock used to publish the batch. Grants are immutable for that
registration. Remove and relink to revoke them. A rejected write leaves the previous values intact. Transactions do
not provide read-modify-write isolation between staging and commit.

## Lifetimes and availability

| Lifetime | Owner use |
| --- | --- |
| `Configuration` | Settings retained across program executions. No automatic disk persistence. |
| `Program` | Program state with a declared initial value or explicit absence. Reset at the start of a new execution, not on pause or resume. |
| `Runtime` | Execution or machine state whose initialization and reset are managed explicitly. |
| `ProcessInput` | Externally supplied state. Declare it uninitialized; absence is distinct from a received zero or false. |

The trusted owner calls `linked.reset(StateLifetime::Program)` to restore
program state. All lifetimes can be explicitly reset through the same
method with the corresponding lifetime. The owner is responsible for
choosing the lifecycle boundaries; linking does not connect resets to CNC
events. A direct read of an uninitialized leaf returns
`Error::UninitializedValue`; hierarchical observation omits unavailable
leaves.

## Write phases

The owner sets the phase with `registry.set_phase(Phase::Configuration)`,
`Phase::Idle` or `Phase::Active`. A new registry starts in
`Configuration`. The setter returns a result.

| Policy | Permitted phase |
| --- | --- |
| `ConfigurationOnly` | Configuration |
| `WhileIdle` | Idle |
| `Anytime` | Any phase, subject to access and value validation |

The phase is checked when the write is applied. A transaction staged while
idle can fail at commit if the owner has since entered the active phase.
Keep phase changes with the trusted owner. `Anytime` does not grant access
to a cyclic worker or make registry operations suitable for real time.

## External observation

Use `registry.external()` for an `ExternalView`. Its `read(path)`,
`read_many(&[String])` and `observer()` apply the external access rules.
Branch and root reads filter each leaf, so they cannot reveal internal or
write only values. Direct reads of hidden or unavailable leaves report a
missing path. Uninitialized leaves are omitted from hierarchical results.

An external observer reports removals when a previously visible leaf is no
longer available. As with the trusted observer, apply removals before payload
updates when maintaining a local tree. The owner can still use the registry's
unrestricted observer for diagnostics. See the [registry guide](../../crates/boundless-state/README.md)
for snapshot and polling semantics.

The default `Observer` returned by `Registry::observer()` remains unrestricted.
The new external observer has type `Observer<true>` and cannot be converted
into an unrestricted observer.

## Errors

Handle errors as results at configuration and execution boundaries:

- `MissingDependency(path)`: no declaration supplies a required state.
- `TypeMismatch`: the requested Rust type does not match the registration.
- `ConflictingDeclaration(path)`: shared declarations disagree.
- `DuplicateExclusiveDeclaration(path)`: multiple declarations include an
  exclusive declaration.
- `AccessDenied(path)`: the authority lacks the requested permission.
- `InvalidValue(path)`: a value violates its validation contract.
- `UninitializedValue(path)`: a declared value is not available yet.
- `InvalidWritePhase(path)`: the current phase forbids the write.
- `StaleHandle` and `ForeignHandle`: a handle no longer identifies a live
  registration or belongs to a different registry.
- `TransactionAborted`: a failed stage prevents commit.

The public `Error` enum has additional variants. Downstream exhaustive
matches must account for the new cases. Legacy registration, unrestricted
reads and ordinary transactions retain their contracts. A clone obtained
from `Controller::registry()` is also administrative. Legacy registrations
are private to the owner by default in the new external view.

Legacy registry errors remain relevant for invalid paths, path conflicts and
administrative operations. A valid value that fails an application condition
is a separate instruction or strategy decision.

## Integration and review boundary

Review declarations, grants, defaults and write phases together. In
particular, review which authorities can write machine configuration and
process inputs, and whether multiple writers need arbitration. Review
external branch reads and observer removals as well as direct leaf reads.
Keep capability issuance, registry administration and phase changes in the
owner's trusted code.

The schema owner can supplement declarations with `StateSchema::allow_read`
and `allow_write` after collection. These methods apply to every provider
of the specified leaf. A grant still needs a matching requirement.
`Bindings::lifetimes` reports only requested, authorized dependencies.
The [instruction context](instruction-context.md) applies these contracts
to programmed state. The [conical orbit design](conical-orbit.md) preserves
the decisions for M2000, M2001, G2001 and both G01 implementations.

Registry operations use locks and serialize values. Resolve paths and
permissions outside the cyclic worker. A future cyclic mapping needs its own
preallocated, indexed contract and ownership rules; ordinary state handles do
not provide that contract.

## Future HAL process mapping

The state schema does not yet bind symbolic paths to cyclic channels. A future
startup mapping will validate types and permissions and resolve each path to
a typed index in the HAL process image. Multiple readers may observe a channel;
each cyclic input has one effective writer. The worker uses indices only.
Publish filtered state observations outside the worker. See
[simulation](simulation.md#future-process-mapping) for example paths.
