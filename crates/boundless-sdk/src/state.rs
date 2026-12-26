/*!
Public state schema and access contracts for extensions.

A trusted owner creates authorities and links components before handing their
bindings to extensions. Registry operations use locks and serialization and
belong outside the cyclic worker.

```
use boundless_sdk::state::{Component, Registry, StateDefinition, StateSchema};

let registry = Registry::new();
let program = registry.authority();
let mut component = Component::default();
component.declare(
    StateDefinition::new("/motion/feed", 30.0_f64)
        .unit("mm/s")
        .range(0.0, 100.0)
        .allow_read(&program)
        .allow_write(&program),
);
component.require_read_write::<f64>("/motion/feed");
let mut schema = StateSchema::default();
let id = schema.add(&program, component);
let linked = registry.link(schema).unwrap();
let feed = linked.bindings(id).unwrap().read_write::<f64>("/motion/feed").unwrap();
feed.write(45.0).unwrap();
assert_eq!(feed.read().unwrap(), 45.0);
```

A read handle cannot write:

```compile_fail
use boundless_sdk::state::ReadHandle;
let change = |handle: &ReadHandle<u32>| {
    handle.write(2);
};
```

A write handle cannot read:

```compile_fail
use boundless_sdk::state::WriteHandle;
let inspect = |handle: &WriteHandle<u32>| {
    handle.read();
};
```
*/

pub use boundless_state::{
    Access, Authority, AuthorizedTransaction, Batch, Bindings, Component, ComponentId, Error,
    ExternalView, Handle, LinkedState, Observer, Phase, ReadHandle, ReadSnapshot, ReadWriteHandle,
    Registry, StateDefinition, StateLifetime, StateSchema, Transaction, WriteHandle, WritePolicy,
};
