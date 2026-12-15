# boundless-state

`boundless-state` provides a domain-neutral typed registry for hierarchical
observable state. The registry preserves typed Rust values and caches their
validated JSON representation so each value is serialized once. Handles resolve
directly by registration ID and support typed reads through
`Handle::read(&registry)`.

## Registry and transactions

Register serializable values at canonical absolute paths. Segments contain only
ASCII letters, digits, `_`, or `-`; `/` is reserved for root reads and
observations. Duplicate leaves and leaf/branch conflicts return errors.

```rust
use boundless_state::Registry;

let state = Registry::new();
let enabled = state.register("/machine/enabled", false)?;
let target = state.register("/motion/target", 0.0_f64)?;

let mut update = state.transaction();
update.set(&enabled, true)?;
update.set(&target, 12.5)?;
update.commit()?;
assert_eq!(state.read("/machine")?["enabled"], true);
assert!(enabled.read(&state)?);
# Ok::<(), boundless_state::Error>(())
```

Registration and transaction staging serialize and validate values once outside
registry locks. Commit validates publication identity under one write lock and
publishes every value at one generation. One outside-lock comparison refresh
handles a concurrent update; persistent contention falls back to comparing
cached JSON and publishing under the same write lock, so commit retries are
bounded. Readers and observers see either the previous values or the complete
update, and cached JSON clones are rendered outside registry locks. Floating
point `f32` and `f64` values must be finite, including inside nested and
optional values; invalid values are rejected before they enter the registry.
Nullable values such as `Option<String>` serialize to JSON null normally.

`read` returns the actual JSON value for a leaf and a nested JSON object for a
branch or `/`. A missing path is an error. Parent branches exist implicitly
when at least one leaf is registered beneath them. `read_many` accepts multiple
paths and returns their values from one consistent registry snapshot.
`Handle::read(&registry)` returns a cloned typed value snapshot without
serializing or comparing JSON.

## Immutability contract

Registered and staged values are immutable publication snapshots. `Serialize`
must be deterministic and side-effect free, and callers must not mutate
interior-mutable fields or state shared through `Arc` after registration or
staging. Such mutations would not update the cached JSON and could make typed
reads and JSON reads disagree. Publish every change by staging a fresh value
through `Transaction::set`. Returning a clone from `Handle::read` does not
allow mutation of the published snapshot; mutating a clone only changes that
clone unless the value itself contains shared mutable state, which is outside
the contract.

## Observation

Each `Observer` has its own subscriptions and bounded memory: it retains one
path per observed leaf plus a generation cursor. A global ordered index holds
only the latest revision of each live leaf. Consumers create and own explicit
observers; there is no registry-wide default observer or `Registry::poll`.
`observe` adds roots and returns a fresh snapshot of all active roots,
deduplicating overlaps into effective top-level roots. Each payload key is one
effective requested root and its value is a nested JSON snapshot (`"/"`
contains the complete tree). Missing observed roots appear in `removed` and
remain subscribed for future registration. `poll` returns changed and newly
registered values keyed by canonical absolute leaf path, and `unobserve`
removes the exact requested roots while retaining pending changes for other
active roots. Removed canonical leaf paths use `Batch::removed`, distinct from
valid JSON null values.

`Registry::remove` removes a leaf or all leaves under a branch. Observers report
each previously observed removed leaf path on their next poll, including
leaf-to-branch and branch-to-leaf replacements. Applying a replacement batch
requires removals before payload updates. Transactions compare cached JSON
before advancing versions, so a value that serializes identically does not
produce an observer change while still replacing typed storage.
Handles identify one registration instance; after removal, re-registering the
same path does not make an older handle valid again. Non-finite `f32` or `f64`
values are rejected recursively, including inside optional or structured
serializable values.

## Benchmark

Run `cargo bench -p boundless-state --bench registry` to measure registration,
handle updates, changed-value batches, independent snapshot materialization,
transaction throughput for scalar and structured values, subtree reads,
observer polling, live heap consumption, and concurrent reader/writer
contention. Results are elapsed-time samples from the current host and are not
historical comparisons or real-time guarantees.
