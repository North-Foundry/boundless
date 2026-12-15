# boundless-state

`boundless-state` provides a domain-neutral typed registry for hierarchical
observable state. The registry stores typed Rust values; `serde_json::Value` is
used for validation, change comparison and snapshots. Handles resolve directly by registration ID.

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
# Ok::<(), boundless_state::Error>(())
```

Transactions validate every staged handle and type under one write lock, then
publish all staged values at one generation. Readers and observers therefore
see either the previous values or the complete update. Registration checks the
initial value's serializability before inserting its path. Floating point
`f32` and `f64` values must be finite, including inside nested and optional
values; invalid initial state is rejected at registration. Nullable values
such as `Option<String>` serialize to JSON null normally.

`read` returns the actual JSON value for a leaf and a nested JSON object for a
branch or `/`. A missing path is an error. Parent branches exist implicitly
when at least one leaf is registered beneath them. `read_many` accepts multiple
paths and returns their values from one consistent registry snapshot.

## Observation

Each `Observer` has its own subscriptions and bounded memory: it retains one
path per observed leaf plus a generation cursor. A global ordered index holds only the latest revision of each live leaf. `observe`
adds roots and returns a fresh snapshot of all active roots, deduplicating
overlaps. Each payload key is one effective requested root and its value is a
nested JSON snapshot (`"/"` contains the complete tree). Missing observed roots appear in `removed` and remain subscribed for future registration. `poll` returns changed
and newly registered values keyed by canonical absolute leaf path, and
`unobserve` removes roots while retaining pending changes for other roots.
Removed canonical leaf paths use `Batch::removed`, distinct from valid JSON
null values. Registry-level `poll` is a convenience observer of `/` and returns
registry-wide changes.

`Registry::remove` removes a leaf or all leaves under a branch. Observers report
each removed leaf path on their next poll. Transactions compare serialized
values before advancing versions, so a value that serializes identically does
not produce an observer change.
Handles identify one registration instance; after removal, re-registering the
same path does not make an older handle valid again. Non-finite `f32` or `f64`
values are rejected recursively, including inside optional or structured
serializable values.

## Benchmark

Run `cargo bench -p boundless-state --bench registry` to measure registration,
handle updates, changed-value batches, and 16 independent nested snapshots plus
JSON serialization at 100, 1,000, and 10,000 leaves. Each leaf holds a distinct
value. Results are elapsed-time samples from the current host and are not
historical comparisons or real-time guarantees.
