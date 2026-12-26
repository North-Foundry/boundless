# boundless-state

`boundless-state` provides a domain-neutral typed registry for hierarchical
observable state. The registry preserves typed Rust values and caches their
validated JSON representation so each value is serialized once. Handles resolve
directly by registration ID and support typed reads through
`Handle::read(&registry)`. `Handle<T>` is invariant in `T`, so safe code cannot
change the type associated with a registration; staging relies on this static
guarantee.

## Schema and trust boundary

A registry clone grants full administrative access. Use [typed state
declarations](../../.agents/docs/state-schema.md) to link component requirements
and delegate narrower grants. Use `Registry::external()` for filtered JSON
observation. Schema operations belong outside real-time loops.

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
cached JSON and publishing under the same write lock. The retry count is
bounded, although that final comparison and lock hold scale with the compared
values, and lock acquisition remains subject to OS scheduling and is not
latency-guaranteed. Concurrent replacements use last-writer-wins semantics;
there is no read-modify-write isolation between staging and commit. Empty
transactions return without acquiring a registry lock. Readers and observers see
either the previous values or the complete update, and cached JSON clones are
rendered outside registry locks.
Floating point `f32` and `f64` values must be finite, including inside nested and
optional values; invalid values are rejected before they enter the registry.
Nullable values such as `Option<String>` serialize to JSON null normally.

Value conversion and map-key acceptance match `serde_json` with its default
features, including exact map-key formatting for finite floats, integer,
boolean, character, string, unit-variant and newtype keys, and full-width
128-bit integer map keys. Non-finite float values are rejected recursively where
`serde_json::to_value` would emit null. `i128` and `u128` values are accepted
within the `serde_json` number range
(`i64::MIN..=u64::MAX` for `i128`, `0..=u64::MAX` for `u128`). Private encodings
from the optional `serde_json` `raw_value` and `arbitrary_precision` features
are not part of this serializer's data model.

`read` returns the actual JSON value for a leaf and a nested JSON object for a
branch or `/`. A missing path is an error. Parent branches exist implicitly
when at least one leaf is registered beneath them. `read_many` accepts multiple
paths and returns their values from one consistent registry snapshot.
`Handle::read(&registry)` returns a cloned typed value snapshot without
serializing or comparing JSON.

## Immutability contract

Each registered or staged value is held in one private, logically immutable
publication with its cached JSON. The registry moves values in, exposes no
references or mutable access to stored values, clones typed reads outside its
locks, and replaces complete publications under a transaction's write lock.

Rust cannot enforce deep immutability or deterministic serialization. Types
permitted by `Send + Sync` can still contain `Arc<Mutex<_>>`, atomics or other
interior-mutable shared state, and a custom `Serialize` implementation can read
or mutate external state. Mutating such state after registration or staging
does not update cached JSON and can make typed and JSON reads disagree. Callers
must serialize deterministically without side effects and publish every change
as a fresh value through `Transaction::set`. `Handle::read` returns an owned
clone; mutating that clone is isolated only when the clone does not share
interior-mutable state with the registered value.

## Observation

Each `Observer` has its own subscriptions and bounded memory: it retains its
requested roots, one path per currently observed leaf, a generation cursor, and
reusable scratch capacity equal to the largest changed-leaf batch handled by a
single `poll`. It does not retain change history. A global ordered index holds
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

## Cyclic scalar output handoff

`Bindings::output_handoff` resolves initialized, externally readable Runtime
or Configuration states of type `bool`, `i64`, or `f64` into a single
`OutputReader` and an off-worker `OutputReceipt`. Repeated paths share one
pending slot but retain their destination indices. An empty handoff is valid.

Each ordinary authorized write, including external writes and resets, checks
all its mapped registrations under the store write lock. `Error::OutputBusy`
rejects the entire batch if any mapped slot is still pending. Independent
slots can be written separately. Every accepted mapped write receives its own
registry write ID, including writes of equal values. The store stages the
whole mapped transaction and admits it with one release operation before
updating the registry under the same write lock. Readers of registry values
therefore still observe the whole transaction. The handoff adds no heap
allocations to the commit path.

The consumer applies `initial(index)` during setup. Before each exchange it
captures `cutoff()` once and reads `pending(index, cutoff)` for every
destination. After a successful exchange it confirms that cutoff with
`confirm(cutoff)`. Failed exchanges leave pending values in place. The
worker uses only indexed scalar loads and atomic operations. The receipt's
`transmitted(index, version)` reports confirmation for an accepted write ID
of that mapped state, including older accepted writes. Initial values and
unconfirmed writes do not qualify. Receipt queries require the version of a
successful commit to the requested state; write IDs are shared across the
registry and can have gaps for that state.

Call `OutputReader::close` after the final successful confirmation. Dropping
the reader also closes admission to its mapped registrations. Closure and
mapped publication are atomically ordered. If closure wins, the commit returns
`Error::OutputClosed` without changing registry values. If publication wins,
the accepted commit completes and any unconfirmed delivery is cancelled.
Receipts retain historical successful transmissions. The owner retains a
receipt until the worker has shut down so cyclic teardown does not free the
handoff. `OutputReceipt::write_closed`
permits a validated local-only write to a mapped, uniquely owned, externally
read-only runtime integer once closed. Mapped registration removal and a new
handoff require teardown of both endpoints (including receipt clones).

## Benchmark

The crate-owned benchmarks live in `benches/performance/`:

- `registry/registry.{rs,blb}` measures layout, registration, updates,
  changed/unchanged and refresh-contention transactions, typed/JSON reads,
  observer snapshots/polls and reader/writer contention.
- `memory/memory.{rs,blb}` measures isolated allocation counts/bytes, retained
  and peak registry/observer storage, removal/drop cleanup and the
  slow-observer memory plateau.

Use the standardized Git-aware runner to generate reports and per-benchmark
logs:

```bash
cargo run --release -p boundless-benchmark -- run --crate boundless-state --benchmark registry --profile smoke
cargo run --release -p boundless-benchmark -- run --crate boundless-state --benchmark memory --profile smoke
cargo run --release -p boundless-benchmark -- compare --crate boundless-state --benchmark memory --from first --to HEAD --profile smoke
```

Direct executables remain available with
`cargo bench -p boundless-state --bench registry` and
`cargo bench -p boundless-state --bench memory`. Both use the shared
`boundless-benchmark` timing/allocation/metric primitives and declare their
measurement plans in each metric's comparability metadata. Reports are written
under the benchmark's own `logs/` directory; dirty snapshots use `.invalid`
names and are excluded from official baselines. Results are samples from the
current host and are not hard real-time guarantees.
