//! Typed, hierarchical state with atomic updates and bounded observer state.
//!
//! Values are stored as typed Rust values and serialized once when registered
//! or staged in a transaction. The validated JSON representation is cached and
//! reused by reads, snapshots, and observer deltas; typed values remain
//! available through [`Handle::read`].
//!
//! # Immutability contract
//!
//! The registry stores each typed value and its cached JSON in a private,
//! logically immutable publication. It moves values in, exposes no references
//! or mutable access to stored values, and replaces complete publications under
//! a transaction's write lock. [`Handle::read`] clones the typed value outside
//! registry locks, and JSON reads clone the cached JSON.
//!
//! Rust cannot enforce deep immutability or deterministic serialization. A
//! value that contains interior mutability or shared handles permitted by
//! `Send + Sync` (for example `Arc<Mutex<_>>` or atomics), or whose `Serialize`
//! implementation reads mutable external state, can change after registration
//! or staging without updating the cached JSON. The typed value and JSON then
//! disagree. Callers must serialize deterministically without side effects and
//! publish every change as a fresh value through [`Transaction::set`].
//!
//! Register leaves at absolute paths such as `/motion/axes/X`; path segments
//! accept ASCII letters, digits, `_`, and `-`. Reads of branches and `/`
//! return hierarchical JSON objects. Initial observer snapshots are keyed by
//! effective requested roots, while polls contain changed values keyed by
//! canonical leaf path. JSON `null` remains an ordinary value and removals are
//! listed separately.
//!
//! Consumers own explicit [`Observer`] values; each owns its subscription set
//! and generation cursor. Polling stores no per-change queue: a slow observer
//! receives the newest state for changed paths, and
//! [`Observer::observe`] always returns a fresh snapshot of every active root.

mod registry;
mod serializer;

pub use registry::{
    Access, Authority, AuthorizedTransaction, Batch, Bindings, Component, ComponentId, Error,
    ExternalView, Handle, LinkedState, Observer, OutputReader, OutputReceipt, Phase, ReadHandle,
    ReadSnapshot, ReadWriteHandle, Registry, StateDefinition, StateLifetime, StateSchema,
    Transaction, WriteHandle, WritePolicy,
};

#[cfg(feature = "process-timing")]
static OUTPUT_OBSERVER: std::sync::OnceLock<fn(u64)> = std::sync::OnceLock::new();

/// Benchmark-only observation immediately before releasing a mapped update.
/// The observer runs under the store lock and must never reenter the registry.
#[cfg(feature = "process-timing")]
pub fn set_output_observer(observer: fn(u64)) -> Result<(), fn(u64)> {
    OUTPUT_OBSERVER.set(observer)
}
