//! Typed, hierarchical state with atomic updates and bounded observer state.
//!
//! Values are stored as typed Rust values and serialized once when registered
//! or staged in a transaction. The validated JSON representation is cached and
//! reused by reads, snapshots, and observer deltas; typed values remain
//! available through [`Handle::read`].
//!
//! Registered values are immutable publication snapshots. Their `Serialize`
//! implementation must be deterministic and side-effect free, and callers must
//! not mutate interior-mutable fields or shared state after registration or
//! staging. Publish updates through [`Transaction::set`] with fresh values so
//! typed storage and cached JSON remain consistent.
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

pub use registry::{Batch, Error, Handle, Observer, Registry, Transaction};
