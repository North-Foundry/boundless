//! Typed, hierarchical state with atomic updates and bounded observer state.
//!
//! Values remain typed in the registry and become JSON only when read or
//! published. Register leaves at absolute paths such as `/motion/axes/X`; path
//! segments accept ASCII letters, digits, `_`, and `-`. Reads of branches and
//! `/` return hierarchical JSON objects. Initial observer snapshots are nested
//! under their requested roots, while polls contain changed values keyed by
//! canonical leaf path. JSON `null` remains an ordinary value and removals are
//! listed separately.
//!
//! Each [`Observer`] owns its subscription set and last-seen versions. Polling
//! stores no per-change queue: a slow observer receives the newest state for
//! changed paths, and [`Observer::observe`] always returns a fresh snapshot of
//! every active root.

mod registry;
mod serializer;

pub use registry::{Batch, Error, Handle, Observer, Registry, Transaction};
