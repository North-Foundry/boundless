//! Policies and persistent numeric state for affine streaming.

mod policy;
mod propagation;

pub use policy::{AdaptiveWindow, FixedWindow};
pub(crate) use propagation::{IncrementalStops, Propagation};
