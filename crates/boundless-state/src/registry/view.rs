//! Non-administrative external snapshot and subscription access.

use super::{BTreeMap, Error, Observer, Registry, Value};

/// Public JSON view. Legacy registrations and private or write-only leaves
/// are invisible. It cannot confer write or administrative authority.
///
/// ```compile_fail
/// let view = boundless_state::Registry::new().external();
/// view.remove("/example").unwrap();
/// ```
///
/// ```compile_fail
/// let view = boundless_state::Registry::new().external();
/// view.register("/example", true).unwrap();
/// ```
///
/// ```compile_fail
/// let view = boundless_state::Registry::new().external();
/// let owner: boundless_state::Observer = view.observer();
/// ```
#[derive(Clone)]
pub struct ExternalView(pub(super) Registry);

impl ExternalView {
    /**
     * Read one public leaf or a tree containing only public leaves.
     */
    pub fn read(&self, path: &str) -> Result<Value, Error> {
        self.0.read_visible(path, true)
    }

    /**
     * Capture every requested root under a single registry read lock.
     */
    pub fn read_many(&self, paths: &[String]) -> Result<BTreeMap<String, Value>, Error> {
        self.0.read_many_visible(paths, true)
    }

    /**
     * Create an observer whose recursive snapshots and deltas stay filtered.
     */
    pub fn observer(&self) -> Observer<true> {
        Observer {
            shared: self.0.shared.clone(),
            state: Default::default(),
        }
    }
}
