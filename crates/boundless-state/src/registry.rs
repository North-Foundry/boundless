mod capabilities;
mod definition;
mod linking;
mod output;
mod view;

pub use capabilities::{
    AuthorizedTransaction, ReadHandle, ReadSnapshot, ReadWriteHandle, WriteHandle,
};
pub use definition::{Access, Authority, Phase, StateDefinition, StateLifetime, WritePolicy};
pub use linking::{Bindings, Component, ComponentId, LinkedState, StateSchema};
pub use output::{OutputReader, OutputReceipt};
pub use view::ExternalView;

use serde::Serialize;
use serde_json::Value;
use std::any::Any;
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::marker::PhantomData;
use std::ops::Bound;
use std::sync::{Arc, Mutex, RwLock, Weak};
use thiserror::Error as ThisError;

struct Entry {
    update_id: u64,
    publication: Arc<dyn Publication>,
    version: u64,
    path: Arc<str>,
}

impl Entry {
    /**
     * Filter before materializing snapshots, poll payloads or removal cursors.
     */
    fn visible(&self, external: bool) -> bool {
        self.publication.access().is_some_and(|access| {
            !external || matches!(access, Access::ReadOnly | Access::ReadWrite)
        })
    }
}

// This sentinel is never published. A real JSON null is an initialized value.
struct Unavailable {
    policy: WritePolicy,
}
impl Publication for Unavailable {
    /**
     * Clearing a measurement must honor the original write policy.
     */
    fn policy(&self) -> WritePolicy {
        self.policy
    }
    /**
     * Unavailable values are absent from all observation views.
     */
    fn access(&self) -> Option<Access> {
        None
    }

    /**
     * Provide a placeholder only for the transaction's preliminary comparison.
     */
    fn json(&self) -> &Value {
        &Value::Null
    }
    /**
     * Identify the absence of a typed value independently of serialization.
     */
    fn as_any(&self) -> &dyn Any {
        self
    }
}

trait Publication: Send + Sync {
    /**
     * Legacy values have no public read grant. Only unavailable leaves
     * return None, independently of their JSON projection.
     */
    fn access(&self) -> Option<Access> {
        Some(Access::Internal)
    }
    /**
     * Legacy writes have no phase constraint.
     */
    fn policy(&self) -> WritePolicy {
        WritePolicy::Anytime
    }

    fn json(&self) -> &Value;
    fn as_any(&self) -> &dyn Any;
}

/// Immutable published state storing the typed value and its cached JSON together.
struct ValueEntry<T> {
    value: T,
    json: Value,
}

impl<T: Send + Sync + 'static> Publication for ValueEntry<T> {
    fn json(&self) -> &Value {
        &self.json
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

// Keep the cost of schema metadata off ordinary registrations. Both the
// default and updates use the same typed payload and one Arc allocation.
struct SchemaValue<T> {
    entry: ValueEntry<T>,
    access: Access,
    policy: WritePolicy,
}

impl<T: Send + Sync + 'static> Publication for SchemaValue<T> {
    /**
     * Expose the immutable visibility chosen by the trusted linker.
     */
    fn access(&self) -> Option<Access> {
        Some(self.access)
    }
    /**
     * Each proposed write carries its registration's immutable policy.
     */
    fn policy(&self) -> WritePolicy {
        self.policy
    }
    /**
     * Reuse the cached validated projection.
     */
    fn json(&self) -> &Value {
        self.entry.json()
    }
    /**
     * Preserve the same typed read implementation as ordinary handles.
     */
    fn as_any(&self) -> &dyn Any {
        &self.entry
    }
}

#[derive(Default)]
struct Store {
    // Equal writes still identify separate process requests.
    update_id: u64,
    output: Weak<output::Handoff>,
    phase: Phase,
    entries: BTreeMap<Arc<str>, u64>,
    by_id: HashMap<u64, Entry>,
    // Exactly one latest revision per live leaf, independent of observer speed.
    revisions: BTreeSet<(u64, u64)>,
    topology: u64,
    generation: u64,
}

impl Store {
    /**
     * Install a prevalidated leaf in the current topology generation.
     */
    fn insert(&mut self, id: u64, path: Arc<str>, publication: Arc<dyn Publication>) {
        let version = self.generation;
        self.entries.insert(path.clone(), id);
        self.revisions.insert((version, id));
        self.by_id.insert(
            id,
            Entry {
                update_id: 0,
                publication,
                path,
                version,
            },
        );
    }
}

struct Shared {
    id: u64,
    store: RwLock<Store>,
}

/**
 * Issue distinct registry, registration, authority and component identities.
 */
fn next_id() -> u64 {
    NEXT_ID.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

static NEXT_ID: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);

/**
 * Construct a stale-handle error on cold validation paths.
 */
#[cold]
#[inline(never)]
fn stale_path(path: &str) -> Error {
    Error::StaleHandle(path.to_owned())
}

#[cfg(test)]
thread_local! {
    static AFTER_REFRESH_HOOK: std::cell::RefCell<Option<Box<dyn FnMut()>>> =
        std::cell::RefCell::new(None);
}

/**
 * Install a one-shot callback after a contention refresh on the current test thread.
 */
#[cfg(test)]
fn set_after_refresh_hook(hook: impl FnMut() + 'static) {
    AFTER_REFRESH_HOOK.with(|slot| *slot.borrow_mut() = Some(Box::new(hook)));
}

/**
 * Run and remove the current test thread's post-refresh contention hook.
 */
#[cfg(test)]
fn run_after_refresh_hook() {
    let hook = AFTER_REFRESH_HOOK.with(|slot| slot.borrow_mut().take());
    if let Some(mut hook) = hook {
        hook();
    }
}

/// Errors returned by registry operations.
#[derive(Debug, ThisError)]
pub enum Error {
    /// A path is malformed or is not an absolute non-root leaf path.
    #[error("invalid state path: {0}")]
    InvalidPath(String),
    /// A leaf at this path has already been registered.
    #[error("state path is already registered: {0}")]
    DuplicatePath(String),
    /// The requested leaf and an existing branch conflict.
    #[error("state path conflicts with an existing leaf: {0}")]
    PathConflict(String),
    /// A handle belongs to a different registry.
    #[error("handle belongs to a different registry")]
    ForeignHandle,
    /// A handle refers to a removed registration or an older registration at
    /// the same path.
    #[error("handle is stale: {0}")]
    StaleHandle(String),
    /// A typed read could not match the registered value type.
    #[error("value type does not match registered state at {0}")]
    TypeMismatch(String),
    /// A requested path does not exist.
    #[error("state path does not exist: {0}")]
    MissingPath(String),
    /// A state value could not be serialized when registered or staged.
    #[error("state serialization failed: {0}")]
    Serialization(#[from] serde_json::Error),
    /// A required provider is absent from the schema.
    #[error("missing state dependency at {0}")]
    MissingDependency(String),
    /// Shared declarations disagree on a typed default, constraint or policy.
    #[error("incompatible shared state declarations at {0}")]
    ConflictingDeclaration(String),
    /// At least one duplicate declaration was exclusive.
    #[error("duplicate exclusive state declaration at {0}")]
    DuplicateExclusiveDeclaration(String),
    /// The component lacks an applicable grant or did not ask for it.
    #[error("access denied at {0}")]
    AccessDenied(String),
    /// A default, constraint or staged value failed validation.
    #[error("invalid state value at {0}")]
    InvalidValue(String),
    /// A declaration exists but has no value yet.
    #[error("uninitialized state at {0}")]
    UninitializedValue(String),
    /// The phase at commit time does not permit the write.
    #[error("invalid write phase at {0}")]
    InvalidWritePhase(String),
    /// An earlier staging error invalidated this restricted transaction.
    #[error("authorized transaction was aborted")]
    TransactionAborted,
    /// An output already has an unconfirmed update, or a handoff is already bound.
    #[error("state output is busy")]
    OutputBusy,
    /// A mapped output can no longer be delivered because the reader shut down.
    #[error("state output handoff is closed")]
    OutputClosed,
    /// The internal synchronization primitive was poisoned.
    #[error("state registry lock was poisoned")]
    Poisoned,
}

/// A typed reference to one registered leaf.
///
/// The handle is invariant in `T` so safe code cannot change the type
/// associated with a registration. Staging relies on this static guarantee.
///
/// ```compile_fail
/// use boundless_state::Handle;
///
/// fn shorten<'short, 'long: 'short>(
///     handle: Handle<&'long str>,
/// ) -> Handle<&'short str> {
///     handle
/// }
/// ```
pub struct Handle<T> {
    registry_id: u64,
    registration_id: u64,
    path: Arc<str>,
    marker: PhantomData<fn(T) -> T>,
}

impl<T> Clone for Handle<T> {
    /**
     * Clone a typed handle without cloning its registered value.
     */
    fn clone(&self) -> Self {
        Self {
            registry_id: self.registry_id,
            registration_id: self.registration_id,
            path: self.path.clone(),
            marker: PhantomData,
        }
    }
}

impl<T> Handle<T> {
    /// Return the canonical absolute path associated with this handle.
    pub fn path(&self) -> &str {
        &self.path
    }

    /**
     * Read the latest typed value registered for this handle.
     *
     * Returns an owned clone made outside the registry lock. The registry never
     * exposes references to stored values, but Rust cannot enforce deep
     * immutability: if `T` contains interior-mutable or shared state, mutating it
     * elsewhere can change later clones without updating cached JSON. Publish
     * updates through [`Transaction::set`] with a fresh value instead. New reads
     * through a stale handle fail with [`Error::StaleHandle`].
     */
    pub fn read(&self, registry: &Registry) -> Result<T, Error>
    where
        T: Clone + 'static,
    {
        if self.registry_id != registry.shared.id {
            return Err(Error::ForeignHandle);
        }
        let publication = {
            let store = registry.shared.store.read().map_err(|_| Error::Poisoned)?;
            let Some(entry) = store.by_id.get(&self.registration_id) else {
                return Err(stale_path(&self.path));
            };
            Arc::clone(&entry.publication)
        };
        publication
            .as_any()
            .downcast_ref::<ValueEntry<T>>()
            .map(|entry| entry.value.clone())
            .ok_or_else(|| {
                if publication.access().is_none() {
                    Error::UninitializedValue(self.path.to_string())
                } else {
                    Error::TypeMismatch(self.path.to_string())
                }
            })
    }
}

/// A tree of changed or freshly observed state values.
#[derive(Clone, Debug, Default, PartialEq, Serialize)]
pub struct Batch {
    /// Snapshot values keyed by effective observed root; poll deltas keyed by
    /// canonical absolute leaf path.
    pub payload: BTreeMap<String, Value>,
    /// Missing roots in a snapshot or leaf paths removed since the observer's
    /// previous publication.
    pub removed: Vec<String>,
}

/// Shared typed state registry.
#[derive(Clone)]
pub struct Registry {
    shared: Arc<Shared>,
}

impl Default for Registry {
    /**
     * Create an empty registry.
     */
    fn default() -> Self {
        Self::new()
    }
}

impl Registry {
    /**
     * Check whether both owners share the same registry storage.
     */
    pub fn same_registry(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.shared, &other.shared)
    }

    /// Create an empty registry that can be shared across threads.
    pub fn new() -> Self {
        Self {
            shared: Arc::new(Shared {
                id: next_id(),
                store: RwLock::new(Store::default()),
            }),
        }
    }

    /// Register a serializable typed value at a unique absolute leaf path.
    ///
    /// # Immutability contract
    ///
    /// Registration captures the typed value and its serialized JSON as one
    /// logically immutable publication. The API moves the value in and never
    /// exposes mutable access to it. Rust cannot enforce deep immutability or
    /// deterministic serialization, so `Serialize` must be side-effect free and
    /// callers must not mutate reachable interior-mutable state or shared state
    /// after registration; cached JSON cannot observe those mutations. Publish
    /// every change as a fresh value through [`Transaction::set`].
    pub fn register<T>(&self, path: &str, value: T) -> Result<Handle<T>, Error>
    where
        T: Serialize + Send + Sync + 'static,
    {
        validate_path(path, false)?;
        let json = crate::serializer::to_value(&value)?;
        let shared_path: Arc<str> = Arc::from(path);
        let publication: Arc<dyn Publication> = Arc::new(ValueEntry { value, json });
        {
            let mut store = self.shared.store.write().map_err(|_| Error::Poisoned)?;
            if store.entries.contains_key(path) {
                Err(Error::DuplicatePath(path.into()))
            } else if subtree_exists(&store.entries, path)
                || ancestor_leaf_exists(&store.entries, path)
            {
                Err(Error::PathConflict(path.into()))
            } else {
                store.generation += 1;
                let registration_id = next_id();
                store.topology = store.generation;
                store.insert(registration_id, shared_path.clone(), publication);
                Ok(Handle {
                    registry_id: self.shared.id,
                    registration_id,
                    path: shared_path,
                    marker: PhantomData,
                })
            }
        }
    }

    /// Start an atomic multi-leaf update transaction.
    pub fn transaction(&self) -> Transaction {
        Transaction {
            shared: self.shared.clone(),
            staged: Vec::new(),
            seen: None,
        }
    }

    /**
     * Mint a restricted view. Registry clones themselves are administrative.
     */
    pub fn external(&self) -> ExternalView {
        ExternalView(self.clone())
    }

    /// Read a leaf, branch, or root as a JSON value.
    pub fn read(&self, path: &str) -> Result<Value, Error> {
        self.read_visible(path, false)
    }

    /**
     * Capture a single snapshot with the selected visibility.
     */
    fn read_visible(&self, path: &str, external: bool) -> Result<Value, Error> {
        validate_path(path, true)?;
        let material = {
            let store = self.shared.store.read().map_err(|_| Error::Poisoned)?;
            capture_path(&store, path, external)?
        };
        let Some(material) = material else {
            return Err(Error::MissingPath(path.into()));
        };
        Ok(render_snapshot_value(path, material))
    }

    /// Read multiple leaves, branches, or the root from one consistent
    /// registry snapshot. Duplicate input paths collapse to one map entry.
    pub fn read_many(&self, paths: &[String]) -> Result<BTreeMap<String, Value>, Error> {
        self.read_many_visible(paths, false)
    }

    /**
     * Apply the same visibility to every path under one read lock.
     */
    fn read_many_visible(
        &self,
        paths: &[String],
        external: bool,
    ) -> Result<BTreeMap<String, Value>, Error> {
        for path in paths {
            validate_path(path, true)?;
        }
        let mut materials = Vec::with_capacity(paths.len());
        {
            let store = self.shared.store.read().map_err(|_| Error::Poisoned)?;
            for path in paths {
                let material = capture_path(&store, path, external)?
                    .ok_or_else(|| Error::MissingPath(path.clone()))?;
                materials.push((path, material));
            }
        }
        let mut values = BTreeMap::new();
        for (path, material) in materials {
            values.insert(path.clone(), render_snapshot_value(path, material));
        }
        Ok(values)
    }

    /// Remove a registered leaf or every leaf beneath a branch path.
    pub fn remove(&self, path: &str) -> Result<(), Error> {
        validate_path(path, false)?;
        let (removed, empty_indexes) = {
            let mut store = self.shared.store.write().map_err(|_| Error::Poisoned)?;
            let mut removed = Vec::new();
            if let Some(&id) = store.entries.get(path) {
                store.check_output_removal(id)?;
                store.entries.remove(path);
                let entry = store.by_id.remove(&id).expect("registered id");
                store.revisions.remove(&(entry.version, id));
                removed.push(entry);
            } else {
                let prefix = descendant_prefix(path);
                let ids: Vec<u64> = store
                    .entries
                    .range::<str, _>((Bound::Included(prefix.as_str()), Bound::Unbounded))
                    .take_while(|(candidate, _)| candidate.starts_with(prefix.as_str()))
                    .map(|(_, id)| *id)
                    .collect();
                if ids.is_empty() {
                    return Err(Error::MissingPath(path.into()));
                }
                for &id in &ids {
                    store.check_output_removal(id)?;
                }
                removed.reserve(ids.len());
                for id in ids {
                    let entry = store.by_id.remove(&id).expect("registered id");
                    store.entries.remove(entry.path.as_ref());
                    store.revisions.remove(&(entry.version, id));
                    removed.push(entry);
                }
            }
            store.generation += 1;
            store.topology = store.generation;
            let empty_indexes = if store.entries.is_empty() {
                Some((
                    std::mem::take(&mut store.entries),
                    std::mem::take(&mut store.by_id),
                    std::mem::take(&mut store.revisions),
                ))
            } else {
                None
            };
            (removed, empty_indexes)
        };
        drop(removed);
        drop(empty_indexes);
        Ok(())
    }

    /// Create an independent observer with an empty subscription set.
    pub fn observer(&self) -> Observer {
        Observer {
            shared: self.shared.clone(),
            state: Mutex::default(),
        }
    }
}

struct Staged {
    path: Arc<str>,
    registration_id: u64,
    publication: Arc<dyn Publication>,
    expected: Option<Arc<dyn Publication>>,
    changed: bool,
}

impl Staged {
    /**
     * Borrow the publication expected from the previous validation.
     */
    fn expected(&self) -> &Arc<dyn Publication> {
        self.expected.as_ref().expect("staged expectation")
    }
}

/// A staged set of typed leaf updates committed under one write lock.
pub struct Transaction {
    shared: Arc<Shared>,
    staged: Vec<Staged>,
    // Small batches scan their short list; promotion keeps duplicate checking linear.
    seen: Option<HashSet<u64>>,
}

impl Transaction {
    /// Serialize and stage a replacement value for a handle outside registry
    /// locks, rejecting foreign handles, stale registrations, and duplicate
    /// writes before commit.
    ///
    /// The staged value becomes part of a logically immutable publication that
    /// commit publishes together with its cached JSON. Rust cannot verify deep
    /// immutability: serialize deterministically and do not mutate reachable
    /// interior-mutable or shared state before or after commit.
    pub fn set<T>(&mut self, handle: &Handle<T>, value: T) -> Result<(), Error>
    where
        T: Serialize + Send + Sync + 'static,
    {
        self.stage(handle, value, |entry| Arc::new(entry))
    }

    /**
     * Capture one checked publication. The internal wrapper selects schema
     * metadata without changing the layout of legacy registrations.
     */
    fn stage<T, V: Serialize + Send + Sync + 'static>(
        &mut self,
        handle: &Handle<T>,
        value: V,
        wrap: impl FnOnce(ValueEntry<V>) -> Arc<dyn Publication>,
    ) -> Result<(), Error> {
        if handle.registry_id != self.shared.id {
            return Err(Error::ForeignHandle);
        }
        let duplicate = match &self.seen {
            Some(seen) => seen.contains(&handle.registration_id),
            None => self
                .staged
                .iter()
                .any(|staged| staged.registration_id == handle.registration_id),
        };
        let expected = {
            let store = self.shared.store.read().map_err(|_| Error::Poisoned)?;
            let Some(entry) = store.by_id.get(&handle.registration_id) else {
                return Err(stale_path(&handle.path));
            };
            Arc::clone(&entry.publication)
        };
        if duplicate {
            return Err(Error::DuplicatePath(handle.path.to_string()));
        }
        // A Handle<T> is created only for one registration ID whose publication is
        // ValueEntry<T>; registration IDs are never reused. Safe callers therefore
        // cannot supply a mismatched staged type, so staging needs no TypeId check.
        let json = crate::serializer::to_value(&value)?;
        let changed = expected.json() != &json;
        let publication = wrap(ValueEntry { value, json });
        let registration_id = handle.registration_id;
        self.staged.push(Staged {
            path: handle.path.clone(),
            registration_id,
            publication,
            expected: Some(expected),
            changed,
        });
        match &mut self.seen {
            Some(seen) => {
                seen.insert(registration_id);
            }
            None if self.staged.len() >= 32 => {
                let mut seen = HashSet::with_capacity(self.staged.len() * 2);
                for staged in &self.staged {
                    seen.insert(staged.registration_id);
                }
                self.seen = Some(seen);
            }
            None => {}
        }
        Ok(())
    }

    /// Validate all staged handles and publish every value atomically.
    ///
    /// The uncontended path publishes directly under one write lock. If a
    /// concurrent publication changed a staged handle, one outside-lock JSON
    /// comparison refreshes expectations and the commit is attempted once more.
    /// Persistent contention falls back to comparing cached JSON and publishing
    /// under one write lock. The number of optimistic attempts is bounded;
    /// acquiring the registry `RwLock` remains subject to OS scheduling and is
    /// not latency-guaranteed.
    ///
    /// Concurrent replacements use last-writer-wins semantics. There is no
    /// read-modify-write isolation between staging and commit; use
    /// [`Registry::read_many`] when several paths must come from one snapshot.
    pub fn commit(self) -> Result<(), Error> {
        if self.staged.is_empty() {
            return Ok(());
        }
        let mut staged = self.staged;
        let mut store = self.shared.store.write().map_err(|_| Error::Poisoned)?;
        for staged_entry in &staged {
            if !Arc::ptr_eq(
                &current_entry(&store, staged_entry)?.publication,
                staged_entry.expected(),
            ) {
                drop(store);
                commit_contended(&self.shared, &mut staged)?;
                return Ok(());
            }
        }
        commit_locked(&mut store, &mut staged, None)?;
        drop(store);
        Ok(())
    }
}

/**
 * Complete a transaction after its expected publications moved concurrently.
 *
 * One outside-lock comparison refresh is attempted. If another writer wins the
 * race again, cached JSON is compared under the final write lock instead of
 * retrying again. This bounds optimistic retries; `RwLock` acquisition latency
 * remains outside this crate's guarantee.
 */
#[cold]
fn commit_contended(shared: &Shared, staged: &mut [Staged]) -> Result<(), Error> {
    refresh_staged(shared, staged)?;
    #[cfg(test)]
    run_after_refresh_hook();
    commit_after_refresh(shared, staged)
}

/**
 * Acquire the final write lock and publish values refreshed outside it.
 */
#[inline]
fn commit_after_refresh(shared: &Shared, staged: &mut [Staged]) -> Result<(), Error> {
    let mut store = shared.store.write().map_err(|_| Error::Poisoned)?;
    for staged_entry in staged.iter_mut() {
        let entry = current_entry(&store, staged_entry)?;
        if !Arc::ptr_eq(&entry.publication, staged_entry.expected()) {
            staged_entry.changed = entry.publication.json() != staged_entry.publication.json();
        }
    }
    commit_locked(&mut store, staged, None)?;
    drop(store);
    Ok(())
}

/**
 * Construct a stale-handle error on the cold validation path.
 */
#[cold]
#[inline(never)]
fn stale_handle(staged: &Staged) -> Error {
    stale_path(&staged.path)
}

/**
 * Resolve one live staged registration or report its registration as stale.
 */
#[inline(always)]
fn current_entry<'a>(store: &'a Store, staged: &Staged) -> Result<&'a Entry, Error> {
    match store.by_id.get(&staged.registration_id) {
        Some(entry) => Ok(entry),
        None => Err(stale_handle(staged)),
    }
}

/**
 * Publish all validated staged values under an existing write lock.
 */
#[inline(always)]
fn commit_locked(
    store: &mut Store,
    staged: &mut [Staged],
    closed: Option<&output::Handoff>,
) -> Result<(), Error> {
    let handoff = store.output.upgrade();
    let handoff = output::validate_commit(handoff.as_deref(), staged, closed)?;
    let version = store.update_id + 1;
    if let Some(handoff) = handoff {
        handoff.publish_batch(staged, version)?;
    }
    // Admission of mapped versions has succeeded. Registry readers cannot
    // observe the following mutations until the same write lock is released.
    store.update_id = version;
    if staged.iter().any(|staged_entry| staged_entry.changed) {
        store.generation += 1;
    }
    let generation = store.generation;
    for staged_entry in staged {
        let registration_id = staged_entry.registration_id;
        let previous_version = {
            let entry = store
                .by_id
                .get_mut(&registration_id)
                .expect("validated staged entry");
            entry.update_id = store.update_id;
            let previous_version = entry.version;
            std::mem::swap(&mut entry.publication, &mut staged_entry.publication);
            if staged_entry.changed {
                entry.version = generation;
            }
            previous_version
        };
        if staged_entry.changed {
            store.revisions.remove(&(previous_version, registration_id));
            store.revisions.insert((generation, registration_id));
        }
    }
    Ok(())
}

/**
 * Refresh staged comparison baselines after a concurrent publication changed.
 */
fn refresh_staged(shared: &Shared, staged: &mut [Staged]) -> Result<(), Error> {
    for staged_entry in staged.iter_mut() {
        staged_entry.expected = None;
    }
    {
        let store = shared.store.read().map_err(|_| Error::Poisoned)?;
        for staged_entry in staged.iter_mut() {
            let entry = current_entry(&store, staged_entry)?;
            staged_entry.expected = Some(Arc::clone(&entry.publication));
        }
    }
    for staged_entry in staged.iter_mut() {
        staged_entry.changed = staged_entry.expected().json() != staged_entry.publication.json();
    }
    Ok(())
}

/// An independent recursive subscription and change cursor.
pub struct Observer<const EXTERNAL: bool = false> {
    shared: Arc<Shared>,
    state: Mutex<ObserverState>,
}

#[derive(Default)]
struct ObserverState {
    roots: BTreeSet<String>,
    leaves: Box<[Arc<str>]>,
    scratch: Vec<(Arc<str>, Arc<dyn Publication>)>,
    generation: u64,
}

impl<const EXTERNAL: bool> Observer<EXTERNAL> {
    /// Observe the requested roots and return fresh values for all active roots.
    /// Overlapping roots are deduplicated into effective top-level snapshot roots.
    pub fn observe(&self, roots: &[String]) -> Result<Batch, Error> {
        let mut guard = self.state.lock().map_err(|_| Error::Poisoned)?;
        let state = &mut *guard;
        for root in roots {
            validate_path(root, true)?;
        }
        let rebuild_leaves;
        let mut next_leaves = Vec::new();
        let (materials, effective, generation) = {
            let store = self.shared.store.read().map_err(|_| Error::Poisoned)?;
            rebuild_leaves = state.generation < store.topology
                || roots.iter().any(|root| !is_observed(root, &state.roots));
            for root in roots {
                if !state.roots.contains(root) {
                    state.roots.insert(root.clone());
                }
            }
            let effective = effective_roots(&state.roots);
            let mut materials = Vec::with_capacity(effective.len());
            for root in &effective {
                let material = capture_visible(&store, root, EXTERNAL);
                if rebuild_leaves
                    && matches!(&material, Some(SnapshotValue::Leaf(_)))
                    && let Some((key, _)) = store.entries.get_key_value(*root)
                {
                    next_leaves.push(Arc::clone(key));
                }
                materials.push(material);
            }
            (materials, effective, store.generation)
        };
        let mut batch = Batch::default();
        for (root, material) in effective.into_iter().zip(materials) {
            match material {
                Some(SnapshotValue::Leaf(publication)) => {
                    let value = publication.json().clone();
                    batch.payload.insert(root.to_owned(), value);
                }
                Some(SnapshotValue::Tree(entries)) => {
                    let value = render_tree(root, &entries);
                    batch.payload.insert(root.to_owned(), value);
                    if rebuild_leaves {
                        next_leaves.extend(entries.into_iter().map(|(path, _)| path));
                    }
                }
                None => batch.removed.push(root.to_owned()),
            }
        }
        if rebuild_leaves {
            sort_leaf_paths(&mut next_leaves);
            state.leaves = next_leaves.into_boxed_slice();
        }
        state.generation = generation;
        Ok(batch)
    }

    /// Stop observing the exact specified roots; descendants remain covered
    /// only by other active roots.
    pub fn unobserve(&self, roots: &[String]) -> Result<(), Error> {
        let mut guard = self.state.lock().map_err(|_| Error::Poisoned)?;
        let state = &mut *guard;
        for root in roots {
            validate_path(root, true)?;
        }
        let mut removed = false;
        for root in roots {
            removed |= state.roots.remove(root);
        }
        if !removed {
            return Ok(());
        }
        let mut leaves = std::mem::take(&mut state.leaves).into_vec();
        leaves.retain(|path| is_observed(path, &state.roots));
        state.leaves = leaves.into_boxed_slice();
        Ok(())
    }

    /// Return current values for changed leaves and paths removed since the
    /// previous observation or poll. New descendants are discovered here.
    pub fn poll(&self) -> Result<Batch, Error> {
        let mut state = self.state.lock().map_err(|_| Error::Poisoned)?;
        let (next_leaves, generation) = {
            let store = self.shared.store.read().map_err(|_| Error::Poisoned)?;
            if state.generation == store.generation {
                return Ok(Batch::default());
            }
            if state.roots.is_empty() {
                state.generation = store.generation;
                return Ok(Batch::default());
            }
            for (_, id) in store
                .revisions
                .range((state.generation.saturating_add(1), 0)..)
            {
                let entry = store.by_id.get(id).expect("revision entry");
                if entry.visible(EXTERNAL) && is_observed(entry.path.as_ref(), &state.roots) {
                    state
                        .scratch
                        .push((Arc::clone(&entry.path), Arc::clone(&entry.publication)));
                }
            }
            let next_leaves = if state.generation < store.topology {
                let effective = effective_roots(&state.roots);
                Some(active_leaves(&store, &effective, EXTERNAL))
            } else {
                None
            };
            (next_leaves, store.generation)
        };
        let mut payload = BTreeMap::new();
        for (path, publication) in state.scratch.drain(..) {
            payload.insert(path.to_string(), publication.json().clone());
        }
        let removed = next_leaves.map_or_else(Vec::new, |leaves| {
            let removed = removed_paths(&state.leaves, &leaves);
            state.leaves = leaves;
            removed
        });
        state.generation = generation;
        Ok(Batch { payload, removed })
    }
}

enum SnapshotValue {
    Leaf(Arc<dyn Publication>),
    Tree(Vec<(Arc<str>, Arc<dyn Publication>)>),
}

/**
 * Validate the canonical absolute path syntax, optionally allowing `/`.
 */
fn validate_path(path: &str, allow_root: bool) -> Result<(), Error> {
    if path == "/" && allow_root {
        return Ok(());
    }
    if !path.starts_with('/')
        || path.len() < 2
        || path.ends_with('/')
        || path[1..].split('/').any(|segment| {
            segment.is_empty()
                || !segment
                    .bytes()
                    .all(|byte| byte.is_ascii_alphanumeric() || byte == b'_' || byte == b'-')
        })
    {
        return Err(Error::InvalidPath(path.into()));
    }
    Ok(())
}

/**
 * Return the prefix selecting descendants of a canonical path.
 */
fn descendant_prefix(path: &str) -> String {
    if path == "/" {
        String::from("/")
    } else {
        format!("{path}/")
    }
}

/**
 * Check whether a path has a registered strict descendant.
 */
fn subtree_exists(entries: &BTreeMap<Arc<str>, u64>, path: &str) -> bool {
    let prefix = descendant_prefix(path);
    entries
        .range::<str, _>((Bound::Included(prefix.as_str()), Bound::Unbounded))
        .next()
        .is_some_and(|(candidate, _)| candidate.starts_with(prefix.as_str()))
}

/**
 * Check whether any registered leaf is a strict ancestor of the path.
 */
fn ancestor_leaf_exists<T>(entries: &BTreeMap<Arc<str>, T>, path: &str) -> bool {
    let mut slash = path.rfind('/');
    while let Some(index) = slash {
        if index == 0 {
            break;
        }
        if entries.contains_key(&path[..index]) {
            return true;
        }
        slash = path[..index].rfind('/');
    }
    false
}

/**
 * Capture a leaf or subtree snapshot material while holding a registry lock.
 */
fn capture_path(store: &Store, path: &str, external: bool) -> Result<Option<SnapshotValue>, Error> {
    let value = capture_visible(store, path, external);
    if value.is_none() && !external && store.entries.contains_key(path) {
        return Err(Error::UninitializedValue(path.into()));
    }
    Ok(value)
}

/**
 * Omit unavailable and inaccessible leaves before rendering JSON.
 */
fn capture_visible(store: &Store, path: &str, external: bool) -> Option<SnapshotValue> {
    if let Some(id) = store.entries.get(path) {
        let entry = &store.by_id[id];
        return entry
            .visible(external)
            .then(|| SnapshotValue::Leaf(Arc::clone(&entry.publication)));
    }
    let prefix = descendant_prefix(path);
    let entries = store
        .entries
        .range::<str, _>((Bound::Included(prefix.as_str()), Bound::Unbounded))
        .take_while(|(candidate, _)| candidate.starts_with(prefix.as_str()))
        .filter_map(|(candidate, id)| {
            let entry = &store.by_id[id];
            entry
                .visible(external)
                .then(|| (Arc::clone(candidate), Arc::clone(&entry.publication)))
        })
        .collect::<Vec<_>>();
    if entries.is_empty() && path != "/" {
        None
    } else {
        Some(SnapshotValue::Tree(entries))
    }
}

/**
 * Materialize a captured leaf or subtree as an owned JSON value outside locks.
 */
fn render_snapshot_value(path: &str, material: SnapshotValue) -> Value {
    match material {
        SnapshotValue::Leaf(publication) => publication.json().clone(),
        SnapshotValue::Tree(entries) => render_tree(path, &entries),
    }
}

/**
 * Materialize captured subtree entries as an owned nested JSON object.
 */
fn render_tree(path: &str, entries: &[(Arc<str>, Arc<dyn Publication>)]) -> Value {
    let mut root = serde_json::Map::new();
    let offset = if path == "/" { 1 } else { path.len() + 1 };
    let mut open: Vec<(&str, serde_json::Map<String, Value>)> = Vec::new();
    for (candidate, publication) in entries {
        let relative = &candidate[offset..];
        if !relative.contains('/') {
            close_groups(&mut root, &mut open, 0);
            root.insert(relative.to_owned(), publication.json().clone());
            continue;
        }
        let mut depth = 0;
        let mut segments = relative.split('/').peekable();
        while let Some(segment) = segments.next() {
            let leaf = segments.peek().is_none();
            if !leaf && open.get(depth).is_some_and(|(name, _)| *name == segment) {
                depth += 1;
                continue;
            }
            close_groups(&mut root, &mut open, depth);
            if leaf {
                open.last_mut()
                    .map_or(&mut root, |(_, map)| map)
                    .insert(segment.to_owned(), publication.json().clone());
            } else {
                open.push((segment, serde_json::Map::new()));
                depth += 1;
            }
        }
    }
    close_groups(&mut root, &mut open, 0);
    Value::Object(root)
}

/**
 * Move open snapshot branches deeper than `depth` into their parent objects.
 */
fn close_groups(
    root: &mut serde_json::Map<String, Value>,
    open: &mut Vec<(&str, serde_json::Map<String, Value>)>,
    depth: usize,
) {
    while open.len() > depth {
        let (segment, map) = open.pop().expect("open snapshot branch");
        if let Some((_, parent)) = open.last_mut() {
            parent.insert(segment.to_owned(), Value::Object(map));
        } else {
            root.insert(segment.to_owned(), Value::Object(map));
        }
    }
}

/**
 * Collect each currently registered leaf selected by effective roots with
 * BTreeMap range queries.
 */
fn active_leaves(store: &Store, roots: &[&str], external: bool) -> Box<[Arc<str>]> {
    let mut leaves = Vec::new();
    for root in roots {
        if let Some((key, id)) = store.entries.get_key_value(*root) {
            if store.by_id[id].visible(external) {
                leaves.push(Arc::clone(key));
            }
            continue;
        }
        let prefix = descendant_prefix(root);
        for (candidate, id) in store
            .entries
            .range::<str, _>((Bound::Included(prefix.as_str()), Bound::Unbounded))
            .take_while(|(candidate, _)| candidate.starts_with(prefix.as_str()))
        {
            if store.by_id[id].visible(external) {
                leaves.push(Arc::clone(candidate));
            }
        }
    }
    sort_leaf_paths(&mut leaves);
    leaves.into_boxed_slice()
}

/**
 * Sort canonical leaf paths only when multiple roots produce an unsorted order.
 */
fn sort_leaf_paths(paths: &mut [Arc<str>]) {
    if !paths.is_sorted() {
        paths.sort_unstable();
    }
}

/**
 * Report removed paths in canonical order using a merge over sorted slices.
 */
fn removed_paths(previous: &[Arc<str>], current: &[Arc<str>]) -> Vec<String> {
    let mut current = current.iter().peekable();
    let mut removed = Vec::new();
    for path in previous {
        while current.peek().is_some_and(|candidate| **candidate < *path) {
            current.next();
        }
        if current.peek().is_some_and(|candidate| **candidate == *path) {
            current.next();
        } else {
            removed.push(path.to_string());
        }
    }
    removed
}

/**
 * Report whether a canonical leaf path is covered by an active subscription.
 */
fn is_observed(path: &str, roots: &BTreeSet<String>) -> bool {
    if roots.len() <= 4 {
        return roots.iter().any(|root| is_under(path, root));
    }
    if roots.contains("/") || roots.contains(path) {
        return true;
    }
    let mut slash = path.rfind('/');
    while let Some(index) = slash {
        if index == 0 {
            break;
        }
        if roots.contains(&path[..index]) {
            return true;
        }
        slash = path[..index].rfind('/');
    }
    false
}

/**
 * Match a canonical path to a root without crossing segment boundaries.
 */
fn is_under(path: &str, root: &str) -> bool {
    root == "/"
        || path == root
        || path
            .strip_prefix(root)
            .is_some_and(|tail| tail.starts_with('/'))
}

/**
 * Remove subscribed roots covered by another subscribed strict ancestor.
 */
fn effective_roots(roots: &BTreeSet<String>) -> Vec<&str> {
    roots
        .iter()
        .filter(|root| !has_ancestor_root(roots, root.as_str()))
        .map(String::as_str)
        .collect()
}

/**
 * Check whether a root has a strict ancestor root in the subscription set.
 */
fn has_ancestor_root(roots: &BTreeSet<String>, root: &str) -> bool {
    if root == "/" {
        return false;
    }
    if roots.contains("/") {
        return true;
    }
    let mut slash = root.rfind('/');
    while let Some(index) = slash {
        if roots.contains(&root[..index]) {
            return true;
        }
        if index == 0 {
            break;
        }
        slash = root[..index].rfind('/');
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    /**
     * Value whose JSON projection omits `hidden`, matching schema evolution cases.
     */
    #[derive(Clone, Debug, PartialEq, Serialize)]
    struct Projected {
        visible: u64,
        #[serde(skip)]
        hidden: u64,
    }

    /**
     * Read the registry generation for synchronization assertions.
     */
    fn generation(registry: &Registry) -> u64 {
        registry
            .shared
            .store
            .read()
            .map(|store| store.generation)
            .map_err(|_| ())
            .unwrap()
    }

    /**
     * Read one entry's last changed generation.
     */
    fn entry_version(registry: &Registry, registration_id: u64) -> u64 {
        registry
            .shared
            .store
            .read()
            .map(|store| store.by_id[&registration_id].version)
            .map_err(|_| ())
            .unwrap()
    }

    /**
     * Verify one uncontended commit publishes every staged leaf at one generation.
     */
    #[test]
    fn uncontended_commit_publishes_multiple_values_atomically() {
        let registry = Registry::new();
        let left = registry.register("/pair/left", 0_u64).unwrap();
        let right = registry.register("/pair/right", 0_u64).unwrap();
        let observer = registry.observer();
        observer.observe(&["/pair".into()]).unwrap();
        let before = generation(&registry);

        let mut transaction = registry.transaction();
        transaction.set(&left, 10).unwrap();
        transaction.set(&right, 20).unwrap();
        transaction.commit().unwrap();

        let after = generation(&registry);
        assert_eq!(after, before + 1);
        assert_eq!(entry_version(&registry, left.registration_id), after);
        assert_eq!(entry_version(&registry, right.registration_id), after);
        assert_eq!(registry.read("/pair/left").unwrap(), json!(10));
        assert_eq!(registry.read("/pair/right").unwrap(), json!(20));
        assert_eq!(left.read(&registry).unwrap(), 10);
        assert_eq!(right.read(&registry).unwrap(), 20);
        let batch = observer.poll().unwrap();
        assert_eq!(batch.payload.len(), 2);
        assert_eq!(batch.payload["/pair/left"], 10);
        assert_eq!(batch.payload["/pair/right"], 20);
    }

    /**
     * Verify the outside-lock refresh recomputes JSON change suppression.
     */
    #[test]
    fn commit_after_one_refresh_recomputes_changed_flag() {
        let registry = Registry::new();
        let handle = registry
            .register(
                "/projected",
                Projected {
                    visible: 0,
                    hidden: 0,
                },
            )
            .unwrap();
        let observer = registry.observer();
        observer.observe(&["/projected".into()]).unwrap();

        let mut staged = registry.transaction();
        staged
            .set(
                &handle,
                Projected {
                    visible: 1,
                    hidden: 10,
                },
            )
            .unwrap();
        let mut external = registry.transaction();
        external
            .set(
                &handle,
                Projected {
                    visible: 1,
                    hidden: 20,
                },
            )
            .unwrap();
        external.commit().unwrap();
        assert!(!observer.poll().unwrap().payload.is_empty());

        let generation_before = generation(&registry);
        let version_before = entry_version(&registry, handle.registration_id);
        staged.commit().unwrap();

        assert_eq!(generation(&registry), generation_before);
        assert_eq!(
            entry_version(&registry, handle.registration_id),
            version_before
        );
        assert_eq!(
            handle.read(&registry).unwrap(),
            Projected {
                visible: 1,
                hidden: 10,
            }
        );
        assert_eq!(registry.read("/projected").unwrap(), json!({"visible": 1}));
        assert!(observer.poll().unwrap().payload.is_empty());
    }

    /**
     * Force a second race after refresh and verify the final in-lock fallback is atomic.
     */
    #[test]
    fn commit_through_final_fallback_publishes_multiple_values_atomically() {
        let registry = Registry::new();
        let left = registry.register("/pair/left", 0_u64).unwrap();
        let right = registry.register("/pair/right", 0_u64).unwrap();
        let observer = registry.observer();
        observer.observe(&["/pair".into()]).unwrap();

        let mut staged = registry.transaction();
        staged.set(&left, 1).unwrap();
        staged.set(&right, 2).unwrap();

        let mut first_race = registry.transaction();
        first_race.set(&left, 1).unwrap();
        first_race.set(&right, 2).unwrap();
        first_race.commit().unwrap();
        assert!(!observer.poll().unwrap().payload.is_empty());

        let generation_before = generation(&registry);
        let hook_registry = registry.clone();
        let hook_left = left.clone();
        let hook_right = right.clone();
        set_after_refresh_hook(move || {
            let mut second_race = hook_registry.transaction();
            second_race.set(&hook_left, 3).unwrap();
            second_race.set(&hook_right, 4).unwrap();
            second_race.commit().unwrap();
        });
        staged.commit().unwrap();

        let final_generation = generation(&registry);
        assert_eq!(final_generation, generation_before + 2);
        assert_eq!(
            entry_version(&registry, left.registration_id),
            final_generation
        );
        assert_eq!(
            entry_version(&registry, right.registration_id),
            final_generation
        );
        assert_eq!(registry.read("/pair/left").unwrap(), json!(1));
        assert_eq!(registry.read("/pair/right").unwrap(), json!(2));
        assert_eq!(left.read(&registry).unwrap(), 1);
        assert_eq!(right.read(&registry).unwrap(), 2);
        let batch = observer.poll().unwrap();
        assert_eq!(batch.payload.len(), 2);
        assert_eq!(batch.payload["/pair/left"], 1);
        assert_eq!(batch.payload["/pair/right"], 2);
    }

    /**
     * Verify a replacement during final fallback rejects the whole staged batch.
     */
    #[test]
    fn stale_handle_is_detected_during_contention_without_partial_update() {
        let registry = Registry::new();
        let first = registry.register("/atomic/first", 0_u64).unwrap();
        let second = registry.register("/atomic/second", 0_u64).unwrap();

        let mut staged = registry.transaction();
        staged.set(&first, 10).unwrap();
        staged.set(&second, 20).unwrap();

        let mut first_race = registry.transaction();
        first_race.set(&first, 1).unwrap();
        first_race.set(&second, 2).unwrap();
        first_race.commit().unwrap();
        let generation_before = generation(&registry);
        let first_version = entry_version(&registry, first.registration_id);

        let hook_registry = registry.clone();
        set_after_refresh_hook(move || {
            hook_registry.remove("/atomic/second").unwrap();
            hook_registry.register("/atomic/second", 7_u64).unwrap();
        });
        let error = staged.commit().unwrap_err();
        assert!(matches!(error, Error::StaleHandle(_)));
        assert_eq!(generation(&registry), generation_before + 2);
        assert_eq!(
            entry_version(&registry, first.registration_id),
            first_version
        );
        assert_eq!(registry.read("/atomic/first").unwrap(), json!(1));
        assert_eq!(registry.read("/atomic/second").unwrap(), json!(7));
    }
}
