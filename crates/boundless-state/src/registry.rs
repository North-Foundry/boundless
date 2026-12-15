use serde::Serialize;
use serde_json::Value;
use std::any::{Any, TypeId};
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::marker::PhantomData;
use std::ops::Bound;
use std::sync::{Arc, Mutex, RwLock};
use thiserror::Error as ThisError;

struct Entry {
    publication: Arc<dyn Publication>,
    type_id: TypeId,
    version: u64,
    path: Arc<str>,
}

trait Publication: Send + Sync {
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

#[derive(Default)]
struct Store {
    entries: BTreeMap<Arc<str>, u64>,
    by_id: HashMap<u64, Entry>,
    // Exactly one latest revision per live leaf, independent of observer speed.
    revisions: BTreeSet<(u64, u64)>,
    topology: u64,
    generation: u64,
}

struct Shared {
    id: u64,
    store: RwLock<Store>,
}

static NEXT_ID: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);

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
    /// A staged or typed read value has a different type from its registered value.
    #[error("value type does not match registered state at {0}")]
    TypeMismatch(String),
    /// A requested path does not exist.
    #[error("state path does not exist: {0}")]
    MissingPath(String),
    /// A state value could not be serialized when registered or staged.
    #[error("state serialization failed: {0}")]
    Serialization(#[from] serde_json::Error),
    /// The internal synchronization primitive was poisoned.
    #[error("state registry lock was poisoned")]
    Poisoned,
}

/// A typed reference to one registered leaf.
pub struct Handle<T> {
    registry_id: u64,
    registration_id: u64,
    path: Arc<str>,
    marker: PhantomData<fn() -> T>,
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
     * Returns a cloned typed snapshot outside the registry lock. Registered
     * values are immutable publications: mutating shared or interior-mutable
     * state outside a transaction can diverge from the cached JSON. Publish
     * updates through [`Transaction::set`] with a fresh value instead. New
     * reads through a stale handle fail with [`Error::StaleHandle`].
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
                return Err(Error::StaleHandle(self.path.to_string()));
            };
            if entry.type_id != TypeId::of::<T>() {
                return Err(Error::TypeMismatch(self.path.to_string()));
            }
            Arc::clone(&entry.publication)
        };
        publication
            .as_any()
            .downcast_ref::<ValueEntry<T>>()
            .map(|entry| entry.value.clone())
            .ok_or_else(|| Error::TypeMismatch(self.path.to_string()))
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
    /// Create an empty registry that can be shared across threads.
    pub fn new() -> Self {
        Self {
            shared: Arc::new(Shared {
                id: NEXT_ID.fetch_add(1, std::sync::atomic::Ordering::Relaxed),
                store: RwLock::new(Store::default()),
            }),
        }
    }

    /// Register a serializable typed value at a unique absolute leaf path.
    ///
    /// # Immutability contract
    ///
    /// Registration captures the typed value and its serialized JSON as one
    /// immutable publication. `Serialize` must be deterministic and free of
    /// state mutations or side effects that change the value. Do not mutate
    /// interior-mutable fields or state shared through `Arc` after registration,
    /// because the cached JSON cannot observe those changes. Publish every
    /// change as a fresh value through [`Transaction::set`].
    pub fn register<T>(&self, path: &str, value: T) -> Result<Handle<T>, Error>
    where
        T: Serialize + Send + Sync + 'static,
    {
        validate_path(path, false)?;
        let json = crate::serializer::to_value(&value)?;
        let shared_path: Arc<str> = Arc::from(path);
        let result: Result<Handle<T>, Error> = {
            let mut store = self.shared.store.write().map_err(|_| Error::Poisoned)?;
            if store.entries.contains_key(path) {
                Err(Error::DuplicatePath(path.into()))
            } else if subtree_exists(&store.entries, path)
                || ancestor_leaf_exists(&store.entries, path)
            {
                Err(Error::PathConflict(path.into()))
            } else {
                store.generation += 1;
                let version = store.generation;
                let registration_id = NEXT_ID.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                store.topology = version;
                let publication: Arc<dyn Publication> = Arc::new(ValueEntry { value, json });
                store
                    .entries
                    .insert(Arc::clone(&shared_path), registration_id);
                store.revisions.insert((version, registration_id));
                store.by_id.insert(
                    registration_id,
                    Entry {
                        publication,
                        type_id: TypeId::of::<T>(),
                        version,
                        path: Arc::clone(&shared_path),
                    },
                );
                Ok(Handle {
                    registry_id: self.shared.id,
                    registration_id,
                    path: shared_path,
                    marker: PhantomData,
                })
            }
        };
        result
    }

    /// Start an atomic multi-leaf update transaction.
    pub fn transaction(&self) -> Transaction {
        Transaction {
            shared: self.shared.clone(),
            staged: Vec::new(),
            seen: None,
        }
    }

    /// Read a leaf, branch, or root as a JSON value.
    pub fn read(&self, path: &str) -> Result<Value, Error> {
        validate_path(path, true)?;
        let material = {
            let store = self.shared.store.read().map_err(|_| Error::Poisoned)?;
            capture_path(&store, path)
        };
        let Some(material) = material else {
            return Err(Error::MissingPath(path.into()));
        };
        Ok(render_snapshot_value(path, material))
    }

    /// Read multiple leaves, branches, or the root from one consistent
    /// registry snapshot. Duplicate input paths collapse to one map entry.
    pub fn read_many(&self, paths: &[String]) -> Result<BTreeMap<String, Value>, Error> {
        for path in paths {
            validate_path(path, true)?;
        }
        let materials: Vec<(&str, Option<SnapshotValue>)> = {
            let store = self.shared.store.read().map_err(|_| Error::Poisoned)?;
            paths
                .iter()
                .map(|path| (path.as_str(), capture_path(&store, path)))
                .collect()
        };
        if let Some((path, _)) = materials.iter().find(|(_, material)| material.is_none()) {
            return Err(Error::MissingPath((*path).into()));
        }
        let mut values = BTreeMap::new();
        for (path, material) in materials {
            values.insert(
                path.to_owned(),
                render_snapshot_value(path, material.expect("validated snapshot path")),
            );
        }
        Ok(values)
    }

    /// Remove a registered leaf or every leaf beneath a branch path.
    pub fn remove(&self, path: &str) -> Result<(), Error> {
        validate_path(path, false)?;
        let removed = {
            let mut store = self.shared.store.write().map_err(|_| Error::Poisoned)?;
            let targets: Vec<(Arc<str>, u64)> =
                if let Some((key, id)) = store.entries.get_key_value(path) {
                    vec![(Arc::clone(key), *id)]
                } else {
                    let prefix = descendant_prefix(path);
                    store
                        .entries
                        .range::<str, _>((Bound::Included(prefix.as_str()), Bound::Unbounded))
                        .take_while(|(candidate, _)| candidate.starts_with(prefix.as_str()))
                        .map(|(candidate, id)| (Arc::clone(candidate), *id))
                        .collect()
                };
            if targets.is_empty() {
                return Err(Error::MissingPath(path.into()));
            }
            let mut removed = Vec::with_capacity(targets.len());
            for (key, id) in targets {
                store.entries.remove(key.as_ref());
                let entry = store.by_id.remove(&id).expect("registered id");
                store.revisions.remove(&(entry.version, id));
                removed.push(entry);
            }
            store.generation += 1;
            store.topology = store.generation;
            removed
        };
        drop(removed);
        Ok(())
    }

    /// Create an independent observer with an empty subscription set.
    pub fn observer(&self) -> Observer {
        Observer::new(self.shared.clone())
    }
}

struct Staged {
    path: Arc<str>,
    type_id: TypeId,
    registration_id: u64,
    publication: Arc<dyn Publication>,
    expected: Arc<dyn Publication>,
    changed: bool,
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
    /// The staged value is an immutable publication from this point onward:
    /// serialize it deterministically and do not mutate it or shared state
    /// reachable from it before commit. Commit publishes a fresh typed value
    /// and matching cached JSON together; interactions with interior-mutable
    /// state outside transactions are unsupported.
    pub fn set<T>(&mut self, handle: &Handle<T>, value: T) -> Result<(), Error>
    where
        T: Serialize + Send + Sync + 'static,
    {
        if handle.registry_id != self.shared.id {
            return Err(Error::ForeignHandle);
        }
        let expected = {
            let store = self.shared.store.read().map_err(|_| Error::Poisoned)?;
            let Some(entry) = store.by_id.get(&handle.registration_id) else {
                return Err(Error::StaleHandle(handle.path.to_string()));
            };
            if entry.type_id != TypeId::of::<T>() {
                return Err(Error::StaleHandle(handle.path.to_string()));
            }
            Arc::clone(&entry.publication)
        };
        let duplicate = match &self.seen {
            Some(seen) => seen.contains(&handle.registration_id),
            None => self
                .staged
                .iter()
                .any(|staged| staged.registration_id == handle.registration_id),
        };
        if duplicate {
            return Err(Error::DuplicatePath(handle.path.to_string()));
        }
        let json = crate::serializer::to_value(&value)?;
        let changed = expected.json() != &json;
        let publication: Arc<dyn Publication> = Arc::new(ValueEntry { value, json });
        let registration_id = handle.registration_id;
        self.staged.push(Staged {
            path: handle.path.clone(),
            type_id: TypeId::of::<T>(),
            registration_id,
            publication,
            expected,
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
    /// under one write lock, so commit attempts are bounded and progress is
    /// guaranteed.
    pub fn commit(self) -> Result<(), Error> {
        let mut staged = self.staged;
        let mut store = self.shared.store.write().map_err(|_| Error::Poisoned)?;
        for staged_entry in &staged {
            let Some(entry) = store.by_id.get(&staged_entry.registration_id) else {
                return Err(Error::StaleHandle(staged_entry.path.to_string()));
            };
            if entry.type_id != staged_entry.type_id {
                return Err(Error::TypeMismatch(staged_entry.path.to_string()));
            }
            if !Arc::ptr_eq(&entry.publication, &staged_entry.expected) {
                drop(store);
                commit_contended(&self.shared, &mut staged)?;
                drop(staged);
                return Ok(());
            }
        }
        commit_locked(&mut store, &mut staged);
        drop(store);
        drop(staged);
        Ok(())
    }
}

/**
 * Complete a transaction after its expected publications moved concurrently.
 *
 * One outside-lock comparison refresh is attempted. If another writer wins the
 * race again, cached JSON is compared under the final write lock instead of
 * retrying again, bounding commit work and guaranteeing progress.
 */
#[cold]
fn commit_contended(shared: &Shared, staged: &mut [Staged]) -> Result<(), Error> {
    refresh_staged(shared, staged)?;
    let mut store = shared.store.write().map_err(|_| Error::Poisoned)?;
    if !validate_publications(&store, staged)? {
        for staged_entry in staged.iter_mut() {
            let entry = store
                .by_id
                .get(&staged_entry.registration_id)
                .expect("validated staged entry");
            staged_entry.changed = entry.publication.json() != staged_entry.publication.json();
        }
    }
    commit_locked(&mut store, staged);
    drop(store);
    Ok(())
}

/**
 * Validate every staged registration and report whether all expected publications remain current.
 */
fn validate_publications(store: &Store, staged: &[Staged]) -> Result<bool, Error> {
    let mut matches = true;
    for staged_entry in staged {
        let Some(entry) = store.by_id.get(&staged_entry.registration_id) else {
            return Err(Error::StaleHandle(staged_entry.path.to_string()));
        };
        if entry.type_id != staged_entry.type_id {
            return Err(Error::TypeMismatch(staged_entry.path.to_string()));
        }
        if !Arc::ptr_eq(&entry.publication, &staged_entry.expected) {
            matches = false;
        }
    }
    Ok(matches)
}

/**
 * Publish all validated staged values under an existing write lock.
 */
#[inline(always)]
fn commit_locked(store: &mut Store, staged: &mut [Staged]) {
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
}

/**
 * Refresh staged comparison baselines after a concurrent publication changed.
 */
fn refresh_staged(shared: &Shared, staged: &mut [Staged]) -> Result<(), Error> {
    let current = {
        let store = shared.store.read().map_err(|_| Error::Poisoned)?;
        let mut current = Vec::with_capacity(staged.len());
        for staged_entry in staged.iter() {
            let Some(entry) = store.by_id.get(&staged_entry.registration_id) else {
                return Err(Error::StaleHandle(staged_entry.path.to_string()));
            };
            if entry.type_id != staged_entry.type_id {
                return Err(Error::TypeMismatch(staged_entry.path.to_string()));
            }
            current.push(Arc::clone(&entry.publication));
        }
        current
    };
    for (staged_entry, publication) in staged.iter_mut().zip(current) {
        staged_entry.changed = publication.json() != staged_entry.publication.json();
        staged_entry.expected = publication;
    }
    Ok(())
}

/// An independent recursive subscription and change cursor.
pub struct Observer {
    shared: Arc<Shared>,
    state: Mutex<ObserverState>,
}

#[derive(Default)]
struct ObserverState {
    roots: BTreeSet<String>,
    leaves: BTreeSet<Arc<str>>,
    scratch: Vec<(Arc<str>, Arc<dyn Publication>)>,
    generation: u64,
}

impl Observer {
    /**
     * Create an observer with no active roots or publication history.
     */
    fn new(shared: Arc<Shared>) -> Self {
        Self {
            shared,
            state: Mutex::new(ObserverState::default()),
        }
    }

    /// Observe the requested roots and return fresh values for all active roots.
    /// Overlapping roots are deduplicated into effective top-level snapshot roots.
    pub fn observe(&self, roots: &[String]) -> Result<Batch, Error> {
        let mut state = self.state.lock().map_err(|_| Error::Poisoned)?;
        for root in roots {
            validate_path(root, true)?;
        }
        let mut next_roots = state.roots.clone();
        for root in roots {
            next_roots.insert(root.clone());
        }
        let effective = effective_roots(&next_roots);
        let materials: Vec<(String, Option<SnapshotValue>)>;
        let next_leaves: BTreeSet<Arc<str>>;
        let generation: u64;
        {
            let store = self.shared.store.read().map_err(|_| Error::Poisoned)?;
            materials = effective
                .iter()
                .map(|root| (root.clone(), capture_path(&store, root)))
                .collect();
            next_leaves = active_leaves(&store, &effective);
            generation = store.generation;
        }
        let mut batch = Batch::default();
        for (root, material) in materials {
            if let Some(material) = material {
                batch
                    .payload
                    .insert(root.clone(), render_snapshot_value(&root, material));
            } else {
                batch.removed.push(root);
            }
        }
        state.roots = next_roots;
        state.leaves = next_leaves;
        state.generation = generation;
        Ok(batch)
    }

    /// Stop observing the exact specified roots; descendants remain covered
    /// only by other active roots.
    pub fn unobserve(&self, roots: &[String]) -> Result<(), Error> {
        let mut state = self.state.lock().map_err(|_| Error::Poisoned)?;
        for root in roots {
            validate_path(root, true)?;
        }
        for root in roots {
            state.roots.remove(root);
        }
        let effective = effective_roots(&state.roots);
        state.leaves.retain(|path| is_observed(path, &effective));
        Ok(())
    }

    /// Return current values for changed leaves and paths removed since the
    /// previous observation or poll. New descendants are discovered here.
    pub fn poll(&self) -> Result<Batch, Error> {
        let mut state = self.state.lock().map_err(|_| Error::Poisoned)?;
        let (removed, next_leaves, generation) = {
            let store = self.shared.store.read().map_err(|_| Error::Poisoned)?;
            if state.generation == store.generation {
                return Ok(Batch::default());
            }
            state.scratch.clear();
            for (_, id) in store
                .revisions
                .range((state.generation.saturating_add(1), 0)..)
            {
                let entry = store.by_id.get(id).expect("revision entry");
                if is_observed(entry.path.as_ref(), &state.roots) {
                    state
                        .scratch
                        .push((Arc::clone(&entry.path), Arc::clone(&entry.publication)));
                }
            }
            let (removed, next_leaves) = if state.generation < store.topology {
                let effective = effective_roots(&state.roots);
                let leaves = active_leaves(&store, &effective);
                let removed = state.leaves.difference(&leaves).cloned().collect();
                (removed, Some(leaves))
            } else {
                (Vec::new(), None)
            };
            (removed, next_leaves, store.generation)
        };
        let mut payload = BTreeMap::new();
        for (path, publication) in state.scratch.drain(..) {
            payload.insert(path.to_string(), publication.json().clone());
        }
        let batch = Batch {
            payload,
            removed: removed.into_iter().map(|path| path.to_string()).collect(),
        };
        if let Some(leaves) = next_leaves {
            state.leaves = leaves;
        }
        state.generation = generation;
        Ok(batch)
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
fn ancestor_leaf_exists(entries: &BTreeMap<Arc<str>, u64>, path: &str) -> bool {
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
fn capture_path(store: &Store, path: &str) -> Option<SnapshotValue> {
    if let Some(id) = store.entries.get(path) {
        return Some(SnapshotValue::Leaf(Arc::clone(
            &store.by_id.get(id).expect("registered id").publication,
        )));
    }
    let prefix = descendant_prefix(path);
    let entries = store
        .entries
        .range::<str, _>((Bound::Included(prefix.as_str()), Bound::Unbounded))
        .take_while(|(candidate, _)| candidate.starts_with(prefix.as_str()))
        .map(|(candidate, id)| {
            (
                Arc::clone(candidate),
                Arc::clone(&store.by_id.get(id).expect("registered id").publication),
            )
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
        SnapshotValue::Tree(entries) => {
            let mut root = serde_json::Map::new();
            let offset = if path == "/" { 1 } else { path.len() + 1 };
            for (candidate, publication) in entries {
                let relative = &candidate[offset..];
                let mut segments = relative.split('/').peekable();
                let mut object = &mut root;
                while let Some(segment) = segments.next() {
                    if segments.peek().is_none() {
                        object.insert(segment.to_owned(), publication.json().clone());
                    } else {
                        let child = object
                            .entry(segment.to_owned())
                            .or_insert_with(|| Value::Object(serde_json::Map::new()));
                        object = child
                            .as_object_mut()
                            .expect("registration prevents leaf-branch conflict");
                    }
                }
            }
            Value::Object(root)
        }
    }
}

/**
 * Collect each currently registered leaf selected by effective roots with
 * BTreeMap range queries.
 */
fn active_leaves(store: &Store, roots: &BTreeSet<String>) -> BTreeSet<Arc<str>> {
    let mut leaves = BTreeSet::new();
    for root in roots {
        if let Some((key, _)) = store.entries.get_key_value(root.as_str()) {
            leaves.insert(Arc::clone(key));
            continue;
        }
        let prefix = descendant_prefix(root);
        for (candidate, _) in store
            .entries
            .range::<str, _>((Bound::Included(prefix.as_str()), Bound::Unbounded))
            .take_while(|(candidate, _)| candidate.starts_with(prefix.as_str()))
        {
            leaves.insert(Arc::clone(candidate));
        }
    }
    leaves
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
fn effective_roots(roots: &BTreeSet<String>) -> BTreeSet<String> {
    roots
        .iter()
        .filter(|root| !has_ancestor_root(roots, root))
        .cloned()
        .collect()
}

/**
 * Check whether a root has a strict ancestor root in the subscription set.
 */
fn has_ancestor_root(roots: &BTreeSet<String>, root: &str) -> bool {
    if root == "/" {
        return false;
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
