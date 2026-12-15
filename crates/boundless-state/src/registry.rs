use serde::Serialize;
use serde_json::Value;
use std::any::{Any, TypeId};
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::marker::PhantomData;
use std::sync::{Arc, Mutex, RwLock};
use thiserror::Error as ThisError;

type Encode = fn(&(dyn Any + Send + Sync)) -> Result<Value, Error>;

struct Entry {
    value: Box<dyn Any + Send + Sync>,
    type_id: TypeId,
    encode: Encode,
    version: u64,
    path: Arc<str>,
}

#[derive(Default)]
struct Store {
    entries: BTreeMap<String, u64>,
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
    /// A staged value has a different type from its registered value.
    #[error("value type does not match registered state at {0}")]
    TypeMismatch(String),
    /// A requested path does not exist.
    #[error("state path does not exist: {0}")]
    MissingPath(String),
    /// State could not be serialized before an atomic update or removal.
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
}

/// A tree of changed or freshly observed state values.
#[derive(Clone, Debug, Default, PartialEq, Serialize)]
pub struct Batch {
    /// JSON values keyed by canonical absolute leaf path.
    pub payload: BTreeMap<String, Value>,
    /// Paths removed since the observer's previous publication.
    pub removed: Vec<String>,
}

/// Shared typed state registry.
#[derive(Clone)]
pub struct Registry {
    shared: Arc<Shared>,
    default_observer: Arc<Observer>,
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
        let shared = Arc::new(Shared {
            id: NEXT_ID.fetch_add(1, std::sync::atomic::Ordering::Relaxed),
            store: RwLock::new(Store::default()),
        });
        let default_observer = Arc::new(Observer::new(shared.clone()));
        default_observer
            .state
            .lock()
            .expect("new observer lock")
            .roots
            .insert("/".into());
        Self {
            shared,
            default_observer,
        }
    }

    /// Register a serializable typed value at a unique absolute leaf path.
    pub fn register<T>(&self, path: &str, value: T) -> Result<Handle<T>, Error>
    where
        T: Serialize + Send + Sync + 'static,
    {
        validate_path(path, false)?;
        crate::serializer::to_value(&value)?;
        let mut store = self.shared.store.write().map_err(|_| Error::Poisoned)?;
        if store.entries.contains_key(path) {
            return Err(Error::DuplicatePath(path.into()));
        }
        let descendant_prefix = format!("{path}/");
        let has_descendant = store
            .entries
            .range(descendant_prefix.clone()..)
            .next()
            .is_some_and(|(candidate, _)| candidate.starts_with(&descendant_prefix));
        if has_descendant || ancestor_leaf_exists(&store.entries, path) {
            return Err(Error::PathConflict(path.into()));
        }
        store.generation += 1;
        let version = store.generation;
        let registration_id = NEXT_ID.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        store.topology = version;
        let shared_path: Arc<str> = path.into();
        store.entries.insert(path.into(), registration_id);
        store.revisions.insert((version, registration_id));
        store.by_id.insert(
            registration_id,
            Entry {
                value: Box::new(value),
                type_id: TypeId::of::<T>(),
                encode: encode::<T>,
                version,
                path: shared_path.clone(),
            },
        );
        Ok(Handle {
            registry_id: self.shared.id,
            registration_id,
            path: shared_path,
            marker: PhantomData,
        })
    }

    /// Start an atomic multi-leaf update transaction.
    pub fn transaction(&self) -> Transaction {
        Transaction {
            shared: self.shared.clone(),
            staged: Vec::new(),
        }
    }

    /// Read a leaf, branch, or root as a JSON value.
    pub fn read(&self, path: &str) -> Result<Value, Error> {
        validate_path(path, true)?;
        let store = self.shared.store.read().map_err(|_| Error::Poisoned)?;
        read_tree(&store, path)
    }

    /// Read multiple leaves, branches, or the root from one consistent
    /// registry snapshot. Duplicate input paths collapse to one map entry.
    pub fn read_many(&self, paths: &[String]) -> Result<BTreeMap<String, Value>, Error> {
        for path in paths {
            validate_path(path, true)?;
        }
        let store = self.shared.store.read().map_err(|_| Error::Poisoned)?;
        let mut values = BTreeMap::new();
        for path in paths {
            values.insert(path.clone(), read_tree(&store, path)?);
        }
        Ok(values)
    }

    /// Remove a registered leaf or every leaf beneath a branch path.
    pub fn remove(&self, path: &str) -> Result<(), Error> {
        validate_path(path, false)?;
        let mut store = self.shared.store.write().map_err(|_| Error::Poisoned)?;
        let removed_paths: Vec<String> = store
            .entries
            .keys()
            .filter(|candidate| is_under(candidate, path))
            .cloned()
            .collect();
        if removed_paths.is_empty() {
            return Err(Error::MissingPath(path.into()));
        }
        for removed_path in removed_paths {
            let id = store
                .entries
                .remove(&removed_path)
                .expect("path selected under write lock");
            let entry = store.by_id.remove(&id).expect("registered id");
            store.revisions.remove(&(entry.version, id));
        }
        store.generation += 1;
        store.topology = store.generation;
        Ok(())
    }

    /// Create an independent observer with an empty subscription set.
    pub fn observer(&self) -> Observer {
        Observer::new(self.shared.clone())
    }

    /// Poll the registry's default observer across its active roots.
    pub fn poll(&self) -> Result<Batch, Error> {
        self.default_observer.poll()
    }
}

struct Staged {
    path: Arc<str>,
    type_id: TypeId,
    registration_id: u64,
    value: Box<dyn Any + Send + Sync>,
}

/// A staged set of typed leaf updates committed under one write lock.
pub struct Transaction {
    shared: Arc<Shared>,
    staged: Vec<Staged>,
}

impl Transaction {
    /// Stage a replacement value for a handle, rejecting foreign handles and
    /// duplicate writes before commit.
    pub fn set<T: Send + Sync + 'static>(
        &mut self,
        handle: &Handle<T>,
        value: T,
    ) -> Result<(), Error> {
        if handle.registry_id != self.shared.id {
            return Err(Error::ForeignHandle);
        }
        {
            let store = self.shared.store.read().map_err(|_| Error::Poisoned)?;
            let Some(entry) = store.by_id.get(&handle.registration_id) else {
                return Err(Error::StaleHandle(handle.path.to_string()));
            };
            if entry.type_id != TypeId::of::<T>() {
                return Err(Error::StaleHandle(handle.path.to_string()));
            }
        }
        if self
            .staged
            .iter()
            .any(|staged| staged.registration_id == handle.registration_id)
        {
            return Err(Error::DuplicatePath(handle.path.to_string()));
        }
        self.staged.push(Staged {
            path: handle.path.clone(),
            type_id: TypeId::of::<T>(),
            registration_id: handle.registration_id,
            value: Box::new(value),
        });
        Ok(())
    }

    /// Validate all staged handles and publish every value atomically.
    pub fn commit(self) -> Result<(), Error> {
        let mut store = self.shared.store.write().map_err(|_| Error::Poisoned)?;
        let mut changes = Vec::with_capacity(self.staged.len());
        for staged in self.staged {
            let entry = store
                .by_id
                .get(&staged.registration_id)
                .ok_or_else(|| Error::StaleHandle(staged.path.to_string()))?;
            if entry.type_id != staged.type_id {
                return Err(Error::TypeMismatch(staged.path.to_string()));
            }
            let previous = (entry.encode)(entry.value.as_ref())?;
            let next = (entry.encode)(staged.value.as_ref())?;
            changes.push((staged, previous != next));
        }
        let changed = changes.iter().any(|(_, changed)| *changed);
        if changed {
            store.generation += 1;
        }
        let generation = store.generation;
        for (staged, changed) in changes {
            let entry = store
                .by_id
                .get_mut(&staged.registration_id)
                .expect("validated staged entry");
            entry.value = staged.value;
            if changed {
                let previous = entry.version;
                entry.version = generation;
                store.revisions.remove(&(previous, staged.registration_id));
                store.revisions.insert((generation, staged.registration_id));
            }
        }
        Ok(())
    }
}

/// An independent recursive subscription and change cursor.
pub struct Observer {
    shared: Arc<Shared>,
    state: Mutex<ObserverState>,
}

#[derive(Default)]
struct ObserverState {
    roots: BTreeSet<String>,
    leaves: BTreeSet<String>,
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
    /// Repeated and overlapping roots are deduplicated by matching paths once.
    pub fn observe(&self, roots: &[String]) -> Result<Batch, Error> {
        let mut state = self.state.lock().map_err(|_| Error::Poisoned)?;
        for root in roots {
            validate_path(root, true)?;
        }
        let mut next_roots = state.roots.clone();
        for root in roots {
            next_roots.insert(root.clone());
        }
        let store = self.shared.store.read().map_err(|_| Error::Poisoned)?;
        let batch = snapshot(&store, &effective_roots(&next_roots))?;
        let next_leaves = active_leaves(&store, &next_roots);
        state.roots = next_roots;
        state.leaves = next_leaves;
        state.generation = store.generation;
        Ok(batch)
    }

    /// Stop observing the specified roots and their descendants.
    pub fn unobserve(&self, roots: &[String]) -> Result<(), Error> {
        let mut state = self.state.lock().map_err(|_| Error::Poisoned)?;
        for root in roots {
            validate_path(root, true)?;
        }
        for root in roots {
            state.roots.remove(root);
        }
        let remaining_roots = state.roots.clone();
        state
            .leaves
            .retain(|path| remaining_roots.iter().any(|root| is_under(path, root)));
        Ok(())
    }

    /// Return current values for changed leaves and paths removed since the
    /// previous observation or poll. New descendants are discovered here.
    pub fn poll(&self) -> Result<Batch, Error> {
        let mut state = self.state.lock().map_err(|_| Error::Poisoned)?;
        let store = self.shared.store.read().map_err(|_| Error::Poisoned)?;
        if state.generation == store.generation {
            return Ok(Batch::default());
        }
        let mut batch = Batch::default();
        for (_, id) in store.revisions.range((state.generation + 1, 0)..) {
            let entry = &store.by_id[id];
            if state.roots.iter().any(|root| is_under(&entry.path, root)) {
                batch.payload.insert(
                    entry.path.to_string(),
                    (entry.encode)(entry.value.as_ref())?,
                );
            }
        }
        if state.generation < store.topology {
            let leaves = active_leaves(&store, &state.roots);
            batch.removed = state.leaves.difference(&leaves).cloned().collect();
            state.leaves = leaves;
        }
        state.generation = store.generation;
        Ok(batch)
    }
}

/**
 * Serialize one type-erased registered value at the JSON boundary.
 */
fn encode<T: Serialize + 'static>(value: &(dyn Any + Send + Sync)) -> Result<Value, Error> {
    let typed = value.downcast_ref::<T>().ok_or_else(|| {
        Error::Serialization(serde_json::Error::io(std::io::Error::other(
            "registered value type changed",
        )))
    })?;
    Ok(crate::serializer::to_value(typed)?)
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
 * Check whether any registered leaf is a strict ancestor of the path.
 */
fn ancestor_leaf_exists(entries: &BTreeMap<String, u64>, path: &str) -> bool {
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
 * Build a leaf value or nested object snapshot at the requested path.
 */
fn read_tree(store: &Store, path: &str) -> Result<Value, Error> {
    if let Some(id) = store.entries.get(path) {
        let entry = &store.by_id[id];
        return (entry.encode)(entry.value.as_ref());
    }
    let descendants = store
        .entries
        .iter()
        .filter(|(candidate, _)| is_under(candidate, path));
    let mut root = serde_json::Map::new();
    let mut found = false;
    for (candidate, id) in descendants {
        let entry = &store.by_id[id];
        found = true;
        let relative = if path == "/" {
            &candidate[1..]
        } else {
            &candidate[path.len() + 1..]
        };
        let mut segments = relative.split('/').peekable();
        let mut object = &mut root;
        while let Some(segment) = segments.next() {
            if segments.peek().is_none() {
                object.insert(segment.into(), (entry.encode)(entry.value.as_ref())?);
            } else {
                let child = object
                    .entry(segment)
                    .or_insert_with(|| Value::Object(serde_json::Map::new()));
                object = child
                    .as_object_mut()
                    .expect("registration prevents leaf-branch conflict");
            }
        }
    }
    if !found && path != "/" {
        return Err(Error::MissingPath(path.into()));
    }
    Ok(Value::Object(root))
}

/**
 * Collect each currently registered leaf selected by the active roots.
 */
fn active_leaves(store: &Store, roots: &BTreeSet<String>) -> BTreeSet<String> {
    store
        .entries
        .iter()
        .filter(|(path, _)| roots.iter().any(|root| is_under(path, root)))
        .map(|(path, _)| path.clone())
        .collect()
}

/**
 * Materialize a nested fresh snapshot for each effective observed root.
 */
fn snapshot(store: &Store, roots: &BTreeSet<String>) -> Result<Batch, Error> {
    let mut batch = Batch::default();
    for root in roots {
        match read_tree(store, root) {
            Ok(value) => {
                batch.payload.insert(root.clone(), value);
            }
            Err(Error::MissingPath(_)) => batch.removed.push(root.clone()),
            Err(error) => return Err(error),
        }
    }
    Ok(batch)
}

/**
 * Remove subscribed roots covered by another subscribed ancestor.
 */
fn effective_roots(roots: &BTreeSet<String>) -> BTreeSet<String> {
    roots
        .iter()
        .filter(|root| {
            !roots
                .iter()
                .any(|candidate| candidate != *root && is_under(root, candidate))
        })
        .cloned()
        .collect()
}
