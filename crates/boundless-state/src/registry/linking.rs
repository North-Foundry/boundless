//! Resolve all dependencies before installing one generation of leaves.

use super::{definition::Contract, *};
use std::any::TypeId;

struct Requirement {
    path: String,
    value_type: TypeId,
    read: bool,
    write: bool,
}

/// State declarations and requests supplied by one extension. Neither
/// providing nor requiring a leaf confers permission to access it.
#[derive(Default)]
pub struct Component {
    definitions: Vec<Box<dyn Contract>>,
    requirements: Vec<Requirement>,
}

impl Component {
    /**
     * Contribute one exclusive or explicitly shared definition.
     */
    pub fn declare<T: Serialize + Clone + PartialEq + Send + Sync + 'static>(
        &mut self,
        definition: StateDefinition<T>,
    ) {
        self.definitions.push(Box::new(definition));
    }

    /**
     * Request a reader of precisely T.
     */
    pub fn require_read<T: 'static>(&mut self, path: &str) {
        self.require::<T>(path, true, false)
    }

    /**
     * Request a writer without requesting a reader.
     */
    pub fn require_write<T: 'static>(&mut self, path: &str) {
        self.require::<T>(path, false, true)
    }

    /**
     * Require both permissions on one leaf.
     */
    pub fn require_read_write<T: 'static>(&mut self, path: &str) {
        self.require::<T>(path, true, true)
    }

    /**
     * Defer provider lookup until all components have been collected.
     */
    fn require<T: 'static>(&mut self, path: &str, read: bool, write: bool) {
        self.requirements.push(Requirement {
            path: path.into(),
            value_type: TypeId::of::<T>(),
            read,
            write,
        });
    }
}

/// Owner-side key for one component's resolved capabilities.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct ComponentId(u64);

/// Unlinked input. Component order does not determine provider selection.
#[derive(Default)]
pub struct StateSchema {
    components: Vec<(ComponentId, Authority, Component)>,
}

impl StateSchema {
    /**
     * Grant one reader on every collected declaration of this path.
     * Only the schema owner can supplement component declarations.
     */
    pub fn allow_read(&mut self, path: &str, authority: &Authority) -> Result<(), Error> {
        self.grant(path, *authority, false)
    }

    /**
     * Grant one writer without changing its external or temporal restrictions.
     */
    pub fn allow_write(&mut self, path: &str, authority: &Authority) -> Result<(), Error> {
        self.grant(path, *authority, true)
    }

    /**
     * Apply the same grant to all providers, preserving the linker's checks.
     */
    fn grant(&mut self, path: &str, authority: Authority, write: bool) -> Result<(), Error> {
        validate_path(path, false)?;
        let mut found = false;
        for (_, _, component) in &mut self.components {
            for definition in &mut component.definitions {
                if definition.metadata().path == path {
                    definition.grant(authority, write);
                    found = true;
                }
            }
        }
        if !found {
            return Err(Error::MissingDependency(path.into()));
        }
        Ok(())
    }

    /**
     * Associate requests with an authority chosen by the trusted owner.
     */
    pub fn add(&mut self, authority: &Authority, component: Component) -> ComponentId {
        let id = ComponentId(next_id());
        self.components.push((id, *authority, component));
        id
    }
}

pub(super) struct Registration {
    pub id: u64,
    pub path: Arc<str>,
    pub contract: Arc<dyn Contract>,
    initial: Arc<dyn Publication>,
}

/// Owner-only result of a successful link. Distribute individual bindings
/// or narrower handles to components, never this administrative object.
pub struct LinkedState {
    registry: Registry,
    registrations: BTreeMap<Arc<str>, Arc<Registration>>,
    components: BTreeMap<ComponentId, Bindings>,
}

impl LinkedState {
    /**
     * Report whether any leaves belong to this link, independent of other
     * registrations in the same registry.
     */
    pub fn is_empty(&self) -> bool {
        self.registrations.is_empty()
    }

    /**
     * Return the requested component's grants, rejecting unrelated keys.
     */
    pub fn bindings(&self, id: ComponentId) -> Result<&Bindings, Error> {
        self.components.get(&id).ok_or(Error::ForeignHandle)
    }

    /**
     * Restore the declared defaults or unavailable state of one lifetime
     * atomically. This administrative operation bypasses writer policies.
     */
    pub fn reset(&self, lifetime: StateLifetime) -> Result<(), Error> {
        let staged = self
            .registrations
            .values()
            .filter(|entry| entry.contract.metadata().lifetime == lifetime)
            .map(|entry| Staged {
                registration_id: entry.id,
                path: entry.path.clone(),
                publication: entry.initial.clone(),
                expected: None,
                changed: false,
            })
            .collect();
        capabilities::publish(&self.registry.shared, staged, true, None, None).map(|_| ())
    }
}

pub(super) struct Grant {
    pub registration: Arc<Registration>,
    pub read: bool,
    pub write: bool,
}

/// Resolved grants for a single component. Cloning delegates these same
/// capabilities. No public method returns the underlying registry.
#[derive(Clone)]
pub struct Bindings {
    pub(super) registry: Registry,
    pub(super) grants: Arc<BTreeMap<String, Grant>>,
}

impl Registry {
    /**
     * Link all declarations and requirements against a single registry.
     * Existing registrations are never implicitly adopted or replaced.
     * No user serialization or comparison runs under the store lock.
     */
    pub fn link(&self, schema: StateSchema) -> Result<LinkedState, Error> {
        let mut definitions: BTreeMap<String, Box<dyn Contract>> = BTreeMap::new();
        let mut requests = Vec::new();
        for (id, authority, component) in schema.components {
            if authority.registry_id != self.shared.id {
                return Err(Error::ForeignHandle);
            }
            requests.push((id, authority, component.requirements));
            for definition in component.definitions {
                let metadata = definition.metadata();
                let path = &metadata.path;
                validate_path(path, false)?;
                if let Some(previous) = definitions.get(path) {
                    if !metadata.shared || !previous.metadata().shared {
                        return Err(Error::DuplicateExclusiveDeclaration(path.clone()));
                    }
                    if previous.value_type() != definition.value_type() {
                        return Err(Error::TypeMismatch(path.clone()));
                    }
                    if !previous.compatible(&*definition) {
                        return Err(Error::ConflictingDeclaration(path.clone()));
                    }
                } else {
                    definitions.insert(path.clone(), definition);
                }
            }
        }

        let mut registrations = BTreeMap::new();
        for (name, mut definition) in definitions {
            let path: Arc<str> = name.into();
            let initial = definition.prepare(self.shared.id)?;
            let entry = Registration {
                id: next_id(),
                path: path.clone(),
                initial,
                contract: definition.into(),
            };
            registrations.insert(path, Arc::new(entry));
        }
        let mut components = BTreeMap::new();
        for (id, authority, requirements) in requests {
            let mut grants = BTreeMap::new();
            for request in requirements {
                let path = request.path;
                validate_path(&path, false)?;
                let registration = registrations
                    .get(path.as_str())
                    .ok_or_else(|| Error::MissingDependency(path.clone()))?;
                if request.value_type != registration.contract.value_type() {
                    return Err(Error::TypeMismatch(path));
                }
                if !registration
                    .contract
                    .metadata()
                    .permits(authority, request.read, request.write)
                {
                    return Err(Error::AccessDenied(path));
                }
                let grant = grants.entry(path).or_insert_with(|| Grant {
                    registration: registration.clone(),
                    read: false,
                    write: false,
                });
                grant.read |= request.read;
                grant.write |= request.write;
            }
            components.insert(
                id,
                Bindings {
                    registry: self.clone(),
                    grants: Arc::new(grants),
                },
            );
        }
        self.install(&registrations)?;
        Ok(LinkedState {
            registry: self.clone(),
            registrations,
            components,
        })
    }

    /**
     * Validate the entire namespace under one lock before the first insert.
     * Sorted declarations need only test their own strict ancestors.
     */
    fn install(&self, registrations: &BTreeMap<Arc<str>, Arc<Registration>>) -> Result<(), Error> {
        if registrations.is_empty() {
            return Ok(());
        }
        let mut store = self.shared.store.write().map_err(|_| Error::Poisoned)?;
        for path in registrations.keys() {
            if store.entries.contains_key(path) {
                return Err(Error::DuplicatePath(path.to_string()));
            }
            if ancestor_leaf_exists(registrations, path)
                || ancestor_leaf_exists(&store.entries, path)
                || subtree_exists(&store.entries, path)
            {
                return Err(Error::PathConflict(path.to_string()));
            }
        }
        store.generation += 1;
        store.topology = store.generation;
        for entry in registrations.values() {
            store.insert(entry.id, entry.path.clone(), entry.initial.clone());
        }
        Ok(())
    }
}
