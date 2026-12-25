//! Typed capabilities with no public conversion to administrative handles.

use super::{definition::Contract, linking::Registration, *};

/// Read one typed value without receiving registry administration.
///
/// ```compile_fail
/// fn escalate(reader: boundless_state::ReadHandle<u32>) {
///     reader.write(1).unwrap();
/// }
/// ```
///
/// ```compile_fail
/// fn stage(reader: &boundless_state::ReadHandle<u32>, tx: &mut boundless_state::AuthorizedTransaction) {
///     tx.set(reader, 1).unwrap();
/// }
/// ```
#[derive(Clone)]
pub struct ReadHandle<T> {
    registry: Registry,
    handle: Handle<T>,
}

impl<T: Clone + 'static> ReadHandle<T> {
    /**
     * Clone outside the store lock. Missing input and stale identity are distinct.
     */
    pub fn read(&self) -> Result<T, Error> {
        self.handle.read(&self.registry)
    }
}

/// A writer has no public read method or access to the wrapped handle.
///
/// ```compile_fail
/// fn disclose(writer: boundless_state::WriteHandle<bool>) {
///     writer.read().unwrap();
/// }
/// ```
#[derive(Clone)]
pub struct WriteHandle<T> {
    target: ReadHandle<T>,
    contract: Arc<dyn Contract>,
}

impl<T: Serialize + Send + Sync + 'static> WriteHandle<T> {
    /**
     * Execute one validated write with the same checks as a multi-leaf update.
     */
    pub fn write(&self, value: T) -> Result<(), Error> {
        let mut transaction = AuthorizedTransaction::new(&self.target.registry);
        transaction.set(self, value)?;
        transaction.commit()
    }
}

/// A combined grant can delegate either narrower capability independently.
#[derive(Clone)]
pub struct ReadWriteHandle<T>(WriteHandle<T>);

impl<T> ReadWriteHandle<T> {
    /**
     * Borrow only the read capability.
     */
    pub fn reader(&self) -> &ReadHandle<T> {
        &self.0.target
    }
    /**
     * Borrow only the write capability.
     */
    pub fn writer(&self) -> &WriteHandle<T> {
        &self.0
    }
}

impl<T: Clone + Serialize + Send + Sync + 'static> ReadWriteHandle<T> {
    /**
     * Read the current typed publication.
     */
    pub fn read(&self) -> Result<T, Error> {
        self.reader().read()
    }
    /**
     * Apply a checked single-leaf update.
     */
    pub fn write(&self, value: T) -> Result<(), Error> {
        self.writer().write(value)
    }
}

impl Bindings {
    /**
     * Inspect only the lifetimes of linked dependencies when validating
     * whether an execution environment can supply them.
     */
    pub fn lifetimes(&self) -> impl Iterator<Item = (&str, StateLifetime)> {
        self.grants.iter().map(|(path, grant)| {
            (
                path.as_str(),
                grant.registration.contract.metadata().lifetime,
            )
        })
    }

    /**
     * Resolve only linked requirements. A matching path with a different
     * type cannot manufacture a handle for another Rust representation.
     */
    fn resolve<T: 'static>(
        &self,
        path: &str,
        read: bool,
        write: bool,
    ) -> Result<&Registration, Error> {
        validate_path(path, false)?;
        let grant = self
            .grants
            .get(path)
            .ok_or_else(|| Error::AccessDenied(path.into()))?;
        if (read && !grant.read) || (write && !grant.write) {
            return Err(Error::AccessDenied(path.into()));
        }
        if grant.registration.contract.value_type() != std::any::TypeId::of::<T>() {
            return Err(Error::TypeMismatch(path.into()));
        }
        Ok(&grant.registration)
    }

    /**
     * Reuse the invariant legacy handle without exposing it.
     */
    fn target<T>(&self, registration: &Registration) -> ReadHandle<T> {
        ReadHandle {
            registry: self.registry.clone(),
            handle: Handle {
                registry_id: self.registry.shared.id,
                registration_id: registration.id,
                path: registration.path.clone(),
                marker: PhantomData,
            },
        }
    }

    /**
     * Obtain only the read side of a declared dependency.
     */
    pub fn read<T: 'static>(&self, path: &str) -> Result<ReadHandle<T>, Error> {
        Ok(self.target(self.resolve::<T>(path, true, false)?))
    }

    /**
     * Obtain only the write side of a declared dependency.
     */
    pub fn write<T: 'static>(&self, path: &str) -> Result<WriteHandle<T>, Error> {
        let registration = self.resolve::<T>(path, false, true)?;
        Ok(WriteHandle {
            target: self.target(registration),
            contract: registration.contract.clone(),
        })
    }

    /**
     * Require both permissions, even when requested separately.
     */
    pub fn read_write<T: 'static>(&self, path: &str) -> Result<ReadWriteHandle<T>, Error> {
        let registration = self.resolve::<T>(path, true, true)?;
        Ok(ReadWriteHandle(WriteHandle {
            target: self.target(registration),
            contract: registration.contract.clone(),
        }))
    }

    /**
     * Start a batch for writers issued by this registry. Possession of each
     * writer is the authority for that leaf.
     */
    pub fn transaction(&self) -> AuthorizedTransaction {
        AuthorizedTransaction::new(&self.registry)
    }
}

/// A failed stage aborts the entire batch, even if its caller ignores the error.
pub struct AuthorizedTransaction(Option<Transaction>);

impl AuthorizedTransaction {
    /**
     * Reuse the legacy transaction's duplicate tracking and cached publications.
     */
    fn new(registry: &Registry) -> Self {
        Self(Some(registry.transaction()))
    }

    /**
     * Validate before staging. Authority is tied to an immutable registration,
     * whose identity and phase will be rechecked under the commit lock.
     */
    pub fn set<T: Serialize + Send + Sync + 'static>(
        &mut self,
        writer: &WriteHandle<T>,
        value: T,
    ) -> Result<(), Error> {
        let mut transaction = self.0.take().ok_or(Error::TransactionAborted)?;
        let handle = &writer.target.handle;
        if handle.registry_id != transaction.shared.id {
            return Err(Error::ForeignHandle);
        }
        writer.contract.validate(&value)?;
        let metadata = writer.contract.metadata();
        transaction
            .stage(handle, value, |entry| {
                Arc::new(SchemaValue {
                    entry,
                    access: metadata.access,
                    policy: metadata.policy,
                })
            })
            .map_err(|error| match error {
                Error::Serialization(_) => Error::InvalidValue(handle.path().into()),
                other => other,
            })?;
        self.0 = Some(transaction);
        Ok(())
    }

    /**
     * Apply every accepted write in one generation or leave all values unchanged.
     */
    pub fn commit(self) -> Result<(), Error> {
        let transaction = self.0.ok_or(Error::TransactionAborted)?;
        publish(&transaction.shared, transaction.staged, false)
    }
}

/**
 * Use the registry's final locked commit path for schema updates. Check all
 * registration identities and current policies before changing visibility.
 * Only administrative resets can restore an unavailable publication.
 */
pub(super) fn publish(shared: &Shared, mut staged: Vec<Staged>, reset: bool) -> Result<(), Error> {
    if staged.is_empty() {
        return Ok(());
    }
    let mut store = shared.store.write().map_err(|_| Error::Poisoned)?;
    let mut topology = false;
    for update in &mut staged {
        let entry = current_entry(&store, update)?;
        if !reset && !update.publication.policy().permits(store.phase) {
            return Err(Error::InvalidWritePhase(update.path.to_string()));
        }
        let availability_changed =
            entry.publication.access().is_some() != update.publication.access().is_some();
        topology |= availability_changed;
        update.changed =
            availability_changed || entry.publication.json() != update.publication.json();
    }
    commit_locked(&mut store, &mut staged);
    if topology {
        store.topology = store.generation;
    }
    drop(store);
    Ok(())
}
