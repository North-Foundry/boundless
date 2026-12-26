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

impl<T: 'static> WriteHandle<T> {
    /**
     * Check the declared value constraints without publishing a write.
     * Phase and registration identity are still checked at commit.
     */
    pub fn validate(&self, value: &T) -> Result<(), Error> {
        self.contract.validate(value)
    }
}

/**
 * An immutable view of the readable registrations of one component at
 * a single instant. Subsequent writes and removals do not change this view.
 */
pub struct ReadSnapshot {
    registry_id: u64,
    publications: BTreeMap<u64, (Arc<dyn Publication>, u64)>,
}

impl ReadSnapshot {
    /**
     * Clone a granted value outside the registry lock. Unavailable values
     * retain their usual uninitialized error.
     */
    pub fn read<T: Clone + 'static>(&self, handle: &ReadHandle<T>) -> Result<T, Error> {
        self.read_versioned(handle).map(|(value, _)| value)
    }

    /**
     * Read a value and its last write ID from the same immutable snapshot.
     * Initial values carry zero until the first write.
     */
    pub fn read_versioned<T: Clone + 'static>(
        &self,
        handle: &ReadHandle<T>,
    ) -> Result<(T, u64), Error> {
        if self.registry_id != handle.handle.registry_id {
            return Err(Error::ForeignHandle);
        }
        let (publication, update_id) = self
            .publications
            .get(&handle.handle.registration_id)
            .ok_or_else(|| Error::AccessDenied(handle.handle.path.to_string()))?;
        publication
            .as_any()
            .downcast_ref::<ValueEntry<T>>()
            .map(|entry| (entry.value.clone(), *update_id))
            .ok_or_else(|| {
                if publication.access().is_none() {
                    Error::UninitializedValue(handle.handle.path.to_string())
                } else {
                    Error::TypeMismatch(handle.handle.path.to_string())
                }
            })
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
    /** Test for a linked write grant without exposing a handle. */
    pub fn can_write(&self, path: &str) -> bool {
        self.grants.get(path).is_some_and(|grant| grant.write)
    }

    /**
     * Reject a registration removed or replaced since linking.
     */
    fn validate_live(&self, registration: &Registration) -> Result<(), Error> {
        let store = self
            .registry
            .shared
            .store
            .read()
            .map_err(|_| Error::Poisoned)?;
        if !store.by_id.contains_key(&registration.id) {
            return Err(stale_path(&registration.path));
        }
        Ok(())
    }

    /**
     * Check whether these capabilities belong to the supplied registry.
     */
    pub fn belongs_to(&self, registry: &Registry) -> bool {
        self.registry.same_registry(registry)
    }

    /**
     * Capture all readable grants under one lock, rejecting stale registrations.
     */
    pub fn snapshot(&self) -> Result<ReadSnapshot, Error> {
        let store = self
            .registry
            .shared
            .store
            .read()
            .map_err(|_| Error::Poisoned)?;
        let mut publications = BTreeMap::new();
        for grant in self.grants.values().filter(|grant| grant.read) {
            let registration = &grant.registration;
            let entry = store
                .by_id
                .get(&registration.id)
                .ok_or_else(|| stale_path(&registration.path))?;
            publications.insert(
                registration.id,
                (entry.publication.clone(), entry.update_id),
            );
        }
        Ok(ReadSnapshot {
            registry_id: self.registry.shared.id,
            publications,
        })
    }

    /**
     * Require a uniquely owned, externally writable cyclic process input.
     */
    pub fn validate_input(&self, path: &str) -> Result<(), Error> {
        validate_path(path, false)?;
        let grant = self
            .grants
            .get(path)
            .filter(|grant| grant.write)
            .ok_or_else(|| Error::AccessDenied(path.into()))?;
        self.validate_live(&grant.registration)?;
        let metadata = grant.registration.contract.metadata();
        if metadata.lifetime != StateLifetime::ProcessInput
            || !matches!(metadata.access, Access::WriteOnly | Access::ReadWrite)
            || metadata.writers.len() != 1
            || metadata.policy != WritePolicy::Anytime
        {
            return Err(Error::AccessDenied(path.into()));
        }
        Ok(())
    }

    /**
     * Require an externally readable effective state suitable for output.
     */
    pub fn validate_output(&self, path: &str) -> Result<(), Error> {
        validate_path(path, false)?;
        let grant = self
            .grants
            .get(path)
            .filter(|grant| grant.read)
            .ok_or_else(|| Error::AccessDenied(path.into()))?;
        self.validate_live(&grant.registration)?;
        let metadata = grant.registration.contract.metadata();
        if !matches!(
            metadata.lifetime,
            StateLifetime::Runtime | StateLifetime::Configuration
        ) || !matches!(metadata.access, Access::ReadOnly | Access::ReadWrite)
        {
            return Err(Error::AccessDenied(path.into()));
        }
        Ok(())
    }

    /**
     * Require a uniquely owned runtime state published for external reading.
     */
    pub fn validate_runtime_writer(&self, path: &str) -> Result<(), Error> {
        validate_path(path, false)?;
        let grant = self
            .grants
            .get(path)
            .filter(|grant| grant.write)
            .ok_or_else(|| Error::AccessDenied(path.into()))?;
        self.validate_live(&grant.registration)?;
        let metadata = grant.registration.contract.metadata();
        if metadata.lifetime != StateLifetime::Runtime
            || metadata.access != Access::ReadOnly
            || metadata.writers.len() != 1
            || metadata.policy != WritePolicy::Anytime
        {
            return Err(Error::AccessDenied(path.into()));
        }
        Ok(())
    }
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
     * Stage an unavailable process input. A failed clear aborts the batch.
     */
    pub fn clear<T: 'static>(&mut self, writer: &WriteHandle<T>) -> Result<(), Error> {
        let mut transaction = self.0.take().ok_or(Error::TransactionAborted)?;
        let metadata = writer.contract.metadata();
        let handle = &writer.target.handle;
        if metadata.lifetime != StateLifetime::ProcessInput {
            return Err(Error::AccessDenied(handle.path.to_string()));
        }
        transaction.stage(handle, (), |_| {
            Arc::new(Unavailable {
                policy: metadata.policy,
            })
        })?;
        self.0 = Some(transaction);
        Ok(())
    }

    /**
     * Apply every accepted write in one generation or leave all values unchanged.
     */
    pub fn commit(self) -> Result<(), Error> {
        self.commit_versioned().map(|_| ())
    }

    /**
     * Return the registry-local write ID shared by all staged leaves, even
     * for equal values. Empty transactions return zero and write no leaves.
     */
    pub fn commit_versioned(self) -> Result<u64, Error> {
        self.commit_unless_cancelled(None)
    }

    /** Test revocation under the publication lock, after any lock contention.
     * The final acquire load is the admission point for this transaction.
     */
    pub fn commit_unless_cancelled(
        self,
        cancelled: Option<&std::sync::atomic::AtomicBool>,
    ) -> Result<u64, Error> {
        let transaction = self.0.ok_or(Error::TransactionAborted)?;
        publish(
            &transaction.shared,
            transaction.staged,
            false,
            cancelled,
            None,
        )
    }

    /// Benchmark the publication boundary after applying the complete image
    /// and before releasing the registry write lock to readers.
    #[cfg(feature = "process-timing")]
    pub fn commit_timed(self) -> Result<std::time::Instant, Error> {
        let transaction = self.0.ok_or(Error::TransactionAborted)?;
        publish_observed(
            &transaction.shared,
            transaction.staged,
            false,
            None,
            None,
            std::time::Instant::now,
        )
        .map(|(_, at)| at)
    }
}

/**
 * Use the registry's final locked commit path for schema updates. Check all
 * registration identities and current policies before changing visibility.
 * An authorized input writer may explicitly withdraw an unavailable measurement.
 */
pub(super) fn publish(
    shared: &Shared,
    staged: Vec<Staged>,
    reset: bool,
    cancelled: Option<&std::sync::atomic::AtomicBool>,
    closed: Option<&output::Handoff>,
) -> Result<u64, Error> {
    publish_observed(shared, staged, reset, cancelled, closed, || ()).map(|(id, ())| id)
}

fn publish_observed<T>(
    shared: &Shared,
    mut staged: Vec<Staged>,
    reset: bool,
    cancelled: Option<&std::sync::atomic::AtomicBool>,
    closed: Option<&output::Handoff>,
    observe: fn() -> T,
) -> Result<(u64, T), Error> {
    if staged.is_empty() {
        return Ok((0, observe()));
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
    if cancelled.is_some_and(|flag| flag.load(std::sync::atomic::Ordering::Acquire)) {
        return Err(Error::TransactionAborted);
    }
    commit_locked(&mut store, &mut staged, closed)?;
    if topology {
        store.topology = store.generation;
    }
    Ok((store.update_id, observe()))
}

impl OutputReceipt {
    /**
     * Publish a uniquely owned, externally read-only runtime integer locally
     * after its mapped handoff has closed. The ordinary validation and phase
     * rules still apply. The update receives no transmission acknowledgement.
     */
    pub fn write_closed(&self, writer: &WriteHandle<i64>, value: i64) -> Result<(), Error> {
        let metadata = writer.contract.metadata();
        if metadata.lifetime != StateLifetime::Runtime
            || metadata.access != Access::ReadOnly
            || metadata.writers.len() != 1
            || metadata.policy != WritePolicy::Anytime
        {
            return Err(Error::AccessDenied(writer.target.handle.path.to_string()));
        }
        if self.handoff.registry_id() != writer.target.registry.shared.id {
            return Err(Error::ForeignHandle);
        }
        let mut transaction = AuthorizedTransaction::new(&writer.target.registry);
        transaction.set(writer, value)?;
        let transaction = transaction.0.expect("successfully staged write");
        publish(
            &transaction.shared,
            transaction.staged,
            false,
            None,
            Some(&self.handoff),
        )
        .map(|_| ())
    }
}
