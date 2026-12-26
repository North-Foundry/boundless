//! Typed declarations and immutable, owner-issued grants.

use super::{Error, Publication, Registry, ValueEntry, next_id};
use serde::Serialize;
use std::{
    any::{Any, TypeId},
    collections::BTreeSet,
    sync::Arc,
};

/// External visibility is independent of grants to internal components.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum Access {
    #[default]
    Internal,
    ReadOnly,
    WriteOnly,
    ReadWrite,
}

/// Reset group selected explicitly by the owner.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum StateLifetime {
    Configuration,
    #[default]
    Program,
    Runtime,
    /// Must start unavailable until the first accepted sample.
    ProcessInput,
}

/// The owner updates the phase under the registry write lock.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum Phase {
    #[default]
    Configuration,
    Idle,
    Active,
}

/// Phase required when a transaction takes effect.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum WritePolicy {
    ConfigurationOnly,
    WhileIdle,
    #[default]
    Anytime,
}

impl WritePolicy {
    /**
     * Idle and configuration are distinct owner assertions.
     */
    pub(super) fn permits(self, phase: Phase) -> bool {
        match self {
            Self::Anytime => true,
            Self::ConfigurationOnly => phase == Phase::Configuration,
            Self::WhileIdle => phase == Phase::Idle,
        }
    }
}

/// Opaque identity issued by a registry owner. Copying one delegates its identity.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
pub struct Authority {
    pub(super) registry_id: u64,
    id: u64,
    pub(super) external: bool,
}

impl Registry {
    /**
     * Issue an internal identity without any implicit permission.
     */
    pub fn authority(&self) -> Authority {
        Authority {
            registry_id: self.shared.id,
            id: next_id(),
            external: false,
        }
    }

    /**
     * Issue an identity additionally constrained by external visibility.
     */
    pub fn external_authority(&self) -> Authority {
        Authority {
            external: true,
            ..self.authority()
        }
    }

    /**
     * Change the trusted phase atomically relative to applying a batch.
     */
    pub fn set_phase(&self, phase: Phase) -> Result<(), Error> {
        self.shared
            .store
            .write()
            .map_err(|_| Error::Poisoned)?
            .phase = phase;
        Ok(())
    }
}

#[derive(Default, PartialEq)]
pub(super) struct Metadata {
    pub path: String,
    pub shared: bool,
    pub lifetime: StateLifetime,
    pub access: Access,
    pub policy: WritePolicy,
    unit: Option<String>,
    pub(super) readers: BTreeSet<Authority>,
    pub(super) writers: BTreeSet<Authority>,
}

impl Metadata {
    /**
     * A public read uses the same visibility as external snapshots. Writes
     * always require an explicit grant, including for public read/write leaves.
     */
    pub(super) fn permits(&self, authority: Authority, read: bool, write: bool) -> bool {
        let readable = if authority.external {
            matches!(self.access, Access::ReadOnly | Access::ReadWrite)
        } else {
            self.readers.contains(&authority)
        };
        let writable = self.writers.contains(&authority)
            && (!authority.external
                || matches!(self.access, Access::WriteOnly | Access::ReadWrite));
        (!read || readable) && (!write || writable)
    }
}

/// A typed leaf contract. Defaults to exclusive, internal, program lifetime
/// with no readers or writers. Every bound must serialize as a finite value.
pub struct StateDefinition<T> {
    metadata: Metadata,
    initial: Option<T>,
    range: Option<(T, T)>,
    within: fn(&T, &T, &T) -> bool,
    allowed: Option<Vec<T>>,
}

impl<T> StateDefinition<T> {
    /**
     * Declare an initialized state. Its initial publication is reused on reset.
     */
    pub fn new(path: impl Into<String>, value: T) -> Self {
        Self {
            initial: Some(value),
            ..Self::uninitialized(path)
        }
    }

    /**
     * Declare a typed leaf with no available value.
     */
    pub fn uninitialized(path: impl Into<String>) -> Self {
        Self {
            metadata: Metadata {
                path: path.into(),
                ..Default::default()
            },
            initial: None,
            range: None,
            within: |_, _, _| true,
            allowed: None,
        }
    }

    /**
     * Permit another explicitly shared, identical declaration.
     */
    pub fn shared(mut self) -> Self {
        self.metadata.shared = true;
        self
    }

    /**
     * Attach an exact unit label. No conversions are performed.
     */
    pub fn unit(mut self, unit: impl Into<String>) -> Self {
        self.metadata.unit = Some(unit.into());
        self
    }

    /**
     * Select the reset group.
     */
    pub fn lifetime(mut self, lifetime: StateLifetime) -> Self {
        self.metadata.lifetime = lifetime;
        self
    }

    /**
     * Select the visibility of the leaf to external consumers.
     */
    pub fn external_access(mut self, access: Access) -> Self {
        self.metadata.access = access;
        self
    }

    /**
     * Select a commit-time phase constraint.
     */
    pub fn write_policy(mut self, policy: WritePolicy) -> Self {
        self.metadata.policy = policy;
        self
    }

    /**
     * Grant an internal authority permission to request a reader.
     */
    pub fn allow_read(mut self, authority: &Authority) -> Self {
        self.metadata.readers.insert(*authority);
        self
    }

    /**
     * Grant permission to request a writer, subject to visibility and phase.
     */
    pub fn allow_write(mut self, authority: &Authority) -> Self {
        self.metadata.writers.insert(*authority);
        self
    }

    /**
     * Require an inclusive interval. Ordered bounds are checked during linking.
     */
    pub fn range(mut self, min: T, max: T) -> Self
    where
        T: PartialOrd,
    {
        self.range = Some((min, max));
        self.within = |lo, x, hi| lo <= x && x <= hi;
        self
    }

    /**
     * Restrict values to a nonempty set. Order and duplicates do not matter.
     */
    pub fn allowed(mut self, values: impl IntoIterator<Item = T>) -> Self {
        self.allowed = Some(values.into_iter().collect());
        self
    }
}

/// Type erasure is confined to the heterogeneous setup table. Equality
/// and validation operate on T, even for lossy JSON representations.
pub(super) trait Contract: Send + Sync {
    fn metadata(&self) -> &Metadata;
    fn grant(&mut self, authority: Authority, write: bool);
    fn value_type(&self) -> TypeId;
    fn as_any(&self) -> &dyn Any;
    fn compatible(&self, other: &dyn Contract) -> bool;
    fn validate(&self, value: &dyn Any) -> Result<(), Error>;
    fn prepare(&mut self, registry_id: u64) -> Result<Arc<dyn Publication>, Error>;
}

impl<T: Serialize + PartialEq + Send + Sync + 'static> Contract for StateDefinition<T> {
    /**
     * Expose the type-independent contract during linking.
     */
    fn metadata(&self) -> &Metadata {
        &self.metadata
    }
    /**
     * Apply owner-issued permissions before comparing shared definitions.
     */
    fn grant(&mut self, authority: Authority, write: bool) {
        if write {
            self.metadata.writers.insert(authority);
        } else {
            self.metadata.readers.insert(authority);
        }
    }
    /**
     * Bind exactly the declared Rust type.
     */
    fn value_type(&self) -> TypeId {
        TypeId::of::<T>()
    }
    /**
     * Support checked downcasting of declarations.
     */
    fn as_any(&self) -> &dyn Any {
        self
    }
    /**
     * Compare grants and declarative constraints before consuming defaults.
     */
    fn compatible(&self, other: &dyn Contract) -> bool {
        let Some(other) = other.as_any().downcast_ref::<Self>() else {
            return false;
        };
        self.metadata == other.metadata
            && self.initial == other.initial
            && self.range == other.range
            && match (&self.allowed, &other.allowed) {
                (None, None) => true,
                (Some(a), Some(b)) => {
                    a.iter().all(|v| b.contains(v)) && b.iter().all(|v| a.contains(v))
                }
                _ => false,
            }
    }
    /**
     * Validate a prospective typed publication before staging.
     */
    fn validate(&self, value: &dyn Any) -> Result<(), Error> {
        let value = value
            .downcast_ref::<T>()
            .ok_or_else(|| Error::TypeMismatch(self.metadata.path.clone()))?;
        if self
            .range
            .as_ref()
            .is_some_and(|(lo, hi)| !(self.within)(lo, value, hi))
            || self
                .allowed
                .as_ref()
                .is_some_and(|values| !values.contains(value))
        {
            return Err(Error::InvalidValue(self.metadata.path.clone()));
        }
        Ok(())
    }
    /**
     * Validate grant origins, constraints and defaults outside all store locks.
     */
    fn prepare(&mut self, registry_id: u64) -> Result<Arc<dyn Publication>, Error> {
        let m = &self.metadata;
        if m.readers
            .iter()
            .chain(&m.writers)
            .any(|a| a.registry_id != registry_id)
        {
            return Err(Error::ForeignHandle);
        }
        let invalid = || Error::InvalidValue(m.path.clone());
        let serialize = |v: &T| crate::serializer::to_value(v).map_err(|_| invalid());
        if let Some((lo, hi)) = &self.range {
            serialize(lo)?;
            serialize(hi)?;
            if !(self.within)(lo, lo, hi) {
                return Err(invalid());
            }
        }
        if let Some(values) = &self.allowed {
            if values.is_empty() {
                return Err(invalid());
            }
            for value in values {
                serialize(value)?;
                self.validate(value)?;
            }
        }
        if let Some(value) = self.initial.take() {
            if m.lifetime == StateLifetime::ProcessInput {
                return Err(invalid());
            }
            self.validate(&value)?;
            let json = serialize(&value)?;
            Ok(Arc::new(super::SchemaValue {
                entry: ValueEntry { value, json },
                access: m.access,
                policy: m.policy,
            }))
        } else {
            Ok(Arc::new(super::Unavailable { policy: m.policy }))
        }
    }
}
