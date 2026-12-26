//! Owner-side collection and linking, independent of any loaded source.

use std::{
    collections::HashMap,
    sync::{Arc, Mutex, MutexGuard, Weak},
};

use boundless_gcode::{Dialect, InstructionSelector, SchemaError};
use boundless_sdk::{
    AxisSpace,
    state::{
        Authority, Bindings, Component, ComponentId, Error, ExternalView, LinkedState, Phase,
        Registry, StateLifetime, StateSchema,
    },
};
use thiserror::Error;

use crate::{InstructionContext, RuntimeError};

/// A rejected configuration never yields a usable runtime.
#[derive(Debug, Error)]
pub enum SetupError {
    #[error("invalid machine axes")]
    InvalidAxes,
    #[error(transparent)]
    Dialect(#[from] SchemaError),
    #[error("unknown instruction for state grant: {0}")]
    UnknownInstruction(String),
    #[error(transparent)]
    State(#[from] Error),
    #[error("physical state cannot be used during preparation: {0}")]
    DynamicState(String),
}

/// Configuration capability retained by the application until linking.
pub struct RuntimeBuilder {
    names: Vec<String>,
    axes: AxisSpace,
    dialect: Dialect<InstructionContext>,
    registry: Registry,
    schema: StateSchema,
    grants: Vec<(Authority, String, bool)>,
    instructions: HashMap<InstructionSelector, (Authority, ComponentId, bool)>,
}

impl RuntimeBuilder {
    /**
     * Resolve an owner-selected exact code or bare address at setup only.
     */
    fn authority_for(&self, name: &str) -> Result<Authority, SetupError> {
        let selector =
            InstructionSelector::exact(name).or_else(|_| InstructionSelector::address(name))?;
        self.instructions
            .get(&selector)
            .map(|p| p.0)
            .ok_or_else(|| SetupError::UnknownInstruction(name.into()))
    }

    /**
     * Grant one handler permission to request a typed reader.
     */
    pub fn allow_read(&mut self, selector: &str, path: &str) -> Result<(), SetupError> {
        self.grants
            .push((self.authority_for(selector)?, path.into(), false));
        Ok(())
    }

    /**
     * Grant one handler permission to request a phase-checked writer.
     */
    pub fn allow_write(&mut self, selector: &str, path: &str) -> Result<(), SetupError> {
        self.grants
            .push((self.authority_for(selector)?, path.into(), true));
        Ok(())
    }

    /**
     * Mint an identity for an application component outside the dialect.
     */
    pub fn authority(&self) -> Authority {
        self.registry.authority()
    }

    /**
     * Collect application state alongside instruction contributions.
     */
    pub fn add_component(&mut self, authority: &Authority, component: Component) -> ComponentId {
        self.schema.add(authority, component)
    }

    /**
     * Link all components atomically in a private registry. Only after every
     * preparation-time dependency is supported can this instance escape.
     */
    pub fn link(mut self) -> Result<Runtime, SetupError> {
        for (authority, path, write) in self.grants {
            if write {
                self.schema.allow_write(&path, &authority)?;
            } else {
                self.schema.allow_read(&path, &authority)?;
            }
        }
        let state = self.registry.link(self.schema)?;
        let mut bindings = HashMap::new();
        for (selector, (_, id, executable)) in self.instructions {
            let grants = state.bindings(id)?;
            for (path, lifetime) in grants.lifetimes() {
                if !executable
                    && matches!(
                        lifetime,
                        StateLifetime::ProcessInput | StateLifetime::Runtime
                    )
                {
                    return Err(SetupError::DynamicState(path.into()));
                }
            }
            bindings.insert(
                selector,
                HandlerBindings {
                    grants: grants.clone(),
                    executable,
                },
            );
        }
        self.registry.set_phase(Phase::Idle)?;
        Ok(Runtime {
            inner: Arc::new(Environment {
                names: self.names,
                axes: self.axes,
                dialect: self.dialect,
                bindings,
                state,
                registry: self.registry,
                run: Mutex::new(Weak::new()),
            }),
        })
    }
}

/// A configured machine's program preparation environment. A fresh factory
/// call creates a fresh registry even when the axis names are identical.
pub struct Runtime {
    pub(crate) inner: Arc<Environment>,
}

impl Runtime {
    /** Audit configured physical output paths before permitting lookahead. */
    pub fn prepares_write(&self, path: &str) -> bool {
        self.inner
            .bindings
            .values()
            .any(|handler| !handler.executable && handler.grants.can_write(path))
    }

    /**
     * Build a dialect without supplementary application grants.
     */
    pub fn new(
        names: &[String],
        factory: impl FnOnce(&AxisSpace) -> Result<Dialect<InstructionContext>, SchemaError>,
    ) -> Result<Self, SetupError> {
        Self::builder(names, factory)?.link()
    }

    /**
     * Collect each declaration once, without giving handlers any authority.
     */
    pub fn builder(
        names: &[String],
        factory: impl FnOnce(&AxisSpace) -> Result<Dialect<InstructionContext>, SchemaError>,
    ) -> Result<RuntimeBuilder, SetupError> {
        let mut axes = AxisSpace::builder();
        for name in names {
            axes = axes.linear(name);
        }
        let axes = axes.build().map_err(|_| SetupError::InvalidAxes)?;
        let dialect = factory(&axes)?;
        let registry = Registry::new();
        let mut schema = StateSchema::default();
        let mut instructions = HashMap::new();
        for (handler, definition) in dialect.instructions() {
            let mut component = Component::default();
            handler.declare_states(&mut component);
            let authority = registry.authority();
            let id = schema.add(&authority, component);
            instructions.insert(
                definition.selector().clone(),
                (authority, id, handler.executable()),
            );
        }
        Ok(RuntimeBuilder {
            names: names.to_vec(),
            axes,
            dialect,
            registry,
            schema,
            grants: Vec::new(),
            instructions,
        })
    }

    /**
     * Return the exact axis order used by the factory.
     */
    pub fn axis_names(&self) -> &[String] {
        &self.inner.names
    }

    /**
     * Give the machine owner access to the linked registry for process mapping.
     * Instruction handlers receive only their own linked grants.
     */
    pub fn registry(&self) -> Registry {
        self.inner.registry.clone()
    }

    /**
     * Observe explicitly public programmed values, never physical feedback.
     */
    pub fn external(&self) -> ExternalView {
        self.inner.registry.external()
    }

    /**
     * Obtain bindings for an application component added by the owner.
     * Handler component keys are private.
     */
    pub fn bindings(&self, id: ComponentId) -> Result<&Bindings, Error> {
        self.inner.state.bindings(id)
    }
}

pub(crate) struct HandlerBindings {
    pub grants: Bindings,
    pub executable: bool,
}

pub(crate) struct Environment {
    names: Vec<String>,
    pub axes: AxisSpace,
    pub dialect: Dialect<InstructionContext>,
    pub bindings: HashMap<InstructionSelector, HandlerBindings>,
    registry: Registry,
    state: LinkedState,
    run: Mutex<Weak<()>>,
}

impl Environment {
    /**
     * Exclude overlapping resets on a stateful machine. Stateless programs
     * retain concurrent execution with completely independent modal fields.
     */
    pub fn enter(&self, owner: &Arc<()>) -> Result<Option<RunGuard<'_>>, RuntimeError> {
        if self.state.is_empty() {
            return Ok(None);
        }
        let lock = self.run.try_lock().map_err(|_| RuntimeError::Busy)?;
        let resume = lock.upgrade().is_some();
        if resume && !lock.ptr_eq(&Arc::downgrade(owner)) {
            return Err(RuntimeError::Busy);
        }
        self.registry.set_phase(Phase::Active)?;
        let mut guard = RunGuard {
            registry: &self.registry,
            _lock: lock,
        };
        if !resume {
            self.state.reset(StateLifetime::Program)?;
            *guard._lock = Arc::downgrade(owner);
        }
        Ok(Some(guard))
    }
}

pub(crate) struct RunGuard<'a> {
    registry: &'a Registry,
    _lock: MutexGuard<'a, Weak<()>>,
}

impl Drop for RunGuard<'_> {
    /**
     * Release preparation ownership on normal drain, cancellation or error.
     */
    fn drop(&mut self) {
        let _ = self.registry.set_phase(Phase::Idle);
    }
}
