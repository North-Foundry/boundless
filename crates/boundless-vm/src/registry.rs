use std::collections::BTreeMap;
use std::collections::btree_map::Entry;
use std::sync::Arc;

use boundless_bytecode::{HostFunctionSignature, Program, Value, ValueType};
use thiserror::Error;

use crate::host::HostOutcome;
use crate::linked::LinkedHost;

/**
 * A non-capturing host function implementation stored by a [`HostRegistry`].
 *
 * The handler receives the application-defined mutable context, arguments in
 * signature order, and mutable result storage in signature order. Handlers are
 * plain function pointers, so they cannot capture environments or closures.
 * Application state shared across handlers belongs in the context type `C`
 * supplied when the linked program executes. All functions in one registry
 * therefore share the same context type.
 *
 * Handlers are trusted application code. The registry does not enforce
 * allocation freedom, termination, thread safety, or rollback of externally
 * observable side effects. A handler that returns [`HostOutcome::WouldBlock`]
 * must not have committed externally observable effects for that invocation.
 *
 * Every result slot is `None` before an invocation. A handler returning
 * [`HostOutcome::Completed`] must set each declared result to `Some(value)`
 * with the declared type. Missing initialization or a type mismatch faults the
 * VM; partial values written before `WouldBlock` or `Failed` are not committed
 * or retained for a later attempt.
 */
pub type HostHandler<C> =
    fn(context: &mut C, arguments: &[Value], results: &mut [Option<Value>]) -> HostOutcome;

/// One registered host function signature and implementation.
struct RegisteredHost<C> {
    signature: HostFunctionSignature,
    handler: HostHandler<C>,
}

/// A mutable collection of arbitrarily named host functions for one context type.
///
/// Registries are independent values with no global state. An empty registry is
/// valid and links programs that contain no host imports. Registration may
/// allocate and is intended as configuration before execution.
///
/// The registry owns immutable signatures and stateless handler pointers. It
/// does not perform symbolic lookup during VM execution; [`HostRegistry::link`]
/// resolves every import into a program-local dispatch table before execution.
pub struct HostRegistry<C> {
    functions: BTreeMap<String, RegisteredHost<C>>,
}

impl<C> Default for HostRegistry<C> {
    /**
     * Construct an empty host registry.
     */
    fn default() -> Self {
        Self::new()
    }
}

impl<C> HostRegistry<C> {
    /**
     * Construct an empty registry with no predefined functions.
     */
    pub fn new() -> Self {
        Self {
            functions: BTreeMap::new(),
        }
    }

    /**
     * Return the number of registered functions.
     */
    pub fn len(&self) -> usize {
        self.functions.len()
    }

    /**
     * Report whether no functions are registered.
     */
    pub fn is_empty(&self) -> bool {
        self.functions.is_empty()
    }

    /**
     * Register one named function, its immutable signature, and its handler.
     *
     * Function names are arbitrary non-empty strings; no namespace is reserved
     * or interpreted. Registering an empty name returns
     * [`HostRegistrationError::EmptyName`]. Registering a name that already
     * exists returns [`HostRegistrationError::DuplicateName`] without replacing
     * the existing signature or handler. Failed registration leaves the
     * registry unchanged.
     *
     * [`HostFunctionSignature`] values are valid for every combination of typed
     * parameters and return values, including zero-length signatures, so no
     * additional signature-metadata rejection is required here.
     */
    pub fn register(
        &mut self,
        name: impl Into<String>,
        signature: HostFunctionSignature,
        handler: HostHandler<C>,
    ) -> Result<(), HostRegistrationError> {
        let name = name.into();
        if name.is_empty() {
            return Err(HostRegistrationError::EmptyName);
        }

        match self.functions.entry(name) {
            Entry::Occupied(entry) => Err(HostRegistrationError::DuplicateName {
                name: entry.key().clone(),
            }),
            Entry::Vacant(entry) => {
                entry.insert(RegisteredHost { signature, handler });
                Ok(())
            }
        }
    }

    /**
     * Resolve every symbolic host import in a program into an immutable,
     * program-bound dispatch table without invoking any handler.
     *
     * Imports are resolved in program import order. Handler indices in the
     * linked dispatch table therefore match the program's local import indices,
     * independently of registry order or which other functions are registered.
     * Parameter and return signatures must match exactly in count, type, and
     * order; no implicit conversions exist. A missing function or a signature
     * mismatch returns [`HostLinkError`] before any execution-side state is
     * created.
     *
     * The returned [`LinkedHost`] retains the supplied immutable program and a
     * snapshot of its resolved handlers. Subsequent registry changes cannot
     * alter it.
     *
     * # Complexity
     *
     * For `I` imports, `R` registered functions, and maximum name length `L`,
     * linking performs `I` ordered-map lookups taking `O(I log R * L)` time in
     * the worst case and allocates one handler vector holding `I` function
     * pointers.
     */
    pub fn link(&self, program: &Arc<Program>) -> Result<LinkedHost<C>, HostLinkError> {
        let imports = program.host_imports();
        let mut handlers = Vec::with_capacity(imports.len());

        for (import_index, import) in imports.iter().enumerate() {
            let Some(registered) = self.functions.get(import.name()) else {
                return Err(HostLinkError::MissingFunction {
                    import_index,
                    name: import.name().to_owned(),
                });
            };

            let expected = import.signature();
            let registered_signature = &registered.signature;
            if expected.parameter_types() != registered_signature.parameter_types() {
                return Err(HostLinkError::ParameterMismatch {
                    import_index,
                    name: import.name().to_owned(),
                    expected: expected.parameter_types().to_vec(),
                    registered: registered_signature.parameter_types().to_vec(),
                });
            }
            if expected.return_types() != registered_signature.return_types() {
                return Err(HostLinkError::ReturnMismatch {
                    import_index,
                    name: import.name().to_owned(),
                    expected: expected.return_types().to_vec(),
                    registered: registered_signature.return_types().to_vec(),
                });
            }

            handlers.push(registered.handler);
        }

        Ok(LinkedHost::new(Arc::clone(program), handlers))
    }
}

/// A rejected host function registration.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum HostRegistrationError {
    /// The supplied function name was empty.
    #[error("host function name must not be empty")]
    EmptyName,
    /// A function with the same exact symbolic name was already registered.
    #[error("host function `{name}` is already registered")]
    DuplicateName {
        /// Rejected duplicate symbolic name.
        name: String,
    },
}

/// A failure while resolving a program's host imports against a registry.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum HostLinkError {
    /// The program requires a symbolic function that is not registered.
    #[error("host import {import_index} requires missing function `{name}`")]
    MissingFunction {
        /// Program-local index of the unresolved import.
        import_index: usize,
        /// Symbolic name required by the program.
        name: String,
    },
    /// A registered function's parameter types differ from the import signature.
    #[error(
        "host import {import_index} (`{name}`) has incompatible parameters: expected {expected:?}, registered {registered:?}"
    )]
    ParameterMismatch {
        /// Program-local index of the incompatible import.
        import_index: usize,
        /// Symbolic name of the incompatible function.
        name: String,
        /// Parameter types required by the program.
        expected: Vec<ValueType>,
        /// Parameter types currently registered under the same name.
        registered: Vec<ValueType>,
    },
    /// A registered function's return types differ from the import signature.
    #[error(
        "host import {import_index} (`{name}`) has incompatible returns: expected {expected:?}, registered {registered:?}"
    )]
    ReturnMismatch {
        /// Program-local index of the incompatible import.
        import_index: usize,
        /// Symbolic name of the incompatible function.
        name: String,
        /// Return types required by the program.
        expected: Vec<ValueType>,
        /// Return types currently registered under the same name.
        registered: Vec<ValueType>,
    },
}
