use crate::ValueType;

/// An immutable ordered host function signature.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HostFunctionSignature {
    parameter_types: Vec<ValueType>,
    return_types: Vec<ValueType>,
}

impl HostFunctionSignature {
    /**
     * Create a signature from ordered parameter and return types.
     *
     * Empty vectors represent zero arguments or zero return values.
     */
    pub fn new(parameter_types: Vec<ValueType>, return_types: Vec<ValueType>) -> Self {
        Self {
            parameter_types,
            return_types,
        }
    }

    /**
     * Borrow the ordered parameter types.
     */
    pub fn parameter_types(&self) -> &[ValueType] {
        &self.parameter_types
    }

    /**
     * Borrow the ordered return types.
     */
    pub fn return_types(&self) -> &[ValueType] {
        &self.return_types
    }

    /**
     * Return the number of parameter values.
     */
    pub fn parameter_count(&self) -> usize {
        self.parameter_types.len()
    }

    /**
     * Return the number of return values.
     */
    pub fn return_count(&self) -> usize {
        self.return_types.len()
    }
}

/// An immutable symbolic host function import entry.
///
/// The name is metadata for future linking and registry resolution. It is not
/// used by virtual machines during instruction execution.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HostImport {
    name: String,
    signature: HostFunctionSignature,
}

impl HostImport {
    /**
     * Create import metadata from a symbolic name and expected signature.
     *
     * Empty names are rejected when a program or builder validates the import
     * table.
     */
    pub fn new(name: impl Into<String>, signature: HostFunctionSignature) -> Self {
        Self {
            name: name.into(),
            signature,
        }
    }

    /**
     * Borrow the symbolic function name.
     */
    pub fn name(&self) -> &str {
        &self.name
    }

    /**
     * Borrow the expected function signature.
     */
    pub fn signature(&self) -> &HostFunctionSignature {
        &self.signature
    }
}
