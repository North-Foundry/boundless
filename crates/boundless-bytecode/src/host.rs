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
    pub const fn new(parameter_types: Vec<ValueType>, return_types: Vec<ValueType>) -> Self {
        Self {
            parameter_types,
            return_types,
        }
    }

    /**
     * Borrow the ordered parameter types.
     */
    pub const fn parameter_types(&self) -> &[ValueType] {
        self.parameter_types.as_slice()
    }

    /**
     * Borrow the ordered return types.
     */
    pub const fn return_types(&self) -> &[ValueType] {
        self.return_types.as_slice()
    }

    /**
     * Return the number of parameter values.
     */
    pub const fn parameter_count(&self) -> usize {
        self.parameter_types.len()
    }

    /**
     * Return the number of return values.
     */
    pub const fn return_count(&self) -> usize {
        self.return_types.len()
    }
}

/// An immutable symbolic host function import entry.
///
/// The name is metadata used by symbolic linking and registry resolution.
/// Virtual-machine execution uses only the import's numeric program-local index.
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
    pub const fn name(&self) -> &str {
        self.name.as_str()
    }

    /**
     * Borrow the expected function signature.
     */
    pub const fn signature(&self) -> &HostFunctionSignature {
        &self.signature
    }
}
