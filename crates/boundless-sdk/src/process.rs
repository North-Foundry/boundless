//! Declarative associations between state paths and typed HAL channels.

use crate::hal::{DriveFault, Input, LayoutId, Output};
use crate::state::{Bindings, Registry};
use std::collections::HashSet;

/// A state path associated with a channel in one direction.
#[derive(Debug)]
pub enum Association {
    InputNumeric(String, Input<f64>),
    InputInteger(String, Input<i64>),
    InputDigital(String, Input<bool>),
    OutputNumeric(String, Output<f64>),
    OutputInteger(String, Output<i64>),
    OutputDigital(String, Output<bool>),
}

mod sealed {
    use super::*;

    pub trait InputChannel {
        fn associate(self, path: String) -> Association;
    }

    pub trait OutputChannel {
        fn associate(self, path: String) -> Association;
    }
}

/// A supported HAL input handle.
pub trait MappingInput: sealed::InputChannel {}

/// A supported HAL output handle.
pub trait MappingOutput: sealed::OutputChannel {}

macro_rules! mapping_channel {
    ($value:ty, $input:ident, $output:ident) => {
        impl sealed::InputChannel for Input<$value> {
            /** Associate this input with a state path. */
            fn associate(self, path: String) -> Association {
                Association::$input(path, self)
            }
        }
        impl MappingInput for Input<$value> {}

        impl sealed::OutputChannel for Output<$value> {
            /** Associate this output with a state path. */
            fn associate(self, path: String) -> Association {
                Association::$output(path, self)
            }
        }
        impl MappingOutput for Output<$value> {}
    };
}

mapping_channel!(f64, InputNumeric, OutputNumeric);
mapping_channel!(i64, InputInteger, OutputInteger);
mapping_channel!(bool, InputDigital, OutputDigital);

/// Owned mapping configuration. State permissions and channel membership are
/// resolved by the controller during setup.
pub struct ProcessMapping {
    registry: Registry,
    bindings: Bindings,
    associations: Vec<Association>,
}

/// Collect associations before validating their structural consistency.
pub struct ProcessMappingBuilder {
    mapping: ProcessMapping,
}

impl ProcessMapping {
    /** Start a mapping using the supplied registry and restricted bindings. */
    pub fn builder(registry: Registry, bindings: Bindings) -> ProcessMappingBuilder {
        ProcessMappingBuilder {
            mapping: Self {
                registry,
                bindings,
                associations: Vec::new(),
            },
        }
    }

    /** Transfer the original registry, bindings and declarations to the controller. */
    pub fn into_parts(self) -> (Registry, Bindings, Vec<Association>) {
        (self.registry, self.bindings, self.associations)
    }
}

impl ProcessMappingBuilder {
    /** Publish a HAL input to a state path. */
    pub fn input(mut self, path: impl Into<String>, handle: impl MappingInput) -> Self {
        self.mapping
            .associations
            .push(handle.associate(path.into()));
        self
    }

    /** Read a state path for a HAL output. A state may feed multiple outputs. */
    pub fn output(mut self, path: impl Into<String>, handle: impl MappingOutput) -> Self {
        self.mapping
            .associations
            .push(handle.associate(path.into()));
        self
    }

    /** Reject empty mappings, mixed layouts and conflicting input paths or slots. */
    pub fn build(self) -> Result<ProcessMapping, DriveFault> {
        if self.mapping.associations.is_empty() {
            return Err(DriveFault::Configuration);
        }
        let mut layout = None;
        let mut input_paths = HashSet::new();
        let mut slots = HashSet::new();
        for association in &self.mapping.associations {
            let (path, id, index, input, kind) = association.slot();
            if path.is_empty()
                || layout.is_some_and(|previous| previous != id)
                || (input && !input_paths.insert(path))
                || !slots.insert((input, kind, index))
            {
                return Err(DriveFault::Configuration);
            }
            layout = Some(id);
        }
        Ok(self.mapping)
    }
}

impl Association {
    /** Return the layout identity and type-specific slot used for validation. */
    fn slot(&self) -> (&str, LayoutId, usize, bool, u8) {
        match self {
            Self::InputNumeric(path, handle) => (path, handle.layout_id(), handle.index(), true, 0),
            Self::InputInteger(path, handle) => (path, handle.layout_id(), handle.index(), true, 1),
            Self::InputDigital(path, handle) => (path, handle.layout_id(), handle.index(), true, 2),
            Self::OutputNumeric(path, handle) => {
                (path, handle.layout_id(), handle.index(), false, 0)
            }
            Self::OutputInteger(path, handle) => {
                (path, handle.layout_id(), handle.index(), false, 1)
            }
            Self::OutputDigital(path, handle) => {
                (path, handle.layout_id(), handle.index(), false, 2)
            }
        }
    }
}
