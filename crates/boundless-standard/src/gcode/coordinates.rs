use std::collections::{HashMap, HashSet};

use boundless_gcode::{Address, AddressError};
use boundless_sdk::{AxisId, AxisSpace};
use thiserror::Error;

/// One programmable coordinate exposed to standard G-code instructions.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ProgrammableCoordinate {
    axis_id: AxisId,
    axis_name: String,
    address: Address,
}

impl ProgrammableCoordinate {
    /**
     * Return the stable zero-based machine axis index.
     */
    pub fn axis_id(&self) -> AxisId {
        self.axis_id
    }

    /**
     * Borrow the exact machine axis name used for deferred target resolution.
     */
    pub fn axis_name(&self) -> &str {
        &self.axis_name
    }

    /**
     * Borrow the G-code parameter address associated with this coordinate.
     */
    pub fn address(&self) -> &Address {
        &self.address
    }
}

/// Ordered mapping from programmable G-code addresses to machine axis names.
///
/// Programmable coordinates are a G-code programming concept. They are not
/// physical joints, actuators, or kinematic transformations; target resolution
/// is delegated to the consumer context.
#[derive(Clone, Debug, PartialEq)]
pub struct ProgrammableCoordinates {
    axis_space: AxisSpace,
    coordinates: Vec<ProgrammableCoordinate>,
    by_address: HashMap<Address, usize>,
}

impl ProgrammableCoordinates {
    /**
     * Start an explicit coordinate mapping over an existing machine axis space.
     */
    pub fn builder(axis_space: AxisSpace) -> ProgrammableCoordinatesBuilder {
        ProgrammableCoordinatesBuilder::new(axis_space)
    }

    /**
     * Map every machine axis to a G-code address equal to its axis name.
     */
    pub fn from_axis_space(axis_space: &AxisSpace) -> Result<Self, CoordinateError> {
        let mut builder = Self::builder(axis_space.clone());
        for axis in axis_space.axes() {
            builder = builder.coordinate(axis.name());
        }
        builder.build()
    }

    /**
     * Borrow the machine axis space used by these coordinates.
     */
    pub fn axis_space(&self) -> &AxisSpace {
        &self.axis_space
    }

    /**
     * Borrow coordinates in declaration order.
     */
    pub fn iter(&self) -> impl Iterator<Item = &ProgrammableCoordinate> {
        self.coordinates.iter()
    }

    /**
     * Find a programmable coordinate by G-code address.
     */
    pub fn coordinate(&self, address: &Address) -> Option<&ProgrammableCoordinate> {
        self.by_address
            .get(address)
            .map(|&index| &self.coordinates[index])
    }

    /**
     * Return the number of programmable coordinates.
     */
    pub fn len(&self) -> usize {
        self.coordinates.len()
    }

    /**
     * Report whether no coordinate is programmable.
     */
    pub fn is_empty(&self) -> bool {
        self.coordinates.is_empty()
    }
}

/// Append-only builder for an explicit programmable-coordinate mapping.
#[derive(Clone, Debug)]
pub struct ProgrammableCoordinatesBuilder {
    axis_space: AxisSpace,
    pending: Vec<PendingCoordinate>,
}

#[derive(Clone, Debug)]
struct PendingCoordinate {
    axis: String,
    address: Result<Address, AddressError>,
}

impl ProgrammableCoordinatesBuilder {
    /**
     * Create an empty coordinate builder over the machine axis space.
     */
    fn new(axis_space: AxisSpace) -> Self {
        Self {
            axis_space,
            pending: Vec::new(),
        }
    }

    /**
     * Expose a machine axis using an address equal to its name.
     */
    pub fn coordinate(mut self, axis: impl Into<String>) -> Self {
        let axis = axis.into();
        let address = Address::new(&axis);
        self.pending.push(PendingCoordinate { axis, address });
        self
    }

    /**
     * Expose a machine axis using an explicit G-code address.
     */
    pub fn coordinate_with_address(
        mut self,
        axis: impl Into<String>,
        address: impl AsRef<str>,
    ) -> Self {
        self.pending.push(PendingCoordinate {
            axis: axis.into(),
            address: Address::new(address),
        });
        self
    }

    /**
     * Validate axis names, addresses, and uniqueness; finish the immutable mapping.
     */
    pub fn build(self) -> Result<ProgrammableCoordinates, CoordinateError> {
        let mut coordinates = Vec::with_capacity(self.pending.len());
        let mut by_address = HashMap::with_capacity(self.pending.len());
        let mut axes = HashSet::with_capacity(self.pending.len());
        for pending in self.pending {
            let address = pending
                .address
                .map_err(|source| CoordinateError::InvalidAddress {
                    axis: pending.axis.clone(),
                    source,
                })?;
            let axis_id = self
                .axis_space
                .axis_id(&pending.axis)
                .map_err(|_| CoordinateError::UnknownAxis(pending.axis.clone()))?;
            if !axes.insert(pending.axis.clone()) {
                return Err(CoordinateError::DuplicateAxis(pending.axis));
            }
            if by_address.contains_key(&address) {
                return Err(CoordinateError::DuplicateAddress(address));
            }
            by_address.insert(address.clone(), coordinates.len());
            coordinates.push(ProgrammableCoordinate {
                axis_id,
                axis_name: pending.axis,
                address,
            });
        }
        Ok(ProgrammableCoordinates {
            axis_space: self.axis_space,
            coordinates,
            by_address,
        })
    }
}

/// Invalid programmable-coordinate configuration.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum CoordinateError {
    /// The machine axis space does not contain the requested name.
    #[error("unknown machine axis: {0}")]
    UnknownAxis(String),
    /// The machine axis was mapped more than once.
    #[error("machine axis {0} is mapped more than once")]
    DuplicateAxis(String),
    /// Two machine axes use the same G-code address.
    #[error("duplicate programmable address: {0}")]
    DuplicateAddress(Address),
    /// An axis name or explicit address is not a valid G-code address.
    #[error("invalid G-code address for machine axis {axis:?}: {source}")]
    InvalidAddress {
        /// Machine axis name.
        axis: String,
        /// Address validation failure.
        #[source]
        source: AddressError,
    },
}
