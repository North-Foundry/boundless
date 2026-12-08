/// Interpret partial target values as coordinates or offsets from the current position.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DistanceMode {
    /// Replace the named coordinates with the supplied values.
    Absolute,
    /// Add the supplied values to the named current coordinates.
    Incremental,
}
