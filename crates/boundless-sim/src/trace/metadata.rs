use boundless_core::AxisSpace;

use super::TraceMovement;

/// Versioned time, coordinate and movement definitions shared by a trace.
#[derive(Clone, Debug, PartialEq)]
pub struct TraceMetadata {
    axis_space: AxisSpace,
    cycle_time_ns: u64,
    duration_ns: u64,
    sample_count: usize,
    movements: Box<[TraceMovement]>,
}

// All scalar fields in movement metadata are validated as finite by the core.
impl Eq for TraceMetadata {}

impl TraceMetadata {
    /**
     * Preserve the completed simulation's axis order, timing and counts.
     */
    pub(crate) fn new(
        axis_space: AxisSpace,
        cycle_time_ns: u64,
        duration_ns: u64,
        sample_count: usize,
        movements: Vec<TraceMovement>,
    ) -> Self {
        Self {
            axis_space,
            cycle_time_ns,
            duration_ns,
            sample_count,
            movements: movements.into_boxed_slice(),
        }
    }

    /**
     * Return the serialization format version.
     */
    pub fn format_version(&self) -> u32 {
        2
    }

    /**
     * Borrow the axis definitions in trace-column order.
     */
    pub fn axis_space(&self) -> &AxisSpace {
        &self.axis_space
    }

    /**
     * Return the configured grid cycle in integer nanoseconds.
     */
    pub fn cycle_time_ns(&self) -> u64 {
        self.cycle_time_ns
    }

    /**
     * Return the total duration in integer nanoseconds.
     */
    pub fn duration_ns(&self) -> u64 {
        self.duration_ns
    }

    /**
     * Return the count of samples including the initial and boundary samples.
     */
    pub fn sample_count(&self) -> usize {
        self.sample_count
    }

    /**
     * Return the number of movements executed.
     */
    pub fn movement_count(&self) -> usize {
        self.movements.len()
    }

    /**
     * Borrow movement timing and metric metadata in execution order.
     */
    pub fn movements(&self) -> &[TraceMovement] {
        &self.movements
    }
}
