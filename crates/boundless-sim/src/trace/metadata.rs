use boundless_core::AxisSpace;

/// Version-one time and coordinate definitions shared by an entire trace.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TraceMetadata {
    axis_space: AxisSpace,
    cycle_time_ns: u64,
    duration_ns: u64,
    sample_count: usize,
    movement_count: usize,
}

impl TraceMetadata {
    /**
     * Preserve the completed simulation's axis order, timing and counts.
     */
    pub(crate) fn new(
        axis_space: AxisSpace,
        cycle_time_ns: u64,
        duration_ns: u64,
        sample_count: usize,
        movement_count: usize,
    ) -> Self {
        Self {
            axis_space,
            cycle_time_ns,
            duration_ns,
            sample_count,
            movement_count,
        }
    }

    /**
     * Return the serialization format version.
     */
    pub fn format_version(&self) -> u32 {
        1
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
        self.movement_count
    }
}
