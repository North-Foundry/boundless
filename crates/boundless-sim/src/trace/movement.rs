use boundless_core::{MotionTiming, PathLength, PathVelocity, TimedMovement};

/// Programming and effective timing information for one executed movement.
#[derive(Clone, Debug, PartialEq)]
pub struct TraceMovement {
    timing: MotionTiming,
    start_time_ns: u64,
    end_time_ns: u64,
    path_length: Option<PathLength>,
    path_velocity: Option<PathVelocity>,
}

impl TraceMovement {
    /**
     * Capture timing and supported metric data for a movement at its trace
     * boundaries.
     */
    pub(crate) fn new(start_time_ns: u64, end_time_ns: u64, movement: &TimedMovement) -> Self {
        let commanded_velocity = movement.commanded_velocity();
        Self {
            timing: movement.timing(),
            start_time_ns,
            end_time_ns,
            path_length: movement.path_length().cloned(),
            path_velocity: commanded_velocity
                .and_then(|velocity| velocity.path_velocity())
                .cloned(),
        }
    }

    /**
     * Return the requested duration or feed-rate programming mode.
     */
    pub fn timing(&self) -> MotionTiming {
        self.timing
    }

    /**
     * Return the effective executable duration in integer nanoseconds.
     */
    pub fn duration_ns(&self) -> u64 {
        self.end_time_ns - self.start_time_ns
    }

    /**
     * Return the absolute virtual start time in integer nanoseconds.
     */
    pub fn start_time_ns(&self) -> u64 {
        self.start_time_ns
    }

    /**
     * Return the absolute virtual end time in integer nanoseconds.
     */
    pub fn end_time_ns(&self) -> u64 {
        self.end_time_ns
    }

    /**
     * Borrow the geometric path length when the configured metric supports it.
     */
    pub fn path_length(&self) -> Option<&PathLength> {
        self.path_length.as_ref()
    }

    /**
     * Borrow the analytical path velocity when it is available.
     */
    pub fn path_velocity(&self) -> Option<&PathVelocity> {
        self.path_velocity.as_ref()
    }
}
