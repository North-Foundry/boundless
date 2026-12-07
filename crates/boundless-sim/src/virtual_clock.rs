/// Cursor over the positive ticks of the global integer nanosecond grid.
pub(crate) struct VirtualClock {
    cycle_time_ns: u64,
    next_tick: Option<u64>,
}

impl VirtualClock {
    /**
     * Start the grid one positive cycle after the initial sample.
     */
    pub(crate) fn new(cycle_time_ns: u64) -> Self {
        Self {
            cycle_time_ns,
            next_tick: Some(cycle_time_ns),
        }
    }

    /**
     * Consume and return a regular tick strictly before the next endpoint.
     */
    pub(crate) fn take_tick_before(&mut self, boundary: u64) -> Option<u64> {
        let tick = self.next_tick.filter(|&tick| tick < boundary)?;
        self.next_tick = tick.checked_add(self.cycle_time_ns);
        Some(tick)
    }

    /**
     * Consume a tick coincident with an endpoint to avoid a duplicate sample.
     */
    pub(crate) fn pass_boundary(&mut self, boundary: u64) {
        if self.next_tick == Some(boundary) {
            self.next_tick = boundary.checked_add(self.cycle_time_ns);
        }
    }
}
