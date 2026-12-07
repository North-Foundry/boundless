use crate::simulation::SimulationResult;

/**
 * Format a concise deterministic summary from SDK trace metadata and samples.
 */
pub fn format(result: &SimulationResult) -> String {
    let metadata = result.trace.metadata();
    let axes = metadata.axis_space().axes();
    let axis_names = axes
        .iter()
        .map(|axis| axis.name())
        .collect::<Vec<_>>()
        .join(", ");
    let final_coordinates = result
        .trace
        .samples()
        .last()
        .map(|sample| sample.coordinates());
    let final_position = match final_coordinates {
        Some(coordinates) => axes
            .iter()
            .zip(coordinates)
            .map(|(axis, value)| format!("{}{}", axis.name(), value))
            .collect::<Vec<_>>()
            .join(" "),
        None => "unavailable".to_owned(),
    };
    let cycle_time = DurationDisplay(metadata.cycle_time_ns());
    let duration = DurationDisplay(metadata.duration_ns());
    format!(
        "Boundless — Simulation completed\n\nAxes:               {axis_names}\nMovements:          {}\nCycle time:         {}\nSimulated duration: {}\nSamples:            {}\nFinal position:     {final_position}\nTrace:              {}\nMetadata:           {}",
        metadata.movement_count(),
        cycle_time,
        duration,
        metadata.sample_count(),
        result.paths.csv.display(),
        result.paths.metadata.display()
    )
}

struct DurationDisplay(u64);

impl std::fmt::Display for DurationDisplay {
    /**
     * Display nanoseconds using the largest exact conventional unit.
     */
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let nanos = self.0;
        if nanos.is_multiple_of(1_000_000_000) {
            write!(formatter, "{} s", nanos / 1_000_000_000)
        } else if nanos.is_multiple_of(1_000_000) {
            write!(formatter, "{} ms", nanos / 1_000_000)
        } else if nanos.is_multiple_of(1_000) {
            write!(formatter, "{} µs", nanos / 1_000)
        } else {
            write!(formatter, "{nanos} ns")
        }
    }
}
