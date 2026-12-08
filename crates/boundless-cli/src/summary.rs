use crate::simulation::SimulationResult;
use boundless_sdk::MotionTiming;
use boundless_sim::TraceMovement;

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
    let planning = match metadata.movements() {
        [movement] => format_planning(movement),
        _ => String::new(),
    };
    format!(
        "Boundless — Simulation completed\n\nAxes:               {axis_names}\n{planning}Movements:          {}\nCycle time:         {}\nSimulated duration: {}\nSamples:            {}\nFinal position:     {final_position}\nTrace:              {}\nMetadata:           {}",
        metadata.movement_count(),
        cycle_time,
        duration,
        metadata.sample_count(),
        result.paths.csv.display(),
        result.paths.metadata.display()
    )
}

/**
 * Display the requested timing and effective single-movement plan from the SDK.
 */
fn format_planning(movement: &TraceMovement) -> String {
    let programming = match movement.timing() {
        MotionTiming::Duration(_) => "Programming:        Duration".to_owned(),
        MotionTiming::FeedRate(feed) => format!(
            "Programming:        Feed rate\nRequested feed:     {} {}",
            feed.value(),
            feed.unit()
        ),
    };
    let path_length = movement.path_length().map_or_else(
        || "unavailable".to_owned(),
        |length| format!("{} {}", length.value(), length.unit()),
    );
    let path_velocity = movement.path_velocity().map_or_else(
        || "unavailable".to_owned(),
        |velocity| format!("{} {}/s", velocity.value(), velocity.unit()),
    );
    format!(
        "{programming}\nPath length:        {path_length}\nEffective duration: {}\nEffective path feed: {path_velocity}\n",
        DurationSeconds(movement.duration_ns())
    )
}

struct DurationDisplay(u64);

struct DurationSeconds(u64);

impl std::fmt::Display for DurationSeconds {
    /**
     * Display an effective movement duration as fractional seconds.
     */
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let seconds = self.0 / 1_000_000_000;
        let nanoseconds = self.0 % 1_000_000_000;
        if nanoseconds == 0 {
            return write!(formatter, "{seconds} s");
        }
        let fraction = format!("{nanoseconds:09}");
        write!(formatter, "{seconds}.{} s", fraction.trim_end_matches('0'))
    }
}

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
