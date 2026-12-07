use boundless_core::MotionTiming;
use serde_json::{Value, json};

use crate::Trace;

/**
 * Serialize versioned timing, programming and velocity metadata, preserving the trace's axis order.
 */
pub(super) fn encode(trace: &Trace) -> Result<Vec<u8>, serde_json::Error> {
    let metadata = trace.metadata();
    let axes: Vec<Value> = metadata
        .axis_space()
        .axes()
        .iter()
        .enumerate()
        .map(|(id, axis)| {
            json!({
                "id": id,
                "name": axis.name(),
                "kind": axis.kind().to_string(),
                "unit": axis.unit().to_string(),
                "velocity_unit": format!("{}/s", axis.unit()),
            })
        })
        .collect();
    let movements: Vec<Value> = metadata
        .movements()
        .iter()
        .enumerate()
        .map(|(index, movement)| {
            let programming = match movement.timing() {
                MotionTiming::Duration(duration) => json!({
                    "mode": "duration",
                    "duration_ns": duration.as_nanos(),
                }),
                MotionTiming::FeedRate(feed_rate) => json!({
                    "mode": "feed_rate",
                    "value": feed_rate.value(),
                    "unit": feed_rate.unit().to_string(),
                }),
            };
            let path_length = movement.path_length().map(|length| {
                json!({
                    "value": length.value(),
                    "unit": length.unit().to_string(),
                })
            });
            json!({
                "index": index,
                "programming": programming,
                "duration_ns": movement.duration_ns(),
                "start_time_ns": movement.start_time_ns(),
                "end_time_ns": movement.end_time_ns(),
                "path_length": path_length,
                "path_velocity_unit": movement.path_velocity()
                    .map(|velocity| format!("{}/s", velocity.unit())),
            })
        })
        .collect();
    serde_json::to_vec_pretty(&json!({
        "format_version": metadata.format_version(),
        "cycle_time_ns": metadata.cycle_time_ns(),
        "duration_ns": metadata.duration_ns(),
        "sample_count": metadata.sample_count(),
        "movement_count": metadata.movement_count(),
        "axes": axes,
        "velocity_semantics": {
            "initial": "unavailable",
            "interior": "analytical_commanded_velocity",
            "movement_boundaries": "unavailable",
            "final": "unavailable",
            "unavailable_values": "empty_csv_fields",
        },
        "movements": movements,
    }))
}
