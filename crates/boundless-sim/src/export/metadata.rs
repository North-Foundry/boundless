use serde_json::{Value, json};

use crate::Trace;

/**
 * Serialize stable version-one metadata, preserving the trace's axis order.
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
    }))
}
