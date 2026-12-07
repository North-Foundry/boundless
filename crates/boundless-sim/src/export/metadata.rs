use std::io::Write;

use boundless_core::MotionTiming;
use serde_json::{Value, json};

use crate::{ExportError, Trace, TraceMovement};

/**
 * Stream deterministic version-two metadata without buffering the axes or
 * movement records in memory.
 */
pub(super) fn write(trace: &Trace, output: &mut impl Write) -> Result<(), ExportError> {
    let metadata = trace.metadata();
    let axes = metadata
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
        });
    let movements = metadata
        .movements()
        .iter()
        .enumerate()
        .map(|(index, movement)| movement_record(index, movement));
    let velocity_semantics = json!({
        "initial": "unavailable",
        "interior": "analytical_commanded_velocity",
        "movement_boundaries": "unavailable",
        "final": "unavailable",
        "unavailable_values": "empty_csv_fields",
    });
    writeln!(output, "{{")?;
    writeln!(
        output,
        "  \"format_version\": {},",
        metadata.format_version()
    )?;
    writeln!(output, "  \"cycle_time_ns\": {},", metadata.cycle_time_ns())?;
    writeln!(output, "  \"duration_ns\": {},", metadata.duration_ns())?;
    writeln!(output, "  \"sample_count\": {},", metadata.sample_count())?;
    writeln!(
        output,
        "  \"movement_count\": {},",
        metadata.movement_count()
    )?;
    write!(output, "  \"velocity_semantics\": ")?;
    serde_json::to_writer(&mut *output, &velocity_semantics)?;
    writeln!(output, ",")?;
    write!(output, "  \"axes\": ")?;
    write_records(output, axes)?;
    writeln!(output, ",")?;
    write!(output, "  \"movements\": ")?;
    write_records(output, movements)?;
    writeln!(output, "\n}}")?;
    Ok(())
}

/**
 * Serialize one movement's requested and effective timing and available metric.
 */
fn movement_record(index: usize, movement: &TraceMovement) -> Value {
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
}

/**
 * Write an ordered array with one JSON record per line.
 */
fn write_records(
    output: &mut impl Write,
    records: impl Iterator<Item = Value>,
) -> Result<(), ExportError> {
    write!(output, "[")?;
    let mut records = records.peekable();
    while let Some(record) = records.next() {
        write!(output, "\n    ")?;
        serde_json::to_writer(&mut *output, &record)?;
        if records.peek().is_some() {
            write!(output, ",")?;
        } else {
            write!(output, "\n  ")?;
        }
    }
    write!(output, "]")?;
    Ok(())
}
