use std::io::{self, Write};

use crate::Trace;

/**
 * Stream samples with stable timestamp and coordinate formatting and ordered
 * dynamic axis columns into the supplied writer.
 */
pub(super) fn write<W: Write>(trace: &Trace, output: &mut W) -> io::Result<()> {
    output.write_all(b"sample,time_ns,movement_index")?;
    for axis in trace.metadata().axis_space().axes() {
        output.write_all(b",")?;
        write_field(output, &format!("{}.position", axis.name()))?;
    }
    for axis in trace.metadata().axis_space().axes() {
        output.write_all(b",")?;
        write_field(output, &format!("{}.velocity", axis.name()))?;
    }
    output.write_all(b",path.velocity\n")?;

    for sample in trace.samples() {
        write!(output, "{},{},", sample.index(), sample.time_ns())?;
        if let Some(movement_index) = sample.movement_index() {
            write!(output, "{movement_index}")?;
        }
        for coordinate in sample.coordinates() {
            write!(output, ",{}", coordinate)?;
        }
        let velocity = sample.commanded_velocity();
        for axis_index in 0..trace.metadata().axis_space().dimension() {
            output.write_all(b",")?;
            if let Some(value) = velocity
                .and_then(|value| value.axis_velocities().get(axis_index))
                .copied()
                .flatten()
                .filter(|value| value.is_finite())
            {
                write!(output, "{value}")?;
            }
        }
        output.write_all(b",")?;
        if let Some(value) = velocity
            .and_then(|value| value.path_velocity())
            .map(|value| value.value())
            .filter(|value| value.is_finite())
        {
            write!(output, "{value}")?;
        }
        output.write_all(b"\n")?;
    }
    Ok(())
}

/**
 * Write one CSV field, quoting commas, quotes, and line breaks and doubling
 * embedded quote characters without allocating a second field-sized string.
 */
fn write_field(output: &mut impl Write, value: &str) -> io::Result<()> {
    if value.contains([',', '"', '\n', '\r']) {
        output.write_all(b"\"")?;
        let mut start = 0;
        for (index, byte) in value.bytes().enumerate() {
            if byte == b'"' {
                output.write_all(&value.as_bytes()[start..index])?;
                output.write_all(b"\"\"")?;
                start = index + 1;
            }
        }
        output.write_all(&value.as_bytes()[start..])?;
        output.write_all(b"\"")
    } else {
        output.write_all(value.as_bytes())
    }
}

#[cfg(test)]
mod tests;
