//! Bounded recording of successful bus exchanges in machine axis order.

use boundless_hal::{Feedback, Setpoint};
use std::io::{self, Write};
use std::time::Duration;

/**
 * One successful exchange. Both slices follow the configured axis order.
 */
pub struct Exchange<'a> {
    pub id: u64,
    pub commands: &'a [Setpoint],
    pub feedback: &'a [Feedback],
}

/**
 * Fixed-capacity storage. Recording costs O(axes) and never grows the buffers.
 */
pub struct Trace {
    width: usize,
    ids: Vec<u64>,
    commands: Vec<Setpoint>,
    feedback: Vec<Feedback>,
    capacity: usize,
    rejected: bool,
}

impl Trace {
    /**
     * Reserve up to one million exchanges and eight million axis pairs.
     */
    pub fn new(width: usize, capacity: usize) -> io::Result<Self> {
        let pairs = width
            .checked_mul(capacity)
            .filter(|count| *count > 0 && *count <= 8_000_000 && capacity <= 1_000_000)
            .ok_or_else(|| io::Error::other("invalid trace dimensions or trace limit exceeded"))?;
        let mut trace = Self {
            width,
            capacity,
            ids: Vec::new(),
            commands: Vec::new(),
            feedback: Vec::new(),
            rejected: false,
        };
        trace
            .ids
            .try_reserve_exact(capacity)
            .map_err(io::Error::other)?;
        trace
            .commands
            .try_reserve_exact(pairs)
            .map_err(io::Error::other)?;
        trace
            .feedback
            .try_reserve_exact(pairs)
            .map_err(io::Error::other)?;
        Ok(trace)
    }

    /**
     * Retain a complete ordered prefix. On overflow, mismatched widths or
     * out-of-order identifiers, latch rejection and decline subsequent rows.
     */
    pub fn record(&mut self, id: u64, commands: &[Setpoint], feedback: &[Feedback]) -> bool {
        if self.rejected
            || self.ids.len() == self.capacity
            || commands.len() != self.width
            || feedback.len() != self.width
            || self.ids.last().is_some_and(|last| id <= *last)
        {
            self.rejected = true;
            return false;
        }
        self.ids.push(id);
        self.commands.extend_from_slice(commands);
        self.feedback.extend_from_slice(feedback);
        true
    }

    /**
     * Report whether any observation was lost.
     */
    pub fn rejected(&self) -> bool {
        self.rejected
    }

    /**
     * Borrow the successful observations in exchange order.
     */
    pub fn exchanges(&self) -> impl DoubleEndedIterator<Item = Exchange<'_>> + ExactSizeIterator {
        self.ids
            .iter()
            .zip(self.commands.chunks_exact(self.width))
            .zip(self.feedback.chunks_exact(self.width))
            .map(|((&id, commands), feedback)| Exchange {
                id,
                commands,
                feedback,
            })
    }

    /**
     * Stream complete observations outside the worker. Logical time starts
     * at the first exchange and includes any gaps in exchange identifiers.
     */
    pub fn write_csv(
        &self,
        mut writer: impl Write,
        axes: &[String],
        cycle: Duration,
    ) -> io::Result<()> {
        if self.rejected || axes.len() != self.width || cycle.is_zero() {
            return Err(io::Error::other(
                "incomplete trace or invalid CSV configuration",
            ));
        }
        write!(writer, "exchange,logical_time_ns")?;
        for axis in axes {
            for field in [
                "command.position",
                "command.velocity",
                "feedback.position",
                "feedback.velocity",
            ] {
                let name = format!("{axis}.{field}");
                if name.contains([',', '"', '\n', '\r']) {
                    write!(writer, ",\"{}\"", name.replace('"', "\"\""))?;
                } else {
                    write!(writer, ",{name}")?;
                }
            }
        }
        writeln!(writer)?;
        for row in self.exchanges() {
            let time = u128::from(row.id - self.ids[0])
                .checked_mul(cycle.as_nanos())
                .ok_or_else(|| io::Error::other("logical time overflow"))?;
            write!(writer, "{},{time}", row.id)?;
            for (command, actual) in row.commands.iter().zip(row.feedback) {
                write!(
                    writer,
                    ",{},{},{},{}",
                    command.position, command.velocity, actual.position, actual.velocity
                )?;
            }
            writeln!(writer)?;
        }
        writer.flush()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Distinguish delayed feedback from the command and retain exchange gaps.
     */
    #[test]
    fn observed_columns() {
        let mut trace = Trace::new(1, 2).unwrap();
        for id in [5, 7] {
            assert!(trace.record(
                id,
                &[Setpoint {
                    position: 2.,
                    velocity: 3.
                }],
                &[Feedback {
                    position: 1.,
                    velocity: 4.,
                    ..Default::default()
                }]
            ));
        }
        let mut csv = Vec::new();
        trace
            .write_csv(&mut csv, &["A,\"".into()], Duration::from_millis(1))
            .unwrap();
        let text = String::from_utf8(csv).unwrap();
        assert!(text.contains("\"A,\"\".command.position\""));
        assert!(text.ends_with("5,0,2,3,1,4\n7,2000000,2,3,1,4\n"));
    }

    /**
     * Reject unsafe sizes and prevent silent partial export.
     */
    #[test]
    fn bounded_storage() {
        for width in [0, usize::MAX, 8_000_001] {
            assert!(Trace::new(width, 2).is_err());
        }
        let mut trace = Trace::new(1, 1).unwrap();
        assert!(trace.record(0, &[Setpoint::default()], &[Feedback::default()]));
        assert!(!trace.record(1, &[Setpoint::default()], &[Feedback::default()]));
        assert_eq!(trace.exchanges().len(), 1);
        assert!(
            trace
                .write_csv(io::sink(), &["X".into()], Duration::from_secs(1))
                .is_err()
        );
        assert!(!Trace::new(1, 1).unwrap().record(0, &[], &[]));
    }
}
