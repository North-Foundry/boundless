//! One atomic cutoff per exchange and a bounded latest-sample mailbox.
use super::ProcessValue;
use super::mailbox::Mailbox;
#[cfg(feature = "process-timing")]
use crate::process_timing::{Event, record};
use crate::{ProcessInputs, ProcessOutputs};
use boundless_hal::{Input, Output, Sample};
use boundless_state::OutputReader;

pub(super) enum Sensor {
    Numeric(Input<f64>),
    Integer(Input<i64>),
    Digital(Input<bool>),
}

pub(super) enum Destination {
    Numeric(Output<f64>),
    Integer(Output<i64>),
    Digital(Output<bool>),
}

/**
 * Preserve transport quality when erasing the scalar type for observation.
 */
fn convert<T>(sample: Sample<T>, wrap: fn(T) -> ProcessValue) -> Sample<ProcessValue> {
    match sample {
        Sample::Value(value) => Sample::Value(wrap(value)),
        Sample::Missing => Sample::Missing,
        Sample::Stale => Sample::Stale,
        Sample::Invalid => Sample::Invalid,
    }
}

/**
 * The frame carries mapped values only. It never contains registry paths,
 * permissions or borrowed process images.
 */
#[derive(Clone)]
pub(crate) struct Frame {
    pub(super) inputs: Vec<Sample<ProcessValue>>,
    pub(super) outputs: Vec<ProcessValue>,
    pub(super) versions: Vec<u64>,
    pub(super) acquired_for: u64,
    pub(super) transmitted_at: Option<u64>,
}

pub(crate) struct Worker {
    pub(super) sensors: Vec<Sensor>,
    pub(super) destinations: Vec<Destination>,
    pub(super) reader: OutputReader,
    pub(super) cutoff: u64,
    pub(super) current: Box<Frame>,
    pub(super) mailbox: Mailbox,
}

impl Destination {
    pub(super) fn decode(&self, bits: u64) -> ProcessValue {
        match self {
            Self::Numeric(_) => ProcessValue::Numeric(f64::from_bits(bits)),
            Self::Integer(_) => ProcessValue::Integer(bits as i64),
            Self::Digital(_) => ProcessValue::Digital(bits != 0),
        }
    }
}

impl Worker {
    /** Latch the transaction watermark once, immediately before the bus call. */
    pub(crate) fn prepare(&mut self, outputs: &mut ProcessOutputs, exchange: u64) {
        #[cfg(feature = "process-timing")]
        record(Event::Cutoff { exchange });
        self.cutoff = self.reader.cutoff();
        let batch = &mut self.current;
        for (index, port) in self.destinations.iter().enumerate() {
            if let Some((bits, version)) = self.reader.pending(index, self.cutoff) {
                batch.outputs[index] = port.decode(bits);
                batch.versions[index] = version;
                #[cfg(feature = "process-timing")]
                record(Event::Acquired { version, exchange });
            }
            match (port, batch.outputs[index]) {
                (Destination::Numeric(h), ProcessValue::Numeric(v)) => h.set(outputs, v),
                (Destination::Digital(h), ProcessValue::Digital(v)) => h.set(outputs, v),
                (Destination::Integer(h), ProcessValue::Integer(v)) => h.set(outputs, v),
                _ => unreachable!("typed pair resolved at startup"),
            }
            .expect("fixed layout and validated output");
        }
        batch.acquired_for = exchange;
        batch.transmitted_at = None;
    }

    /** Release all slots in the successful exchange, independent of observation. */
    pub(crate) fn confirm(&mut self, exchange: u64) {
        self.current.transmitted_at = Some(exchange);
        // Timestamp immediately before the release so a concurrent waiter
        // cannot record its return before the availability probe.
        #[cfg(feature = "process-timing")]
        for &version in &self.current.versions {
            record(Event::Acknowledged { version });
        }
        self.reader.confirm(self.cutoff);
    }

    /** Start the off-cycle observation subscriber before hardware startup. */
    pub(crate) fn start(
        &mut self,
        publisher: std::sync::Arc<super::Publisher>,
    ) -> Result<(), crate::Error> {
        self.mailbox.start(publisher, self.current.clone())
    }

    /** Only observations may coalesce. A slow subscriber never owns the
     * writer frame or delays confirmation of the output watermark. */
    pub(crate) fn observe(&mut self, inputs: &ProcessInputs) -> bool {
        self.mailbox.publish(|frame| {
            frame.outputs.copy_from_slice(&self.current.outputs);
            frame.versions.copy_from_slice(&self.current.versions);
            frame.acquired_for = self.current.acquired_for;
            frame.transmitted_at = self.current.transmitted_at;
            for (sensor, value) in self.sensors.iter().zip(&mut frame.inputs) {
                *value = match sensor {
                    Sensor::Numeric(h) => {
                        convert(h.get(inputs).expect("fixed shape"), ProcessValue::Numeric)
                    }
                    Sensor::Integer(h) => {
                        convert(h.get(inputs).expect("fixed shape"), ProcessValue::Integer)
                    }
                    Sensor::Digital(h) => {
                        convert(h.get(inputs).expect("fixed shape"), ProcessValue::Digital)
                    }
                };
            }
        })
    }

    /** Revoke admission before shutdown and execution teardown. */
    pub(crate) fn close(&mut self) {
        self.reader.close();
    }

    /** Drain observations before delivering terminal status, outside the loop. */
    pub(crate) fn finish(self) -> Box<Frame> {
        self.current
    }
}
