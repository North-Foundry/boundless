//! A single preallocated batch travels with reports and returns on a bounded slot.
use super::ProcessValue;
use crate::{ProcessInputs, ProcessOutputs};
use boundless_hal::{Input, Output, Sample};
use crossbeam_channel::Receiver;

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
    pub(super) updates: Receiver<Box<Frame>>,
    pub(super) current: Option<Box<Frame>>,
}

impl Worker {
    /**
     * Sample one whole transaction at the preparation boundary. Before the
     * first exchange the initial batch is already in the return slot.
     */
    pub(crate) fn prepare(&mut self, outputs: &mut ProcessOutputs, exchange: u64) {
        if self.current.is_some() {
            return;
        }
        let Ok(mut batch) = self.updates.try_recv() else {
            return;
        };
        for (port, value) in self.destinations.iter().zip(&batch.outputs) {
            match (port, *value) {
                (Destination::Numeric(h), ProcessValue::Numeric(v)) => h.set(outputs, v),
                (Destination::Digital(h), ProcessValue::Digital(v)) => h.set(outputs, v),
                (Destination::Integer(h), ProcessValue::Integer(v)) => h.set(outputs, v),
                _ => unreachable!("typed pair resolved at startup"),
            }
            .expect("fixed layout and validated output");
        }
        batch.acquired_for = exchange;
        batch.transmitted_at = None;
        self.current = Some(batch);
    }

    /**
     * Confirm only successful exchanges. Inputs are copied only for reports.
     */
    pub(crate) fn confirm(&mut self, exchange: u64) {
        if let Some(frame) = &mut self.current {
            frame.transmitted_at = Some(exchange);
        }
    }

    /**
     * Attach samples to the existing reporting cadence. On a failed exchange,
     * never read a partially filled input image.
     */
    pub(crate) fn take(&mut self, inputs: Option<&ProcessInputs>) -> Option<Box<Frame>> {
        let mut frame = self.current.take()?;
        for (sensor, value) in self.sensors.iter().zip(&mut frame.inputs) {
            *value = match inputs {
                None => Sample::Missing,
                Some(image) => match sensor {
                    Sensor::Numeric(h) => {
                        convert(h.get(image).expect("fixed shape"), ProcessValue::Numeric)
                    }
                    Sensor::Integer(h) => {
                        convert(h.get(image).expect("fixed shape"), ProcessValue::Integer)
                    }
                    Sensor::Digital(h) => {
                        convert(h.get(image).expect("fixed shape"), ProcessValue::Digital)
                    }
                },
            };
        }
        Some(frame)
    }

    /**
     * Retain ownership on backpressure. No allocation or drop on the worker.
     */
    pub(crate) fn restore(&mut self, frame: Box<Frame>) {
        self.current = Some(frame);
    }
}
