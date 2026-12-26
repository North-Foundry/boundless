//! Resolve every path, permission and typed slot before launching either thread.
use super::mailbox::Mailbox;
use super::{
    EXECUTION, Frame, ProcessStatus, ProcessValue, Publisher, Worker,
    exchange::{Destination, Sensor},
    publication::Writer,
};
use crate::{Bus, Error, Execution};
use boundless_hal::Sample;
use boundless_sdk::process::{Association, ProcessMapping};
use boundless_state::Registry;
use std::sync::{Arc, Mutex, OnceLock};

/**
 * The registry belongs to the configuring application. Mapping never grants
 * permissions. An unconfigured machine keeps its ordinary private registry.
 */
pub(crate) fn resolve(
    mapping: ProcessMapping,
    bus: &impl Bus,
) -> Result<(Registry, Arc<Publisher>, Worker), Error> {
    let layout = bus.channel_layout().ok_or(Error::Configuration)?;
    let (registry, bindings, associations) = mapping.into_parts();
    if layout.layout() != bus.layout() || !bindings.belongs_to(&registry) {
        return Err(Error::Configuration);
    }
    let mut sensors = Vec::new();
    let mut destinations = Vec::new();
    let mut writers = Vec::new();

    let mut status = ProcessStatus::default();
    let mut code = None;
    macro_rules! input {
        ($path:ident,$port:ident,$kind:ident) => {{
            if !layout.contains_input($port) || $path == EXECUTION {
                return Err(Error::Configuration);
            }
            bindings.validate_input(&$path)?;
            writers.push(Writer::$kind(bindings.write(&$path)?));
            sensors.push(Sensor::$kind($port));
            status.inputs.push(($path, Sample::Missing));
        }};
    }
    macro_rules! output {
        ($path:ident,$port:ident,$kind:ident,$ty:ty) => {{
            if !layout.contains_output($port) {
                return Err(Error::Configuration);
            }
            bindings.validate_output(&$path)?;
            if $path == EXECUTION {
                bindings.validate_runtime_writer(&$path)?;
                let handle = bindings.read_write::<i64>(&$path)?;
                for state in [
                    Execution::Empty,
                    Execution::Ready,
                    Execution::Running,
                    Execution::Pausing,
                    Execution::Paused,
                    Execution::Stopping,
                    Execution::Stopped,
                    Execution::Completed,
                    Execution::Faulted,
                ] {
                    handle.writer().validate(&state.code())?;
                }
                code = Some(handle);
            }
            bindings.read::<$ty>(&$path)?;
            destinations.push(Destination::$kind($port));
            status
                .acquired
                .push(($path, ProcessValue::$kind(Default::default())));
        }};
    }
    for association in associations {
        match association {
            Association::InputDigital(path, port) => input!(path, port, Digital),
            Association::InputInteger(path, port) => input!(path, port, Integer),
            Association::InputNumeric(path, port) => input!(path, port, Numeric),
            Association::OutputDigital(path, port) => output!(path, port, Digital, bool),
            Association::OutputInteger(path, port) => output!(path, port, Integer, i64),
            Association::OutputNumeric(path, port) => output!(path, port, Numeric, f64),
        }
    }
    let paths: Vec<_> = status
        .acquired
        .iter()
        .map(|(path, _)| path.as_str())
        .collect();
    let (reader, receipt) = bindings.output_handoff(&paths)?;
    let mut current = Box::new(Frame {
        inputs: vec![Sample::Missing; sensors.len()],
        outputs: Vec::with_capacity(destinations.len()),
        versions: Vec::with_capacity(destinations.len()),
        acquired_for: 0,
        transmitted_at: None,
    });
    for (index, port) in destinations.iter().enumerate() {
        let (bits, version) = reader.initial(index);
        current.outputs.push(port.decode(bits));
        current.versions.push(version);
    }
    let publisher = Arc::new(Publisher {
        bindings,
        writers,
        code,
        deferred: Mutex::new(None),
        receipt,
        paths: paths.into_iter().map(str::to_owned).collect(),

        wake: OnceLock::new(),
        status: Mutex::new(status),
    });
    publisher.lifecycle(Execution::Empty)?;
    Ok((
        registry,
        publisher,
        Worker {
            sensors,
            destinations,
            reader,
            cutoff: 0,
            mailbox: Mailbox::new(&current),
            current,
        },
    ))
}
