//! Register the standard CNC state tree and publish coherent snapshots.

use crate::{Execution, Mode, SchedulingStatus, actor::Actor};
use boundless_state::{Error, Handle, Registry};

/**
 * Typed handles for one configured axis and its joint projection.
 */
#[derive(Clone)]
struct AxisNodes {
    actual: Handle<f64>,
    commanded: Handle<f64>,
    velocity: Handle<f64>,
    joint: Handle<f64>,
}

/**
 * Standard state tree registered once and updated in atomic transactions.
 */
#[derive(Clone)]
pub(crate) struct Publication {
    pub(crate) process: Option<std::sync::Arc<crate::process::Publisher>>,
    registry: Registry,
    mode: Handle<Mode>,
    execution: Handle<Execution>,
    fault: Handle<Option<String>>,
    active: Handle<Option<String>>,
    commands: Vec<Handle<bool>>,
    auto_loaded: Handle<bool>,
    mdi_loaded: Handle<bool>,
    path: Handle<Option<String>>,
    hash: Handle<Option<String>>,
    source: Handle<Option<String>>,
    axes: Vec<AxisNodes>,
    timing: Vec<Handle<u64>>,
}

impl Publication {
    /**
     * Register the worker's effective startup policy and any fallback reason.
     */
    pub(crate) fn publish_scheduling(&self, status: SchedulingStatus) -> Result<(), Error> {
        self.registry
            .register("/machine/scheduling/policy", status.policy)?;
        self.registry.register(
            "/machine/scheduling/fallback",
            status.fallback.map(|error| error.to_string()),
        )?;
        Ok(())
    }

    /**
     * Register the standard tree once. Each linear joint maps one-to-one
     * to a physical axis in the supported Cartesian machine.
     */
    pub fn new(registry: &Registry, id: String, names: &[String]) -> Result<Self, Error> {
        registry.register("/machine/id", id)?;
        registry.register("/machine/kinematics", "cartesian".to_string())?;
        let mut axes = Vec::new();
        for name in names {
            let path = format!("/motion/axes/{name}");
            registry.register(&format!("{path}/unit"), "mm".to_string())?;
            axes.push(AxisNodes {
                actual: registry.register(&format!("{path}/actual"), 0.)?,
                commanded: registry.register(&format!("{path}/commanded"), 0.)?,
                velocity: registry.register(&format!("{path}/velocity"), 0.)?,
                joint: registry.register(&format!("/motion/joints/{name}/actual"), 0.)?,
            });
        }
        let commands = [
            "play",
            "pause",
            "stop",
            "download",
            "mode/auto",
            "mode/manual",
            "mode/mdi",
        ]
        .iter()
        .map(|name| registry.register(&format!("/cnc/commands/{name}"), false))
        .collect::<Result<_, _>>()?;
        let timing = [
            "cycles",
            "max_late_us",
            "total_jitter_ns",
            "max_interval_us",
            "underruns",
        ]
        .iter()
        .map(|name| registry.register(&format!("/machine/timing/{name}"), 0_u64))
        .collect::<Result<_, _>>()?;
        Ok(Self {
            process: None,
            registry: registry.clone(),
            commands,
            axes,
            timing,
            mode: registry.register("/cnc/mode", Mode::Manual)?,
            execution: registry.register("/cnc/execution", Execution::Empty)?,
            active: registry.register("/cnc/active", None)?,
            fault: registry.register("/cnc/fault", None)?,
            auto_loaded: registry.register("/cnc/auto/loaded", false)?,
            mdi_loaded: registry.register("/cnc/mdi/loaded", false)?,
            path: registry.register("/cnc/auto/path", None)?,
            hash: registry.register("/cnc/auto/hash", None)?,
            source: registry.register("/cnc/mdi/source", None)?,
        })
    }

    /**
     * Publish the terminal state after the controller workers have exited.
     *
     * Clear every command flag, remove the active selection, and publish any
     * active or ready execution as stopped unless a motion fault code requires
     * a faulted terminal state. Already terminal states keep their execution.
     */
    pub fn finish(&self, fault: Option<&str>) -> Result<(), Error> {
        let mut tx = self.registry.transaction();
        let current = self.execution.read(&self.registry)?;
        if let Some(code) = fault {
            tx.set(&self.execution, Execution::Faulted)?;
            tx.set(&self.fault, Some(code.to_owned()))?;
        } else if current.active() || current == Execution::Ready {
            tx.set(&self.execution, Execution::Stopped)?;
        }
        tx.set(&self.active, None)?;
        for command in &self.commands {
            tx.set(command, false)?;
        }
        tx.commit()?;
        if let Some(process) = &self.process {
            process.invalidate()?;
            process.lifecycle(self.execution.read(&self.registry)?)?;
        }
        Ok(())
    }

    /**
     * Commit availability with the lifecycle and latest received drive sample.
     * Copy large immutable metadata only on buffer or selection changes.
     */
    pub fn publish(&self, actor: &Actor, metadata: bool) -> Result<(), Error> {
        let mut tx = self.registry.transaction();
        tx.set(&self.mode, actor.mode)?;
        tx.set(&self.execution, actor.execution)?;
        let active = match actor.mode {
            Mode::Auto if actor.execution.active() => {
                actor.auto.as_ref().map(|(path, _)| path.clone())
            }
            Mode::Mdi if actor.execution.active() => Some("MDI".to_owned()),
            _ => None,
        };
        tx.set(&self.active, active)?;
        tx.set(&self.fault, actor.fault.map(str::to_owned))?;
        for (command, value) in self.commands.iter().zip(actor.availability()) {
            tx.set(command, value)?;
        }
        if metadata {
            tx.set(&self.auto_loaded, actor.auto.is_some())?;
            tx.set(&self.mdi_loaded, actor.mdi.is_some())?;
            tx.set(
                &self.path,
                actor.auto.as_ref().map(|(path, _)| path.clone()),
            )?;
            tx.set(
                &self.hash,
                actor.auto.as_ref().map(|(_, program)| program.hash.clone()),
            )?;
            tx.set(
                &self.source,
                actor.mdi.as_ref().map(|program| program.source.clone()),
            )?;
        }
        let sample = &actor.sample;
        for (index, axis) in self.axes.iter().enumerate() {
            let drive = sample.feedback[index];
            if drive.position.is_finite() && drive.velocity.is_finite() {
                tx.set(&axis.actual, drive.position)?;
                tx.set(&axis.joint, drive.position)?;
                tx.set(&axis.velocity, drive.velocity)?;
            }
            tx.set(&axis.commanded, sample.command[index].position)?;
        }
        for (handle, value) in self.timing.iter().zip([
            sample.cycles,
            sample.max_late_us,
            sample.total_jitter_ns,
            sample.max_interval_us,
            sample.underruns,
        ]) {
            tx.set(handle, value)?;
        }
        tx.commit()?;
        if let Some(process) = &self.process {
            process.lifecycle(actor.execution)?;
        }
        Ok(())
    }
}
