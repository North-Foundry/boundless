//! Initialize the CNC, start its workers and verify scheduling before returning.

use super::{Controller, MotionConfig, Shutdown, builder::DialectFactory};
use crate::{
    Axis, AxisOwnership, Bus, Composite, Configuration, CycleScheduler, CycleTiming, Error,
    ShutdownError,
    actor::{Actions, Actor},
    cycle::{self, Action, MotionExecution, Sample, reactive::Reactive},
    publication::Publication,
    ramp::ramp_width,
};
use boundless_runtime::Runtime;
use boundless_sdk::gcode::Address;
use boundless_state::Registry;
use crossbeam_channel::{Sender, bounded};
use std::{
    collections::HashSet,
    sync::{Arc, Mutex},
    thread,
    time::Duration,
};

impl Controller {
    /**
     * Validate the machine and select the concrete execution once at startup.
     */
    pub(super) fn initialize<const OBSERVE_TIMING: bool>(
        configuration: Configuration,
        bus: impl Bus,
        scheduler: impl CycleScheduler,
        observe: impl FnMut(CycleTiming) + Send + 'static,
        motion: MotionConfig<'_>,
        process: super::builder::ProcessConfig,
        dialect: Option<DialectFactory>,
    ) -> Result<Self, Error> {
        let bus = cycle::Owner(bus);
        let layout = bus.0.layout();
        layout.validate().map_err(|_| Error::Configuration)?;
        let process_velocity = process.velocity;
        let outputs = match process.outputs {
            Some(outputs) if outputs.channels() == layout.outputs => outputs,
            Some(_) => return Err(Error::Configuration),
            None => crate::ProcessOutputs::new(layout.outputs)?,
        };
        let count = configuration.axes.len();
        let limits = configuration.limits;
        let full = AxisOwnership::all(count).map_err(|_| Error::Configuration)?;
        if process_velocity.is_some_and(|channel| {
            channel >= layout.inputs.numeric
                || matches!(
                    motion,
                    MotionConfig::Planned { .. }
                        | MotionConfig::Traversals { .. }
                        | MotionConfig::Operations { .. }
                )
        }) || configuration.id.is_empty()
            || !(Duration::from_micros(100)..=Duration::from_millis(50)).contains(&limits.cycle)
            || [limits.velocity, limits.acceleration, limits.jerk]
                .iter()
                .any(|value| !value.is_finite() || *value <= 0.)
        {
            return Err(Error::Configuration);
        }
        if matches!(
            motion,
            MotionConfig::Planned { .. } | MotionConfig::Composite { .. }
        ) {
            ramp_width(limits)?;
        }
        // Validate every named machine axis even when no G-code is used,
        // including axes held outside a partial planned group.
        let mut addresses = HashSet::with_capacity(count);
        for axis in &configuration.axes {
            let address = Address::new(&axis.id).map_err(|_| Error::Configuration)?;
            if !addresses.insert(address) {
                return Err(Error::Configuration);
            }
        }
        let single = |axis| AxisOwnership::new(count, &[axis]).map_err(|_| Error::Configuration);
        match motion {
            MotionConfig::Planned { axes } => {
                let ownership = axes.unwrap_or(full);
                if ownership.axis_count() != count {
                    return Err(Error::Configuration);
                }
                let runtime = configure_runtime(dialect, &configuration.axes, ownership)?;
                let (retire, retired) = bounded(1);
                Self::launch::<OBSERVE_TIMING, _>(
                    configuration,
                    (bus, layout, outputs, process.mapping),
                    scheduler,
                    observe,
                    |_, _| {
                        Ok((
                            cycle::path_clock::Clock::persistent(ownership, retire),
                            None,
                        ))
                    },
                    |tx| Actions::Planned { tx, retired },
                    Some(runtime),
                )
            }
            MotionConfig::Reactive { axis } => {
                single(axis)?;
                Self::launch::<OBSERVE_TIMING, _>(
                    configuration,
                    (bus, layout, outputs, process.mapping),
                    scheduler,
                    observe,
                    |sample, _| {
                        let mut reactive = Reactive::new(axis, count, limits, sample)?;
                        let mailbox = reactive.connect(process_velocity);
                        Ok((reactive, mailbox))
                    },
                    Actions::Reactive,
                    None,
                )
            }
            MotionConfig::Operations {
                operations,
                compatible,
                capacity,
            } => {
                let runtime = dialect
                    .map(|factory| configure_runtime(Some(factory), &configuration.axes, full))
                    .transpose()?;
                if !(1..=256).contains(&capacity)
                    || operations.len() == 0
                    || operations.traversal_capacity() > 65536
                {
                    return Err(Error::Configuration);
                }
                let (publisher, reader) =
                    cycle::reactive::observation::mixed(operations.traversal_capacity());
                let snapshot = reader.snapshot.clone();
                let axes = configuration.axes.clone();
                Self::launch::<OBSERVE_TIMING, _>(
                    configuration,
                    (bus, layout, outputs, process.mapping),
                    scheduler,
                    observe,
                    |sample, process| {
                        if let (Some((_, mapping)), Some(rt)) = (&process, &runtime) {
                            mapping.validate_planning(rt)?;
                        }
                        let execution = cycle::operations::Operations::prepare(
                            operations, compatible, &axes, limits, sample, publisher, runtime,
                            capacity, process,
                        )?;
                        snapshot.lock().map_err(|_| Error::Unavailable)?.operation =
                            Some(execution.operation_status());
                        Ok((execution, None))
                    },
                    |tx| Actions::Traversals { tx, reader },
                    None,
                )
            }
            MotionConfig::Traversals {
                sequence,
                limits: physical,
                compatible,
            } => {
                let (publisher, reader) =
                    cycle::reactive::observation::prepare(sequence.items.len());
                let axes = configuration.axes.clone();
                Self::launch::<OBSERVE_TIMING, _>(
                    configuration,
                    (bus, layout, outputs, process.mapping),
                    scheduler,
                    observe,
                    |sample, _| {
                        let execution = super::traversals::prepare(
                            sequence,
                            physical,
                            limits,
                            &axes,
                            sample,
                            compatible,
                            Some(publisher),
                        )?;
                        Ok((execution, None))
                    },
                    |tx| Actions::Traversals { tx, reader },
                    None,
                )
            }
            MotionConfig::Composite {
                planned,
                reactive_axis,
                mechanically_independent,
            } => {
                let reactive = single(reactive_axis)?;
                AxisOwnership::validate_disjoint(count, &[planned, reactive])
                    .map_err(|_| Error::Configuration)?;
                if !mechanically_independent(planned, reactive) {
                    return Err(Error::Configuration);
                }
                let runtime = configure_runtime(dialect, &configuration.axes, planned)?;
                let (retire, retired) = bounded(1);
                Self::launch::<OBSERVE_TIMING, _>(
                    configuration,
                    (bus, layout, outputs, process.mapping),
                    scheduler,
                    observe,
                    |sample, _| {
                        let mut source = Reactive::new(reactive_axis, count, limits, sample)?;
                        let mailbox = source.connect(process_velocity);
                        let pair = Composite::new(
                            cycle::path_clock::Clock::persistent(planned, retire),
                            source,
                            &sample.command[..count],
                            |a, b| (a, b) == (planned, reactive),
                        )?;
                        Ok((pair.persistent(limits), mailbox))
                    },
                    |tx| Actions::Composite {
                        tx,
                        planned,
                        retired,
                    },
                    Some(runtime),
                )
            }
        }
    }

    /** Bind the typed action channel once, before either worker starts. */
    fn launch<const OBSERVE_TIMING: bool, E: MotionExecution + Send + 'static>(
        configuration: Configuration,
        hardware: (
            cycle::Owner<impl Bus>,
            crate::ProcessLayout,
            crate::ProcessOutputs,
            Option<boundless_sdk::process::ProcessMapping>,
        ),
        mut scheduler: impl CycleScheduler,
        observe: impl FnMut(CycleTiming) + Send + 'static,
        build: impl FnOnce(
            &Sample,
            Option<(Registry, Arc<crate::process::Publisher>)>,
        ) -> Result<(E, Option<Arc<crate::velocity_stream::Mailbox>>), Error>,
        channel: impl FnOnce(Sender<Action<E::Start>>) -> Actions,
        runtime: Option<Arc<Runtime>>,
    ) -> Result<Self, Error>
    where
        E::Start: Send + 'static,
    {
        let Configuration { id, axes, limits } = configuration;
        let count = axes.len();
        let names = axes.iter().map(|axis| axis.id.clone()).collect::<Vec<_>>();
        let (mut bus, layout, outputs, mapping) = hardware;
        let channel_id = bus.0.channel_layout().map(|layout| layout.id());
        let (registry, publisher, worker) = if let Some(mapping) = mapping {
            let (registry, publisher, mut worker) = crate::process::resolve(mapping, &bus.0)?;
            worker.start(publisher.clone())?;
            (registry, Some(publisher), Some(worker))
        } else {
            (Registry::new(), None, None)
        };
        if let (Some(mapping), Some(rt)) = (&publisher, &runtime) {
            mapping.validate_planning(rt)?;
        }
        let mut sample = bus.initialize(&axes, limits.cycle)?;
        if channel_id != bus.0.channel_layout().map(|layout| layout.id())
            || sample.inputs.channels() != layout.inputs
            || bus.0.layout() != layout
        {
            return Err(Error::Configuration);
        }
        sample.outputs = outputs;
        let (execution, velocity) = build(
            &sample,
            publisher.as_ref().map(|p| (registry.clone(), p.clone())),
        )?;
        let ownership = execution
            .axis_ownership(count)
            .map_err(|_| Error::Configuration)?;
        let (sender, receive_actions) = bounded(2);
        let actions = channel(sender);
        // Only the clock's slots belong to the compiler and producer.
        let ownership = match &actions {
            Actions::Composite { planned, .. } => *planned,
            _ => ownership,
        };
        let mut publication = Publication::new(&registry, id, &names)?;
        publication.process = publisher;
        let (reports, receive_reports) = bounded(cycle::REPORT_CAPACITY);
        let (sender, requests) = bounded(16);
        let (lifetime, actor_exit) = bounded(0);
        let traversals = match &actions {
            Actions::Traversals { reader, .. } => Some(reader.snapshot.clone()),
            _ => None,
        };
        let actor = Actor::new(actions, limits, ownership, sample.snapshot());
        publication.publish(&actor, true)?;
        let actor_publication = publication.clone();
        let actor = thread::Builder::new()
            .name("cnc".into())
            .spawn(move || {
                let _lifetime = lifetime;
                actor.serve(requests, receive_reports, actor_publication);
            })
            .map_err(|_| Error::Unavailable)?;
        let (ready, startup) = bounded(1);
        let motion = match thread::Builder::new().name("motion".into()).spawn(move || {
            let scheduling = scheduler.prepare(limits.cycle);
            if ready.send(scheduling).is_err() || scheduling.is_err() {
                return scheduling.map(|_| ()).map_err(ShutdownError::Scheduling);
            }
            cycle::drive::<OBSERVE_TIMING, _>(
                bus,
                sample,
                count,
                limits.cycle,
                execution,
                receive_actions,
                reports,
                worker,
                scheduler,
                observe,
            )
        }) {
            Ok(worker) => worker,
            Err(error) => {
                // The failed spawn drops the report sender and the bus owner.
                actor.join().map_err(|_| Error::Unavailable)?;
                tracing::error!(%error, "could not start motion worker");
                return Err(Error::Unavailable);
            }
        };
        let scheduling = match startup.recv() {
            Ok(Ok(scheduling)) => scheduling,
            failed => {
                // Both workers unwind when the cyclic worker drops its channels.
                let _ = motion.join();
                let _ = actor.join();
                return match failed {
                    Ok(Err(error)) => Err(Error::Scheduling(error)),
                    _ => Err(Error::Unavailable),
                };
            }
        };
        let controller = Self {
            registry,
            runtime,
            sender,
            actor_exit,
            shutdown: Arc::new(Mutex::new(Shutdown::Running { actor, motion })),
            publication,
            scheduling,
            traversals,
            velocity,
        };
        if let Err(error) = controller.publication.publish_scheduling(scheduling) {
            controller.shutdown();
            return Err(error.into());
        }
        Ok(controller)
    }
}

/**
 * Link the application dialect to the exact ordered planned axes before launch.
 */
fn configure_runtime(
    dialect: Option<DialectFactory>,
    axes: &[Axis],
    ownership: AxisOwnership,
) -> Result<Arc<Runtime>, Error> {
    let factory = dialect.ok_or(Error::Configuration)?;
    let names: Vec<_> = ownership
        .indices()
        .map(|index| axes[index].id.clone())
        .collect();
    let runtime = factory(&names)?;
    if runtime.axis_names() != names {
        return Err(Error::Configuration);
    }
    Ok(Arc::new(runtime))
}
