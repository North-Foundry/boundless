//! Initialize the CNC, start its workers and verify scheduling before returning.

use super::{Controller, MotionConfig, Shutdown};
use crate::{
    AxisOwnership, Bus, Composite, Configuration, CycleScheduler, CycleTiming, Error,
    ShutdownError,
    actor::{Actions, Actor},
    cycle::{self, Action, MotionExecution, Sample, reactive::Reactive},
    publication::Publication,
    ramp::ramp_width,
};
use boundless_state::Registry;
use crossbeam_channel::{Sender, bounded};
use std::{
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
        process_velocity: Option<usize>,
    ) -> Result<Self, Error> {
        let bus = cycle::Owner(bus);
        let count = configuration.axes.len();
        let limits = configuration.limits;
        let full = AxisOwnership::all(count).map_err(|_| Error::Configuration)?;
        if process_velocity.is_some_and(|channel| {
            channel >= crate::ProcessInputs::NUMERIC_COUNT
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
        let single = |axis| AxisOwnership::new(count, &[axis]).map_err(|_| Error::Configuration);
        match motion {
            MotionConfig::Planned { axes } => {
                let ownership = axes.unwrap_or(full);
                if ownership.axis_count() != count {
                    return Err(Error::Configuration);
                }
                let (retire, retired) = bounded(1);
                Self::launch::<OBSERVE_TIMING, _>(
                    configuration,
                    bus,
                    scheduler,
                    observe,
                    |_| {
                        Ok((
                            cycle::path_clock::Clock::persistent(ownership, retire),
                            None,
                        ))
                    },
                    |tx| Actions::Planned { tx, retired },
                )
            }
            MotionConfig::Reactive { axis } => {
                single(axis)?;
                Self::launch::<OBSERVE_TIMING, _>(
                    configuration,
                    bus,
                    scheduler,
                    observe,
                    |sample| {
                        let mut reactive = Reactive::new(axis, count, limits, sample)?;
                        let mailbox = reactive.connect(process_velocity);
                        Ok((reactive, mailbox))
                    },
                    Actions::Reactive,
                )
            }
            MotionConfig::Operations {
                operations,
                compatible,
            } => {
                let (publisher, reader) = cycle::reactive::observation::mixed(&operations)?;
                let axes = configuration.axes.clone();
                Self::launch::<OBSERVE_TIMING, _>(
                    configuration,
                    bus,
                    scheduler,
                    observe,
                    |sample| {
                        let execution = cycle::operations::Operations::prepare(
                            operations, compatible, &axes, limits, sample, publisher,
                        )?;
                        Ok((execution, None))
                    },
                    |tx| Actions::Traversals { tx, reader },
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
                    bus,
                    scheduler,
                    observe,
                    |sample| {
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
                let (retire, retired) = bounded(1);
                Self::launch::<OBSERVE_TIMING, _>(
                    configuration,
                    bus,
                    scheduler,
                    observe,
                    |sample| {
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
                )
            }
        }
    }

    /** Bind the typed action channel once, before either worker starts. */
    fn launch<const OBSERVE_TIMING: bool, E: MotionExecution + Send + 'static>(
        configuration: Configuration,
        mut bus: cycle::Owner<impl Bus>,
        mut scheduler: impl CycleScheduler,
        observe: impl FnMut(CycleTiming) + Send + 'static,
        build: impl FnOnce(&Sample) -> Result<(E, Option<Arc<crate::velocity_stream::Mailbox>>), Error>,
        channel: impl FnOnce(Sender<Action<E::Start>>) -> Actions,
    ) -> Result<Self, Error>
    where
        E::Start: Send + 'static,
    {
        let Configuration { id, axes, limits } = configuration;
        let count = axes.len();
        let names = axes.iter().map(|axis| axis.id.clone()).collect::<Vec<_>>();
        boundless_runtime::compile(&names, "G90").map_err(|_| Error::Configuration)?;
        let sample = bus.initialize(&axes, limits.cycle)?;
        let (execution, velocity) = build(&sample)?;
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
        let registry = Registry::new();
        let publication = Publication::new(&registry, id, &names)?;
        let planned_axes = if ownership.indices().count() == count {
            names
        } else {
            ownership
                .indices()
                .map(|axis| names[axis].clone())
                .collect()
        };
        let (reports, receive_reports) = bounded(cycle::REPORT_CAPACITY);
        let (sender, requests) = bounded(16);
        let (lifetime, actor_exit) = bounded(0);
        let traversals = match &actions {
            Actions::Traversals { reader, .. } => Some(reader.snapshot.clone()),
            _ => None,
        };
        let program_execution =
            matches!(actions, Actions::Planned { .. } | Actions::Composite { .. });
        let actor = Actor::new(actions, limits, ownership, sample);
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
            planned_axes: Arc::new(planned_axes),
            sender,
            actor_exit,
            shutdown: Arc::new(Mutex::new(Shutdown::Running { actor, motion })),
            publication,
            scheduling,
            program_execution,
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
