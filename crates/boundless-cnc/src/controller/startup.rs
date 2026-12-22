//! Initialize the CNC, start its workers and verify scheduling before returning.

use super::{Controller, Shutdown};
use crate::{
    AxisOwnership, Bus, Configuration, CycleScheduler, CycleTiming, Error, MotionSource,
    PortableScheduler, ShutdownError, actor::Actor, cycle, publication::Publication,
    ramp::ramp_width,
};
use boundless_state::Registry;
use crossbeam_channel::bounded;
use std::{
    sync::{Arc, Mutex},
    thread,
    time::Duration,
};

impl Controller {
    /**
     * Initialize the bus and start the command actor and cyclic worker.
     *
     * The machine starts in Manual mode with empty program buffers. The initial
     * commanded positions come from stationary, enabled drive feedback.
     *
     * # Errors
     *
     * Returns [`Error::Configuration`] for an empty machine ID, invalid axis
     * configuration, unusable motion limits, a cycle outside 100 µs to 50 ms
     * inclusive, or invalid initial feedback. Bus initialization, state
     * registration, and worker startup can also fail.
     */
    pub fn new(configuration: Configuration, bus: impl Bus) -> Result<Self, Error> {
        Self::start::<false>(configuration, bus, PortableScheduler, |_| {}, None)
    }

    /**
     * Plan only on the selected, independently driven linear machine axes.
     *
     * The caller must ensure these are direct millimeter coordinates that
     * can move independently of the held axes. Bus identifiers alone cannot
     * establish mechanical independence. Coupled or transformed coordinates
     * are unsupported. Use [`Self::new`] to plan on every machine axis.
     *
     * Compiled coordinates follow ascending machine indices, regardless of
     * declaration order. Programs addressing unowned axes fail compilation.
     *
     * # Errors
     *
     * Returns the startup errors of [`Self::new`] or [`Error::Configuration`]
     * if the ownership was declared for a different machine width.
     */
    pub fn new_with_independent_planned_axes(
        configuration: Configuration,
        bus: impl Bus,
        ownership: AxisOwnership,
    ) -> Result<Self, Error> {
        Self::start::<false>(
            configuration,
            bus,
            PortableScheduler,
            |_| {},
            Some(ownership),
        )
    }

    /**
     * Start a controller with a timing observer on the cyclic worker.
     *
     * Observe completed exchanges through monotonic timestamps. The callback
     * runs after the measured work and should only record a bounded amount of
     * data without allocating or blocking. It is omitted on terminal cycles.
     *
     * # Errors
     *
     * Returns the same startup errors as [`Self::new`].
     */
    pub fn new_with_cycle_timing(
        configuration: Configuration,
        bus: impl Bus,
        observe: impl FnMut(CycleTiming) + Send + 'static,
    ) -> Result<Self, Error> {
        Self::start::<true>(configuration, bus, PortableScheduler, observe, None)
    }

    /**
     * Initialize with a caller-provided scheduler for the cyclic thread.
     *
     * The backend is moved to the cyclic worker. Startup waits for its
     * preparation result before returning a live controller.
     *
     * # Errors
     *
     * Returns the same errors as [`Self::new`], or [`Error::Scheduling`] when
     * the backend cannot prepare the worker.
     */
    pub fn new_with_scheduler(
        configuration: Configuration,
        bus: impl Bus,
        scheduler: impl CycleScheduler,
    ) -> Result<Self, Error> {
        Self::start::<false>(configuration, bus, scheduler, |_| {}, None)
    }

    /**
     * Start with both a caller-provided scheduler and a timing observer.
     *
     * See [`Self::new_with_scheduler`] for startup failures and
     * [`Self::new_with_cycle_timing`] for callback constraints.
     */
    pub fn new_with_scheduler_and_cycle_timing(
        configuration: Configuration,
        bus: impl Bus,
        scheduler: impl CycleScheduler,
        observe: impl FnMut(CycleTiming) + Send + 'static,
    ) -> Result<Self, Error> {
        Self::start::<true>(configuration, bus, scheduler, observe, None)
    }

    /**
     * Initialize worker ownership with timing selected at compile time.
     */
    fn start<const OBSERVE_TIMING: bool>(
        configuration: Configuration,
        bus: impl Bus,
        mut scheduler: impl CycleScheduler,
        observe: impl FnMut(CycleTiming) + Send + 'static,
        planned: Option<AxisOwnership>,
    ) -> Result<Self, Error> {
        let mut bus = cycle::Owner(bus);
        let Configuration { id, axes, limits } = configuration;
        let count = axes.len();
        let full = AxisOwnership::all(count).map_err(|_| Error::Configuration)?;
        let ownership = planned.unwrap_or(full);
        let execution = cycle::path_clock::Clock::new(ownership);
        if id.is_empty()
            || execution.axis_ownership(count).is_err()
            || !(Duration::from_micros(100)..=Duration::from_millis(50)).contains(&limits.cycle)
            || [limits.velocity, limits.acceleration, limits.jerk]
                .iter()
                .any(|value| !value.is_finite() || *value <= 0.)
        {
            return Err(Error::Configuration);
        }
        ramp_width(limits)?;
        let names = axes.iter().map(|axis| axis.id.clone()).collect::<Vec<_>>();
        boundless_runtime::compile(&names, "G90").map_err(|_| Error::Configuration)?;
        let sample = bus.initialize(&axes, limits.cycle)?;
        let registry = Registry::new();
        let publication = Publication::new(&registry, id, &names)?;
        let planned_axes = if ownership == full {
            names
        } else {
            ownership
                .indices()
                .map(|axis| names[axis].clone())
                .collect()
        };
        let (actions, receive_actions) = bounded(2);
        let (reports, receive_reports) = bounded(8);
        let (sender, requests) = bounded(16);
        let actor = Actor::new(actions, limits, ownership, sample);
        publication.publish(&actor, true)?;
        let actor_publication = publication.clone();
        let actor = thread::Builder::new()
            .name("cnc".into())
            .spawn(move || actor.serve(requests, receive_reports, actor_publication))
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
            shutdown: Arc::new(Mutex::new(Shutdown::Running { actor, motion })),
            publication,
            scheduling,
        };
        if let Err(error) = controller.publication.publish_scheduling(scheduling) {
            controller.shutdown();
            return Err(error.into());
        }
        Ok(controller)
    }
}
