//! Existing construction entry points, sharing the motion builder and startup checks.

use super::{Controller, MotionConfig};
use crate::{AxisOwnership, Bus, Configuration, CycleScheduler, CycleTiming, Error};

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
        Self::builder(configuration, bus, MotionConfig::default()).build()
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
        Self::builder(
            configuration,
            bus,
            MotionConfig::Planned {
                axes: Some(ownership),
            },
        )
        .build()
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
        Self::builder(configuration, bus, MotionConfig::default())
            .cycle_timing(observe)
            .build()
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
        Self::builder(configuration, bus, MotionConfig::default())
            .scheduler(scheduler)
            .build()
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
        Self::builder(configuration, bus, MotionConfig::default())
            .scheduler(scheduler)
            .cycle_timing(observe)
            .build()
    }

    /**
     * Select one independently driven linear axis by zero-based machine index.
     * The caller must rule out mechanical coupling with held axes. All drives
     * start stationary. Use [`Self::set_velocity`] for the first target.
     * Program downloads and mode selection are disabled.
     *
     * # Errors
     *
     * Returns [`Error::Configuration`] for an invalid index or unusable
     * limits. Bus and worker startup can also fail as in [`Self::new`].
     */
    pub fn new_reactive(
        configuration: Configuration,
        bus: impl Bus,
        axis: usize,
    ) -> Result<Self, Error> {
        Self::builder(configuration, bus, MotionConfig::Reactive { axis }).build()
    }

    /**
     * Start as in [`Self::new_reactive`] with a custom scheduler and timing
     * observer. The callback constraints of [`Self::new_with_cycle_timing`]
     * apply. Scheduler preparation can also return [`Error::Scheduling`].
     */
    pub fn new_reactive_with_scheduler_and_cycle_timing(
        configuration: Configuration,
        bus: impl Bus,
        axis: usize,
        scheduler: impl CycleScheduler,
        observe: impl FnMut(CycleTiming) + Send + 'static,
    ) -> Result<Self, Error> {
        Self::builder(configuration, bus, MotionConfig::Reactive { axis })
            .scheduler(scheduler)
            .cycle_timing(observe)
            .build()
    }

    /**
     * Bind one planned group and one reactive axis for successive runs.
     *
     * The check must confirm independent linear coordinates in the same
     * machine order, including compatibility with all remaining held axes.
     * Use [`Self::play_with_velocity`] or [`Self::play`] after loading a
     * program. A settled stop or completion permits another run.
     *
     * # Errors
     *
     * Returns [`Error::Configuration`] for conflicting or invalid ownership
     * or a failed mechanical check, plus the startup errors of [`Self::new`].
     */
    pub fn new_composite(
        configuration: Configuration,
        bus: impl Bus,
        planned: AxisOwnership,
        reactive_axis: usize,
        mechanically_independent: impl FnOnce(AxisOwnership, AxisOwnership) -> bool,
    ) -> Result<Self, Error> {
        Self::builder(
            configuration,
            bus,
            MotionConfig::composite(planned, reactive_axis, mechanically_independent),
        )
        .build()
    }

    /**
     * Start as in [`Self::new_composite`] with the scheduling and observer
     * constraints of [`Self::new_with_scheduler_and_cycle_timing`].
     *
     * # Errors
     *
     * Scheduler preparation may also return [`Error::Scheduling`].
     */
    pub fn new_composite_with_scheduler_and_cycle_timing(
        configuration: Configuration,
        bus: impl Bus,
        planned: AxisOwnership,
        reactive_axis: usize,
        mechanically_independent: impl FnOnce(AxisOwnership, AxisOwnership) -> bool,
        scheduler: impl CycleScheduler,
        observe: impl FnMut(CycleTiming) + Send + 'static,
    ) -> Result<Self, Error> {
        Self::builder(
            configuration,
            bus,
            MotionConfig::composite(planned, reactive_axis, mechanically_independent),
        )
        .scheduler(scheduler)
        .cycle_timing(observe)
        .build()
    }
}
