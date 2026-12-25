//! Startup-only motion selection and optional cyclic services.

use super::Controller;
use crate::{
    AxisOwnership, Bus, Configuration, CycleScheduler, CycleTiming, Error, PortableScheduler,
};

/**
 * Fixed control strategy in the axis order of [`Configuration`].
 * The default plans on every machine axis. Partial and reactive assignments
 * require direct linear coordinates independent of the held axes.
 */
#[non_exhaustive]
pub enum MotionConfig<'a> {
    /// Execute an AUTO or MDI program on the selected axes.
    Planned {
        /// Use `None` for the whole machine or specify independent slots.
        axes: Option<AxisOwnership>,
    },
    /// Control velocity on one axis and hold the other references.
    Reactive {
        /// Zero-based machine index.
        axis: usize,
    },
    /// Plan and control velocity concurrently. See [`Self::composite`].
    Composite {
        /// Exclusive planned slots in machine order.
        planned: AxisOwnership,
        /// Exclusive zero-based velocity axis.
        reactive_axis: usize,
        /// One-time approval of the two groups and any held slots.
        mechanically_independent: Box<dyn FnOnce(AxisOwnership, AxisOwnership) -> bool + 'a>,
    },
}

impl Default for MotionConfig<'_> {
    /**
     * Plan on every machine axis.
     */
    fn default() -> Self {
        Self::Planned { axes: None }
    }
}

impl<'a> MotionConfig<'a> {
    /**
     * Supply a machine-specific check for independent linear motion.
     * It receives the planned and reactive ownership sets after disjointness
     * validation, before bus initialization. It may borrow setup data.
     */
    pub fn composite(
        planned: AxisOwnership,
        reactive_axis: usize,
        mechanically_independent: impl FnOnce(AxisOwnership, AxisOwnership) -> bool + 'a,
    ) -> Self {
        Self::Composite {
            planned,
            reactive_axis,
            mechanically_independent: Box::new(mechanically_independent),
        }
    }
}

/** Configure the worker before [`Self::build`] initializes the hardware. */
#[must_use]
pub struct ControllerBuilder<'a, B, S = PortableScheduler, O = fn(CycleTiming)> {
    configuration: Configuration,
    bus: B,
    motion: MotionConfig<'a>,
    scheduler: S,
    observe: Option<O>,
    process_velocity: Option<usize>,
}

impl Controller {
    /**
     * Select motion independently from the scheduler and timing observer.
     * Defaults to portable scheduling with timing observation disabled.
     *
     * ```
     * use boundless_cnc::{Axis, Configuration, Controller, Limits, MotionConfig};
     * use boundless_primitives::VirtualBus;
     * use std::time::Duration;
     *
     * let machine = Configuration {
     *     id: "linear".into(),
     *     axes: vec![Axis { id: "X".into(), initial: 0. }],
     *     limits: Limits { velocity: 10., acceleration: 100., jerk: 1000.,
     *                      cycle: Duration::from_millis(1) },
     * };
     * let cnc = Controller::builder(machine, VirtualBus::default(),
     *     MotionConfig::Reactive { axis: 0 }).build().unwrap();
     * cnc.try_shutdown().unwrap();
     * ```
     */
    pub fn builder<B: Bus>(
        configuration: Configuration,
        bus: B,
        motion: MotionConfig<'_>,
    ) -> ControllerBuilder<'_, B> {
        ControllerBuilder {
            configuration,
            bus,
            motion,
            scheduler: PortableScheduler,
            observe: None,
            process_velocity: None,
        }
    }
}

impl<'a, B, S, O> ControllerBuilder<'a, B, S, O> {
    /**
     * Give one zero-based numerical process channel exclusive authority
     * over the reactive velocity in signed mm/s. Requires reactive or
     * composite motion. Software velocity commands and streams are inhibited.
     *
     * Exchange N supplies the target for the command sent at N + 1.
     * Missing, stale or nonfinite samples request zero for that evaluation.
     * A fresh value can move the axis again while the controller is running.
     * This setting never starts or resumes motion.
     */
    pub fn process_velocity(mut self, channel: usize) -> Self {
        self.process_velocity = Some(channel);
        self
    }

    /**
     * Prepare this scheduler on the cyclic thread before returning the controller.
     */
    pub fn scheduler<T: CycleScheduler>(self, scheduler: T) -> ControllerBuilder<'a, B, T, O> {
        ControllerBuilder {
            configuration: self.configuration,
            bus: self.bus,
            motion: self.motion,
            process_velocity: self.process_velocity,
            scheduler,
            observe: self.observe,
        }
    }

    /**
     * Observe completed cycles. The callback must be bounded, nonblocking and allocation-free.
     */
    pub fn cycle_timing<F: FnMut(CycleTiming) + Send + 'static>(
        self,
        observe: F,
    ) -> ControllerBuilder<'a, B, S, F> {
        ControllerBuilder {
            configuration: self.configuration,
            bus: self.bus,
            motion: self.motion,
            process_velocity: self.process_velocity,
            scheduler: self.scheduler,
            observe: Some(observe),
        }
    }
}

impl<B: Bus, S: CycleScheduler, O: FnMut(CycleTiming) + Send + 'static>
    ControllerBuilder<'_, B, S, O>
{
    /**
     * Validate the configuration and start one actor and one cyclic worker.
     *
     * # Errors
     *
     * Returns [`Error::Configuration`] for invalid ownership, coupling or
     * machine settings, and propagates bus, scheduling and startup failures.
     */
    pub fn build(self) -> Result<Controller, Error> {
        let Self {
            configuration,
            bus,
            motion,
            scheduler,
            observe,
            process_velocity,
        } = self;
        match observe {
            Some(observer) => Controller::initialize::<true>(
                configuration,
                bus,
                scheduler,
                observer,
                motion,
                process_velocity,
            ),
            None => Controller::initialize::<false>(
                configuration,
                bus,
                scheduler,
                |_| {},
                motion,
                process_velocity,
            ),
        }
    }
}
