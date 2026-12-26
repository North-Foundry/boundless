//! Startup-only motion selection and optional cyclic services.

use super::Controller;
use crate::{
    AxisOwnership, Bus, Configuration, CycleScheduler, CycleTiming, Error, PortableScheduler,
};
use boundless_runtime::{Runtime, SetupError};
use boundless_sdk::{AxisKinematicLimits, TraversalSequence};

/**
 * Fixed control strategy in the axis order of [`Configuration`].
 * The default plans on every machine axis. Partial and reactive assignments
 * require direct linear coordinates independent of the held axes.
 */
#[non_exhaustive]
pub enum MotionConfig<'a> {
    /// Execute an AUTO or MDI program on the selected independent linear axes.
    Planned {
        /// Use `None` for the whole machine or specify independent slots.
        axes: Option<AxisOwnership>,
    },
    /// Control velocity on one independently driven linear axis and hold the other references.
    Reactive {
        /// Zero-based machine index.
        axis: usize,
    },
    /// Execute a single prepared sequence. See [`Self::traversals`].
    Traversals {
        /// Ordered paths sharing the initial stationary reference.
        sequence: TraversalSequence,
        /// Physical drive limits in geometry axis order.
        limits: AxisKinematicLimits,
        /// Setup-only approval for direct motion on the union of commanded slots.
        compatible: Box<dyn FnOnce(AxisOwnership) -> bool + 'a>,
    },
    /// Stream a single-use mixed program.
    Operations {
        /// Ordered declarations consumed by the producer.
        operations: boundless_sdk::OperationStream,
        /// Approval on the producer before admission.
        compatible: Box<dyn FnMut(AxisOwnership) -> bool + Send>,
        /// Number of pending execution entries.
        capacity: usize,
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
     * Submit owned declarations to the streaming producer. Use [Self::stream]
     * to avoid storing all declarations. Adjacent planned chunks share lookahead.
     */
    pub fn operations(
        operations: Vec<boundless_sdk::MotionOperation>,
        compatible: impl FnMut(AxisOwnership) -> bool + Send + 'static,
    ) -> Self {
        let size = operations
            .iter()
            .filter_map(|op| match op {
                boundless_sdk::MotionOperation::Traversal { sequence, .. } => {
                    Some(sequence.items.len())
                }
                _ => None,
            })
            .max()
            .unwrap_or_default();
        Self::stream(
            boundless_sdk::OperationStream::new(operations.into_iter(), size),
            compatible,
        )
    }

    /**
     * Prepare the first entry at startup and validate successors on the
     * producer. A rejected successor faults at the corresponding handoff.
     * Supply a dialect whenever a planned chunk can occur.
     *
     * ```
     * use boundless_cnc::MotionConfig;
     * use boundless_sdk::{MotionOperation, OperationStream};
     *
     * let chunks = ["G90 G01 X1 F60", "G91 G01 X1"].into_iter()
     *     .map(|line| MotionOperation::Planned(line.into()));
     * // Independent Cartesian axes, no traversals.
     * let motion = MotionConfig::stream(OperationStream::new(chunks, 0), |_| true)
     *     .queue_capacity(1);
     * ```
     */
    pub fn stream(
        operations: boundless_sdk::OperationStream,
        compatible: impl FnMut(AxisOwnership) -> bool + Send + 'static,
    ) -> Self {
        Self::Operations {
            operations,
            compatible: Box::new(compatible),
            capacity: 4,
        }
    }

    /**
     * Configure 1 to 256 queued mixed entries. Other modes have no mixed queue.
     */
    #[must_use]
    pub fn queue_capacity(mut self, entries: usize) -> Self {
        if let Self::Operations { capacity, .. } = &mut self {
            *capacity = entries;
        }
        self
    }

    /**
     * Select a nonempty, single-use traversal sequence. The callback certifies
     * independent direct millimeter mapping for the complete commanded union
     * after bus initialization. Per-axis limits cannot exceed machine limits.
     * Each item starts at the measured origin and uses the same normalized
     * numerical process channel. Use [`Controller::start`] to activate it.
     *
     * ```
     * use boundless_cnc::{Axis, Configuration, Controller, Limits, MotionConfig, ProcessLayout, Channels};
     * use boundless_sim::VirtualBus;
     * use boundless_sdk::{AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath,
     *     TraversalConfig, TraversalItem, TraversalPath, TraversalSequence};
     * use std::time::Duration;
     *
     * let axes = AxisSpace::builder().linear("X").build().unwrap();
     * let origin = axes.position([0.]).unwrap();
     * let config = TraversalConfig {
     *     channel: 0, max_duration: Duration::from_secs(2),
     *     max_advance_velocity: 2., max_retract_velocity: 1.,
     *     return_velocity: 3., periodic: None,
     * };
     * let items = [1., -1.].into_iter().map(|x| TraversalItem {
     *     path: TraversalPath::Line(LinearPath::new(
     *         origin.clone(), axes.position([x]).unwrap()).unwrap()),
     *     config,
     * }).collect();
     * let limit = AxisKinematicLimit::new(Some(4.), Some(40.), Some(40.), Some(400.)).unwrap();
     * let bounds = AxisKinematicLimits::new(axes, [limit]).unwrap();
     * let motion = MotionConfig::traversals(TraversalSequence { items }, bounds,
     *     |slots| slots.indices().eq([0]));
     * let machine = Configuration {
     *     id: "demo".into(), axes: vec![Axis { id: "X".into(), initial: 0. }],
     *     limits: Limits { velocity: 4., acceleration: 40., jerk: 400.,
     *                      cycle: Duration::from_millis(1) },
     * };
     * let bus = VirtualBus::default().with_layout(ProcessLayout {
     *     inputs: Channels { numeric: 1, ..Default::default() }, ..Default::default()
     * }).with_device(|_, inputs| inputs.set_numeric(0, boundless_hal::Sample::Value(1.)));
     * let cnc = Controller::builder(machine, bus, motion).build().unwrap();
     * cnc.start().unwrap();
     * assert_eq!(cnc.traversal_status().unwrap().items.len(), 2);
     * cnc.try_shutdown().unwrap();
     * ```
     */
    pub fn traversals(
        sequence: TraversalSequence,
        limits: AxisKinematicLimits,
        compatible: impl FnOnce(AxisOwnership) -> bool + 'a,
    ) -> Self {
        Self::Traversals {
            sequence,
            limits,
            compatible: Box::new(compatible),
        }
    }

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

/** Startup-only channel selection and retained process reference. */
#[derive(Default)]
pub(super) struct ProcessConfig {
    pub mapping: Option<boundless_sdk::process::ProcessMapping>,
    pub velocity: Option<usize>,
    pub outputs: Option<crate::ProcessOutputs>,
}

/** Configure the worker before [`Self::build`] initializes the hardware. */
#[must_use]
pub struct ControllerBuilder<'a, B, S = PortableScheduler, O = fn(CycleTiming)> {
    configuration: Configuration,
    bus: B,
    motion: MotionConfig<'a>,
    scheduler: S,
    observe: Option<O>,
    process: ProcessConfig,
    dialect: Option<DialectFactory>,
}

/** Setup-only construction of the runtime for an ordered set of axes. */
pub(super) type DialectFactory = Box<dyn FnOnce(&[String]) -> Result<Runtime, SetupError>>;

impl Controller {
    /**
     * Select motion independently from the scheduler and timing observer.
     * Defaults to portable scheduling with timing observation disabled.
     *
     * ```
     * use boundless_cnc::{Axis, Configuration, Controller, Limits, MotionConfig};
     * use boundless_sim::VirtualBus;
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
            process: ProcessConfig::default(),
            dialect: None,
        }
    }
}

impl<'a, B, S, O> ControllerBuilder<'a, B, S, O> {
    /**
     * Select the runtime and instruction dialect for planned programs.
     * When planned motion is configured, the factory is called once at setup
     * with the planned axis names in
     * machine order. A runtime with a different axis list is rejected.
     * Required for planned and composite motion and mixed programs containing
     * planned operations. Reactive and traversal-only motion can omit it.
     * The factory is unused in modes that never compile G-code.
     */
    pub fn dialect(
        mut self,
        factory: impl FnOnce(&[String]) -> Result<Runtime, SetupError> + 'static,
    ) -> Self {
        self.dialect = Some(Box::new(factory));
        self
    }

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
        self.process.velocity = Some(channel);
        self
    }

    /**
     * Resolve the supplied owner registry and linked bindings before launch.
     * Mapped outputs override the corresponding initial image slots.
     */
    pub fn process_mapping(mut self, mapping: boundless_sdk::process::ProcessMapping) -> Self {
        self.process.mapping = Some(mapping);
        self
    }

    /**
     * Retain a typed output image across exchanges and lifecycle changes.
     * The default is an all-zero image matching the adapter layout.
     */
    pub fn process_outputs(mut self, outputs: crate::ProcessOutputs) -> Self {
        self.process.outputs = Some(outputs);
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
            process: self.process,
            dialect: self.dialect,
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
            process: self.process,
            dialect: self.dialect,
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
     * machine settings or a missing required dialect. The machine starts from
     * stationary, enabled drive feedback. Propagates dialect, bus,
     * scheduling and startup failures.
     */
    pub fn build(self) -> Result<Controller, Error> {
        let Self {
            configuration,
            bus,
            motion,
            scheduler,
            observe,
            process,
            dialect,
        } = self;
        match observe {
            Some(observer) => Controller::initialize::<true>(
                configuration,
                bus,
                scheduler,
                observer,
                motion,
                process,
                dialect,
            ),
            None => Controller::initialize::<false>(
                configuration,
                bus,
                scheduler,
                |_| {},
                motion,
                process,
                dialect,
            ),
        }
    }
}
