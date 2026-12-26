use crate::{ChannelLayout, ProcessInputs, ProcessLayout, ProcessOutputs};
use std::time::Duration;
use thiserror::Error;

/// Configuration for one axis in a cyclic drive bus.
#[derive(Clone, Debug)]
pub struct Axis {
    /// Axis identifier used by the controller.
    pub id: String,
    /// Configured initial position in the axis's engineering units.
    /// The controller starts from the position reported by initialization.
    pub initial: f64,
}

/// Positions in engineering units and velocities in units per second.
#[derive(Default, Debug, Clone, Copy, PartialEq)]
pub struct Setpoint {
    pub position: f64,
    pub velocity: f64,
}

#[derive(Default, Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriveState {
    /// Drive outputs are disabled.
    #[default]
    Disabled,
    /// Drive outputs are enabled.
    Enabled,
    /// The drive reports a fault.
    Faulted,
}

/// Measured position, velocity, and drive state for one axis.
#[derive(Default, Debug, Clone, Copy, PartialEq)]
pub struct Feedback {
    /// Position in the axis's engineering units.
    pub position: f64,
    /// Velocity in the axis's engineering units per second.
    pub velocity: f64,
    pub state: DriveState,
}

#[derive(Debug, Clone, Copy, Error, PartialEq, Eq)]
pub enum DriveFault {
    /// The requested axis configuration or cycle period is invalid.
    #[error("invalid bus configuration")]
    Configuration,
    /// The exchange batch is invalid, for example because a slice has the wrong length.
    #[error("invalid cyclic batch")]
    Batch,
    /// A drive fault at the zero-based index in the configured axis slice.
    #[error("axis fault at index {0}")]
    Axis(usize),
}

/// Hardware adapters own their resources and receive preallocated slices.
///
/// The axis order supplied to [`Bus::initialize`] remains fixed until the next
/// successful initialization. Commands, feedback and [`DriveFault::Axis`]
/// indices all use that order. The caller supplies one slot per axis in
/// each command and feedback slice.
///
/// # Example
///
/// Run one exchange through a caller-supplied adapter and disable its outputs
/// after either success or failure.
///
/// ```no_run
/// use std::time::Duration;
///
/// use boundless_hal::{Axis, Bus, DriveFault, Feedback, Setpoint};
///
/// fn exchange_once(bus: &mut dyn Bus) -> Result<Feedback, DriveFault> {
///     let axes = [Axis { id: "X".into(), initial: 0.0 }];
///     let mut feedback = [Feedback::default()];
///     let result = bus
///         .initialize(&axes, Duration::from_millis(1), &mut feedback)
///         .and_then(|()| {
///             let command = Setpoint { position: feedback[0].position, velocity: 0.0 };
///             let layout = bus.layout();
///             let mut inputs = boundless_hal::ProcessInputs::new(layout.inputs)?;
///             let outputs = boundless_hal::ProcessOutputs::new(layout.outputs)?;
///             inputs.begin(1);
///             bus.exchange(&[command], &outputs, &mut feedback, &mut inputs)
///         });
///     bus.shutdown();
///     result.map(|()| feedback[0])
/// }
/// ```
pub trait Bus: Send + 'static {
    /**
     * Configure drives for the requested period. On success, fill every
     * feedback slot with the measured finite position, zero velocity and
     * enabled state of the corresponding axis.
     * If setup fails, the owner can still call shutdown.
     */
    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault>;

    /**
     * Exchange one complete batch without allocating or blocking on other tasks.
     * On success, fill every feedback slot in the configured axis order.
     * An error may leave the feedback unchanged or provide diagnostic values.
     * Callers may rely on a complete current sample only after success.
     * The owner must call shutdown before relinquishing the bus, including
     * after an exchange failure.
     */
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut ProcessInputs,
    ) -> Result<(), DriveFault>;

    /**
     * Describe both directions before initialization. The adapter must keep
     * these dimensions fixed and reject mismatched batches. The owner calls
     * ProcessInputs::begin before each exchange. Adapters mark cached values
     * stale and never change the exchange tag or replace the supplied buffers.
     */
    fn layout(&self) -> ProcessLayout {
        ProcessLayout::default()
    }

    /**
     * Return the optional symbolic layout used to validate bindings at setup.
     * Its dimensions must match the raw layout for the connection.
     */
    fn channel_layout(&self) -> Option<&ChannelLayout> {
        None
    }

    /**
     * Disable every output before returning, including after initialization or
     * cyclic failures. This operation is infallible, idempotent, and safe before
     * initialization; it must not depend on a subsequent cyclic exchange.
     * Later exchanges must not re-enable outputs without successful explicit
     * initialization. Disabling outputs does not perform controlled braking or
     * establish that the hardware is stationary.
     */
    fn shutdown(&mut self);
}
