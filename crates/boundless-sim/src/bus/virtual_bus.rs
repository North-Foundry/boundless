use boundless_hal::{
    Axis, Bus, ChannelLayout, DriveFault, DriveState, Feedback, ProcessInputs, ProcessLayout,
    ProcessOutputs, Setpoint,
};
use std::time::Duration;

type Device = dyn FnMut(&ProcessOutputs, &mut ProcessInputs) -> Result<(), DriveFault> + Send;
type Observer = dyn FnMut(u64, &[Setpoint], &[Feedback]) + Send;

/// Ideal drives and a fixed sequence of stateful process devices.
///
/// Device and observer callbacks run on the bus owner. They must be bounded,
/// nonblocking and allocation free when used by a cyclic controller.
#[derive(Default)]
pub struct VirtualBus {
    axes: Vec<Axis>,
    drives: Vec<Feedback>,
    cycles: u64,
    fault: Option<(u64, usize)>,
    layout: ProcessLayout,
    channels: Option<ChannelLayout>,
    device_layout: Option<boundless_hal::LayoutId>,
    devices: Vec<Box<Device>>,
    writers: Option<boundless_hal::InputWriters>,
    observer: Option<Box<Observer>>,
}

impl VirtualBus {
    /// Configure the process image dimensions before initialization.
    pub fn with_layout(mut self, layout: ProcessLayout) -> Self {
        self.layout = layout;
        self.channels = None;
        self
    }

    /**
     * Configure symbolic channels and their corresponding process image dimensions.
     */
    pub fn with_channels(mut self, layout: ChannelLayout) -> Self {
        self.layout = layout.layout();
        self.channels = Some(layout);
        self
    }

    /**
     * Append a device. Devices run in registration order. Assign distinct
     * input channels to writers. All devices see the same output image.
     */
    pub fn with_device(
        mut self,
        device: impl FnMut(&ProcessOutputs, &mut ProcessInputs) -> Result<(), DriveFault>
        + Send
        + 'static,
    ) -> Self {
        if self.device_layout.is_none() {
            self.device_layout = self.channels.as_ref().map(ChannelLayout::id);
        }
        self.devices.push(Box::new(device));
        self
    }

    /// Observe commanded and actual positions after each successful exchange.
    pub fn with_observer(
        mut self,
        observer: impl FnMut(u64, &[Setpoint], &[Feedback]) + Send + 'static,
    ) -> Self {
        self.observer = Some(Box::new(observer));
        self
    }

    /// Inject an axis fault on the specified one-based exchange and thereafter.
    pub fn with_fault(cycle: u64, index: usize) -> Self {
        Self {
            fault: Some((cycle, index)),
            ..Self::default()
        }
    }

    /// Inspect the configured drive order.
    pub fn axes(&self) -> &[Axis] {
        &self.axes
    }
}

impl Bus for VirtualBus {
    /**
     * Describe the configured typed channel counts.
     */
    fn layout(&self) -> ProcessLayout {
        self.layout
    }

    /**
     * Return the symbolic layout when one was configured.
     */
    fn channel_layout(&self) -> Option<&ChannelLayout> {
        self.channels.as_ref()
    }

    /**
     * Establish initial stationary feedback in machine order.
     */
    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.layout.validate()?;
        if self
            .device_layout
            .is_some_and(|id| self.channels.as_ref().map(ChannelLayout::id) != Some(id))
            || cycle.is_zero()
            || axes.is_empty()
            || axes.len() != feedback.len()
            || axes.iter().enumerate().any(|(index, axis)| {
                axis.id.is_empty()
                    || !axis.initial.is_finite()
                    || axes[..index].iter().any(|other| other.id == axis.id)
            })
            || self
                .fault
                .is_some_and(|(cycle, index)| cycle == 0 || index >= axes.len())
        {
            return Err(DriveFault::Configuration);
        }
        self.writers = (self.devices.len() > 1)
            .then(|| boundless_hal::InputWriters::new(self.layout.inputs))
            .transpose()?;
        self.axes = axes.to_vec();
        self.cycles = 0;
        self.drives = axes
            .iter()
            .map(|axis| Feedback {
                position: axis.initial,
                velocity: 0.,
                state: DriveState::Enabled,
            })
            .collect();
        feedback.copy_from_slice(&self.drives);
        Ok(())
    }

    /**
     * Process one batch through the simulated hardware.
     */
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut ProcessInputs,
    ) -> Result<(), DriveFault> {
        if self.axes.is_empty()
            || commands.len() != self.axes.len()
            || feedback.len() != commands.len()
            || outputs.channels() != self.layout.outputs
            || inputs.channels() != self.layout.inputs
            || commands
                .iter()
                .any(|command| !command.position.is_finite() || !command.velocity.is_finite())
        {
            return Err(DriveFault::Batch);
        }
        for index in 0..self.layout.outputs.numeric {
            if !outputs.numeric(index)?.is_finite() {
                return Err(DriveFault::Batch);
            }
        }
        if self
            .drives
            .iter()
            .all(|drive| drive.state == DriveState::Disabled)
        {
            feedback.copy_from_slice(&self.drives);
        } else {
            self.cycles = self.cycles.saturating_add(1);
            if let Some((cycle, index)) = self.fault
                && self.cycles >= cycle
            {
                self.drives[index].state = DriveState::Faulted;
                feedback.copy_from_slice(&self.drives);
                return Err(DriveFault::Axis(index));
            }
            for (id, device) in self.devices.iter_mut().enumerate() {
                let exchange = inputs.exchange();
                if let Some(writers) = &mut self.writers {
                    writers.write(id, inputs, |image| device(outputs, image))?;
                } else {
                    device(outputs, inputs)?;
                }
                if inputs.channels() != self.layout.inputs || inputs.exchange() != exchange {
                    return Err(DriveFault::Batch);
                }
            }
            for (drive, command) in self.drives.iter_mut().zip(commands) {
                drive.position = command.position;
                drive.velocity = command.velocity;
            }
            feedback.copy_from_slice(&self.drives);
        }
        if let Some(observer) = &mut self.observer {
            observer(inputs.exchange(), commands, feedback);
        }
        Ok(())
    }

    /**
     * Disable the virtual drives without an additional exchange.
     */
    fn shutdown(&mut self) {
        for drive in &mut self.drives {
            drive.state = DriveState::Disabled;
            drive.velocity = 0.;
        }
    }
}
