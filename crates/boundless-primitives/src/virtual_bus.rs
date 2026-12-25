use boundless_sdk::hal::{Axis, Bus, DriveFault, DriveState, Feedback, ProcessInputs, Setpoint};
use std::time::Duration;

/// Ideal drives with deterministic, optional fault injection.
#[derive(Default)]
pub struct VirtualBus {
    axes: Vec<Axis>,
    drives: Vec<Feedback>,
    cycles: u64,
    fault: Option<(u64, usize)>,
    inputs: Option<fn(u64) -> ProcessInputs>,
}

impl VirtualBus {
    /// Supply process inputs after each successful exchange with inputs.
    /// The function receives the caller's exchange identifier and may return
    /// a different tag to simulate stale data. It runs on the bus owner and
    /// must be bounded, allocation-free and nonblocking.
    pub fn with_process_inputs(mut self, inputs: fn(u64) -> ProcessInputs) -> Self {
        self.inputs = Some(inputs);
        self
    }

    /**
     * Fail the given zero-based axis index on the specified one-based exchange
     * and thereafter. Initialization rejects cycle zero and out-of-range axes.
     */
    pub fn with_fault(cycle: u64, index: usize) -> Self {
        Self {
            fault: Some((cycle, index)),
            ..Self::default()
        }
    }

    /**
     * Inspect the configured drive order.
     */
    pub fn axes(&self) -> &[Axis] {
        &self.axes
    }
}

impl Bus for VirtualBus {
    /**
     * Establish stationary drives at the configured reference positions.
     */
    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        if cycle.is_zero()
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
     * Validate the entire batch before applying ideal position and velocity
     * tracking. After shutdown, report disabled stationary drives at their last
     * positions without accepting motion or triggering configured faults.
     */
    fn cycle(
        &mut self,
        commands: &[Setpoint],
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        if self.axes.is_empty()
            || commands.len() != self.axes.len()
            || feedback.len() != commands.len()
            || commands
                .iter()
                .any(|command| !command.position.is_finite() || !command.velocity.is_finite())
        {
            return Err(DriveFault::Batch);
        }
        if self
            .drives
            .iter()
            .all(|drive| drive.state == DriveState::Disabled)
        {
            feedback.copy_from_slice(&self.drives);
            return Ok(());
        }
        self.cycles = self.cycles.saturating_add(1);
        if let Some((cycle, index)) = self.fault
            && self.cycles >= cycle
        {
            self.drives[index].state = DriveState::Faulted;
            feedback.copy_from_slice(&self.drives);
            return Err(DriveFault::Axis(index));
        }
        for (drive, command) in self.drives.iter_mut().zip(commands) {
            drive.position = command.position;
            drive.velocity = command.velocity;
        }
        feedback.copy_from_slice(&self.drives);
        Ok(())
    }

    /// Exchange the batch first, then sample the configured input function.
    fn cycle_with_inputs(
        &mut self,
        commands: &[Setpoint],
        feedback: &mut [Feedback],
        exchange: u64,
    ) -> Result<ProcessInputs, DriveFault> {
        self.cycle(commands, feedback)?;
        Ok(match self.inputs {
            Some(inputs) => inputs(exchange),
            None => ProcessInputs::new(exchange),
        })
    }

    /**
     * Disable all virtual drives and zero their velocities, preserving their
     * last positions and fault-injection configuration. Repeated calls and
     * calls before initialization are harmless and require no exchange.
     */
    fn shutdown(&mut self) {
        for drive in &mut self.drives {
            drive.state = DriveState::Disabled;
            drive.velocity = 0.;
        }
    }
}
