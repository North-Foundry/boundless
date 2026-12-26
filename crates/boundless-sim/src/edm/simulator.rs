use boundless_hal::{Bus, DriveFault, Input, Output, ProcessInputs, ProcessOutputs, Sample};
use std::sync::{
    Arc,
    atomic::{AtomicBool, AtomicI64, AtomicU8, AtomicU64, Ordering},
};

#[derive(Default)]
struct Signals {
    demand: AtomicU64,
    quality: AtomicU8,
    ready: AtomicBool,
    enabled: AtomicBool,
    vector: AtomicI64,
    execution: AtomicI64,
}

/// Cloneable external command and observation handle.
#[derive(Clone)]
pub struct EdmControl(Arc<Signals>);

impl EdmControl {
    /**
     * Set a fresh normalized demand. Reject nonfinite or out of range values.
     */
    pub fn set_demand(&self, demand: f64) -> Result<(), DriveFault> {
        if !demand.is_finite() || !(-1.0..=1.0).contains(&demand) {
            return Err(DriveFault::Configuration);
        }
        self.0.demand.store(demand.to_bits(), Ordering::Release);
        self.0.quality.store(0, Ordering::Release);
        Ok(())
    }

    /**
     * Set the process consent reported on the next exchange.
     */
    pub fn set_ready(&self, ready: bool) {
        self.0.ready.store(ready, Ordering::Release);
    }

    /**
     * Inject a missing, stale or invalid demand, or an arbitrary value.
     * Nonfinite values are classified as invalid by the HAL.
     */
    pub fn inject_demand(&self, sample: Sample<f64>) {
        let quality = match sample {
            Sample::Value(value) => {
                self.0.demand.store(value.to_bits(), Ordering::Release);
                0
            }
            Sample::Missing => 1,
            Sample::Stale => 2,
            Sample::Invalid => 3,
        };
        self.0.quality.store(quality, Ordering::Release);
    }

    /**
     * Return the last observed CNC enable request.
     */
    pub fn enabled(&self) -> bool {
        self.0.enabled.load(Ordering::Acquire)
    }

    /**
     * Return the last observed vector request, if configured (otherwise zero).
     */
    pub fn vector(&self) -> i64 {
        self.0.vector.load(Ordering::Acquire)
    }

    /**
     * Return the last observed execution code, if configured (otherwise zero).
     */
    pub fn execution(&self) -> i64 {
        self.0.execution.load(Ordering::Acquire)
    }

    /**
     * Read the current manual demand quality and value.
     */
    fn demand(&self) -> Sample<f64> {
        match self.0.quality.load(Ordering::Acquire) {
            1 => Sample::Missing,
            2 => Sample::Stale,
            3 => Sample::Invalid,
            _ => Sample::Value(f64::from_bits(self.0.demand.load(Ordering::Acquire))),
        }
    }
}

/// One logical interval of an automatic signal scenario.
#[derive(Clone, Copy, Debug)]
pub struct EdmScenarioStep {
    pub cycles: u64,
    pub demand: Sample<f64>,
    pub ready: bool,
}

/// Configure the simulator's typed channels and initial signals.
#[derive(Default)]
pub struct EdmSimulatorBuilder {
    demand: Option<Input<f64>>,
    ready: Option<Input<bool>>,
    enabled: Option<Output<bool>>,
    vector: Option<Output<i64>>,
    execution: Option<Output<i64>>,
    initial_demand: f64,
    initial_ready: bool,
    scenario: Vec<EdmScenarioStep>,
}

impl EdmSimulatorBuilder {
    /**
     * Set the CNC input carrying demand.
     */
    pub fn demand_output(mut self, channel: Input<f64>) -> Self {
        self.demand = Some(channel);
        self
    }

    /**
     * Set the CNC input carrying consent.
     */
    pub fn ready_output(mut self, channel: Input<bool>) -> Self {
        self.ready = Some(channel);
        self
    }

    /**
     * Observe the CNC enable request.
     */
    pub fn enabled_input(mut self, channel: Output<bool>) -> Self {
        self.enabled = Some(channel);
        self
    }

    /**
     * Observe the optional CNC vector request.
     */
    pub fn vector_input(mut self, channel: Output<i64>) -> Self {
        self.vector = Some(channel);
        self
    }

    /**
     * Observe the optional CNC execution code.
     */
    pub fn execution_input(mut self, channel: Output<i64>) -> Self {
        self.execution = Some(channel);
        self
    }

    /**
     * Configure initial manual demand and consent.
     */
    pub fn initial(mut self, demand: f64, ready: bool) -> Self {
        self.initial_demand = demand;
        self.initial_ready = ready;
        self
    }

    /**
     * Run intervals in order, then hold the last interval indefinitely.
     */
    pub fn scenario(mut self, steps: Vec<EdmScenarioStep>) -> Self {
        self.scenario = steps;
        self
    }

    /**
     * Validate the configuration and prepare the device.
     */
    pub fn build(self) -> Result<EdmSimulator, DriveFault> {
        let demand = self.demand.ok_or(DriveFault::Configuration)?;
        let ready = self.ready.ok_or(DriveFault::Configuration)?;
        if !self.initial_demand.is_finite()
            || !(-1.0..=1.0).contains(&self.initial_demand)
            || self.scenario.iter().any(|step| {
                step.cycles == 0
                    || matches!(step.demand, Sample::Value(v)
                    if !v.is_finite() || !(-1.0..=1.0).contains(&v))
            })
        {
            return Err(DriveFault::Configuration);
        }
        let control = EdmControl(Arc::new(Signals::default()));
        control.set_demand(self.initial_demand)?;
        control.set_ready(self.initial_ready);
        Ok(EdmSimulator {
            demand,
            ready,
            enabled: self.enabled,
            vector: self.vector,
            execution: self.execution,
            control,
            scenario: self.scenario,
            step: 0,
            elapsed: 0,
        })
    }
}

/// A virtual device producing normalized demand and consent.
pub struct EdmSimulator {
    demand: Input<f64>,
    ready: Input<bool>,
    enabled: Option<Output<bool>>,
    vector: Option<Output<i64>>,
    execution: Option<Output<i64>>,
    control: EdmControl,
    scenario: Vec<EdmScenarioStep>,
    step: usize,
    elapsed: u64,
}

impl EdmSimulator {
    /**
     * Create a device configuration.
     */
    pub fn builder() -> EdmSimulatorBuilder {
        EdmSimulatorBuilder::default()
    }

    /**
     * Obtain a control handle before moving the device to the bus.
     */
    pub fn control(&self) -> EdmControl {
        self.control.clone()
    }

    /**
     * Bind to the actual virtual adapter, checking typed channel identities
     * before installing the ordinary process callback.
     */
    pub fn attach(mut self, bus: crate::VirtualBus) -> Result<crate::VirtualBus, DriveFault> {
        let layout = bus.channel_layout().ok_or(DriveFault::Configuration)?;
        if !layout.contains_input(self.demand)
            || !layout.contains_input(self.ready)
            || self.enabled.is_some_and(|c| !layout.contains_output(c))
            || self.vector.is_some_and(|c| !layout.contains_output(c))
            || self.execution.is_some_and(|c| !layout.contains_output(c))
        {
            return Err(DriveFault::Configuration);
        }
        Ok(bus.with_device(move |outputs, inputs| self.exchange(outputs, inputs)))
    }

    /**
     * Observe outputs and produce one fresh sample or the requested quality.
     */
    fn exchange(
        &mut self,
        outputs: &ProcessOutputs,
        inputs: &mut ProcessInputs,
    ) -> Result<(), DriveFault> {
        if let Some(channel) = self.enabled {
            self.control
                .0
                .enabled
                .store(channel.get(outputs)?, Ordering::Release);
        }
        if let Some(channel) = self.vector {
            self.control
                .0
                .vector
                .store(channel.get(outputs)?, Ordering::Release);
        }
        if let Some(channel) = self.execution {
            self.control
                .0
                .execution
                .store(channel.get(outputs)?, Ordering::Release);
        }
        let (demand, ready) = if let Some(step) = self.scenario.get(self.step) {
            let result = (step.demand, step.ready);
            self.elapsed = self.elapsed.saturating_add(1);
            if self.elapsed >= step.cycles && self.step + 1 < self.scenario.len() {
                self.step += 1;
                self.elapsed = 0;
            }
            result
        } else {
            (
                self.control.demand(),
                self.control.0.ready.load(Ordering::Acquire),
            )
        };
        self.demand.set(inputs, demand)?;
        self.ready.set(inputs, Sample::Value(ready))
    }
}
