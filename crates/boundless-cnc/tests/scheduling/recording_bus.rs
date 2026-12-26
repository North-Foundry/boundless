//! Record exchanges and shutdowns on the same virtual bus across scheduling tests.

use boundless_cnc::{
    Axis, Bus, Configuration, DriveFault, Feedback, Limits, SchedulingError, Setpoint,
};
use boundless_sim::VirtualBus;
use std::{
    sync::{
        Arc,
        atomic::{AtomicU64, AtomicUsize, Ordering},
    },
    time::Duration,
};

pub(super) const PERIOD: Duration = Duration::from_millis(1);
pub(super) const WAIT_FAILED: SchedulingError = SchedulingError::Backend("wait failed");

#[derive(Default)]
pub(super) struct Calls {
    pub(super) exchanges: AtomicUsize,
    pub(super) shutdowns: AtomicUsize,
    pub(super) actual_x: AtomicU64,
}

pub(super) struct TrackingBus {
    inner: VirtualBus,
    calls: Arc<Calls>,
}

impl Bus for TrackingBus {
    /**
     * Initialize stationary drives through the standard virtual bus.
     */
    fn initialize(
        &mut self,
        axes: &[Axis],
        period: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.inner.initialize(axes, period, feedback)
    }

    /**
     * Observe when the controller starts sending exchanges to the bus.
     */
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &boundless_sdk::hal::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut boundless_sdk::hal::ProcessInputs,
    ) -> Result<(), DriveFault> {
        self.calls.exchanges.fetch_add(1, Ordering::Relaxed);
        self.inner.exchange(commands, outputs, feedback, inputs)?;
        self.calls
            .actual_x
            .store(feedback[0].position.to_bits(), Ordering::Relaxed);
        Ok(())
    }

    /**
     * Verify the bus owner always releases the drive outputs.
     */
    fn shutdown(&mut self) {
        self.inner.shutdown();
        self.calls.shutdowns.fetch_add(1, Ordering::Relaxed);
    }
}

/**
 * Use the same bus and machine settings to exercise alternative schedulers.
 */
pub(super) fn fixture() -> (Configuration, TrackingBus, Arc<Calls>) {
    let calls = Arc::new(Calls::default());
    let configuration = Configuration {
        id: "scheduling-test".into(),
        axes: vec![Axis {
            id: "X".into(),
            initial: 0.,
        }],
        limits: Limits {
            velocity: 50.,
            acceleration: 400.,
            jerk: 8000.,
            cycle: PERIOD,
        },
    };
    (
        configuration,
        TrackingBus {
            inner: VirtualBus::default(),
            calls: calls.clone(),
        },
        calls,
    )
}
