//! Public CNC integration of standard radial geometry.

use boundless_cnc::{
    Axis, Bus, Configuration, Controller, CycleScheduler, Limits, MotionConfig, SchedulingError,
    SchedulingStatus,
};
use boundless_sdk::hal::{
    Channels, DriveFault, Feedback, ProcessInputs, ProcessLayout, ProcessOutputs, Sample, Setpoint,
};
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, TraversalConfig, TraversalItem,
    TraversalPath, TraversalSequence,
};
use boundless_sim::VirtualBus;
use boundless_standard::edm::{RadialDirection, RadialVectorConfig, generate_radial_vectors};
use std::{
    sync::{
        Arc,
        atomic::{AtomicU8, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

/// Advance logical cycles independently of elapsed wall time.
struct Scheduler;

impl CycleScheduler for Scheduler {
    /**
     * Use inherited scheduling for the simulation.
     */
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "test",
            fallback: None,
        })
    }

    /**
     * Pace exchanges without changing the configured logical period.
     */
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        thread::sleep(Duration::from_micros(50));
        Ok(())
    }
}

/// Supply deterministic process demand based on exchanged references.
/// The first attempt advances slowly until timeout. On the retry, request
/// backward travel and then forward travel again.
struct ControlledBus {
    bus: VirtualBus,
    stage: u8,
    observations: Arc<AtomicU8>,
}

impl Bus for ControlledBus {
    /**
     * Initialize the virtual drives at the common origin.
     */
    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.bus.initialize(axes, cycle, feedback)
    }

    /**
     * Advertise the demand channel used by the traversal controller.
     */
    fn layout(&self) -> ProcessLayout {
        self.bus.layout()
    }

    /**
     * Supply slow forward, reverse and recovery requests at observed positions.
     */
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut ProcessInputs,
    ) -> Result<(), DriveFault> {
        self.bus.exchange(commands, outputs, feedback, inputs)?;
        let x = commands[0];
        match self.stage {
            0 if x.velocity < -0.0001 => {
                self.observations.fetch_or(1, Ordering::Relaxed);
                self.stage = 1;
            }
            1 if x.position > 0.04 && x.velocity > 0. => {
                self.stage = 2;
            }
            2 if x.velocity < -0.0001 && x.position < 0.02 => {
                self.observations.fetch_or(2, Ordering::Relaxed);
                self.stage = 3;
            }
            _ => {}
        }
        inputs.set_numeric(
            0,
            Sample::Value(match self.stage {
                0 => 0.01,
                2 => -1.,
                _ => 1.,
            }),
        )
    }

    /**
     * Release the simulated drives.
     */
    fn shutdown(&mut self) {
        self.bus.shutdown();
    }
}

/**
 * Run the unmodified radial vectors through the public controller API.
 */
#[test]
fn radial_vectors_timeout_reverse_and_complete_at_origin() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let origin = axes.position([0., 0.]).unwrap();
    let lines = generate_radial_vectors(&RadialVectorConfig {
        origin,
        plane: [0, 1],
        axial_axis: None,
        axial_offset: 0.,
        radius: 0.12,
        count: 2,
        phase: std::f64::consts::FRAC_PI_4,
        direction: RadialDirection::Counterclockwise,
    })
    .unwrap();
    let config = TraversalConfig {
        periodic: None,
        channel: 0,
        max_duration: Duration::from_secs(2),
        max_advance_velocity: 1.,
        max_retract_velocity: 1.,
        return_velocity: 2.,
    };
    let sequence = TraversalSequence {
        items: lines
            .into_iter()
            .map(|line| TraversalItem {
                path: TraversalPath::Line(line),
                config,
            })
            .collect(),
    };
    let limit = AxisKinematicLimit::new(Some(4.), Some(40.), Some(40.), Some(400.)).unwrap();
    let limits = AxisKinematicLimits::new(axes, [limit; 2]).unwrap();
    let machine = Configuration {
        id: "radial".into(),
        axes: ["X", "Y"]
            .map(|id| Axis {
                id: id.into(),
                initial: 0.,
            })
            .to_vec(),
        limits: Limits {
            velocity: 10.,
            acceleration: 100.,
            jerk: 1000.,
            cycle: Duration::from_millis(1),
        },
    };
    let observations = Arc::new(AtomicU8::new(0));
    let bus = ControlledBus {
        bus: VirtualBus::default().with_layout(ProcessLayout {
            inputs: Channels {
                numeric: 1,
                ..Default::default()
            },
            ..Default::default()
        }),
        stage: 0,
        observations: Arc::clone(&observations),
    };
    let cnc = Controller::builder(
        machine,
        bus,
        MotionConfig::traversals(sequence, limits, |ownership| ownership.indices().eq([0, 1])),
    )
    .scheduler(Scheduler)
    .build()
    .unwrap();
    cnc.play().unwrap();
    let deadline = Instant::now() + Duration::from_secs(20);
    let status = loop {
        if let Some(status) = cnc.traversal_status()
            && status.completed == 2
            && cnc.registry().read("/cnc/execution").unwrap() == "completed"
        {
            break status;
        }
        assert!(
            Instant::now() < deadline,
            "traversal did not finish: {:?}, execution: {:?}",
            cnc.traversal_status(),
            cnc.registry().read("/cnc/execution")
        );
        thread::sleep(Duration::from_millis(2));
    };
    assert_eq!(observations.load(Ordering::Relaxed), 3);
    assert_eq!(status.active, None);
    assert!(status.items.iter().all(|item| item.completed));
    assert_eq!(status.items[0].attempts, 2);
    assert_eq!(status.items[1].attempts, 1);
    for axis in ["X", "Y"] {
        let actual = cnc
            .registry()
            .read(&format!("/motion/axes/{axis}/actual"))
            .unwrap()
            .as_f64()
            .unwrap();
        assert!(
            actual.abs() < 1e-8,
            "{axis} did not return to origin: {actual}"
        );
    }
    cnc.try_shutdown().unwrap();
}
