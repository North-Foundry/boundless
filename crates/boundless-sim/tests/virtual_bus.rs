use boundless_sdk::hal::{
    Axis, Bus, DriveFault, DriveState, Feedback, ProcessInputs, ProcessOutputs, Setpoint,
};
use boundless_sim::VirtualBus;
use std::time::Duration;

// Test fixture for buses with an empty process layout.
trait Step {
    /**
     * Exercise an axis-only exchange with empty process images.
     */
    fn step(&mut self, commands: &[Setpoint], feedback: &mut [Feedback]) -> Result<(), DriveFault>;
}
impl Step for VirtualBus {
    /**
     * Exercise an axis-only exchange with empty process images.
     */
    fn step(&mut self, commands: &[Setpoint], feedback: &mut [Feedback]) -> Result<(), DriveFault> {
        self.exchange(
            commands,
            &ProcessOutputs::default(),
            feedback,
            &mut ProcessInputs::default(),
        )
    }
}

/**
 * Verify configured positions, ideal tracking, atomic rejection and fault injection.
 */
#[test]
fn cyclic_exchange() {
    let mut bus = VirtualBus::with_fault(2, 1);
    let mut feedback = [Feedback::default(); 2];
    let axes = ["X", "SLIDE"].map(|id| Axis {
        id: id.into(),
        initial: 2.,
    });
    assert_eq!(
        bus.initialize(&axes, Duration::ZERO, &mut feedback),
        Err(DriveFault::Configuration)
    );
    bus.initialize(&axes, Duration::from_millis(1), &mut feedback)
        .unwrap();
    assert_eq!(bus.axes()[1].id, "SLIDE");
    assert_eq!(feedback[0].position, 2.);
    let command = Setpoint {
        position: 2.01,
        velocity: 10.,
    };
    let invalid = Setpoint {
        position: f64::NAN,
        ..command
    };
    assert_eq!(
        bus.step(&[command, invalid], &mut feedback),
        Err(DriveFault::Batch)
    );
    assert_eq!(feedback[0].position, 2.);
    bus.step(&[command; 2], &mut feedback).unwrap();
    assert_eq!(feedback[1].position, command.position);
    assert_eq!(feedback[0].velocity, command.velocity);
    assert_eq!(
        bus.step(&[command; 2], &mut feedback),
        Err(DriveFault::Axis(1))
    );
    assert_eq!(feedback[1].state, DriveState::Faulted);
}

/**
 * Reject cycle zero during initialization and inject cycle one on the first
 * exchange.
 */
#[test]
fn fault_injection_cycle_is_one_based() {
    let axes = [Axis {
        id: "X".into(),
        initial: 2.,
    }];
    let period = Duration::from_millis(1);
    let mut feedback = [Feedback::default()];
    let mut invalid_bus = VirtualBus::with_fault(0, 0);
    assert_eq!(
        invalid_bus.initialize(&axes, period, &mut feedback),
        Err(DriveFault::Configuration)
    );
    assert_eq!(feedback, [Feedback::default()]);

    let mut bus = VirtualBus::with_fault(1, 0);
    bus.initialize(&axes, period, &mut feedback).unwrap();
    assert_eq!(
        bus.step(&[Setpoint::default()], &mut feedback),
        Err(DriveFault::Axis(0))
    );
    assert_eq!(feedback[0].state, DriveState::Faulted);
    bus.shutdown();
}

/**
 * Keep distinct commands aligned with the configured axis order and reject
 * either kind of partial batch without updating feedback or advancing the bus.
 */
#[test]
fn exchange_preserves_axis_order_and_rejects_mismatched_slices() {
    let mut bus = VirtualBus::with_fault(2, 1);
    let axes = [
        Axis {
            id: "Z".into(),
            initial: 3.,
        },
        Axis {
            id: "X".into(),
            initial: 8.,
        },
    ];
    let mut feedback = [Feedback::default(); 2];
    bus.initialize(&axes, Duration::from_millis(1), &mut feedback)
        .unwrap();
    assert_eq!(feedback.map(|drive| drive.position), [3., 8.]);
    let initial_feedback = feedback;
    let commands = [
        Setpoint {
            position: 4.,
            velocity: 10.,
        },
        Setpoint {
            position: 6.,
            velocity: -20.,
        },
    ];

    assert_eq!(
        bus.step(&commands[..1], &mut feedback),
        Err(DriveFault::Batch)
    );
    assert_eq!(feedback, initial_feedback);
    assert_eq!(
        bus.step(&commands, &mut feedback[..1]),
        Err(DriveFault::Batch)
    );
    assert_eq!(feedback, initial_feedback);

    bus.step(&commands, &mut feedback).unwrap();
    assert_eq!(
        feedback,
        commands.map(|command| Feedback {
            position: command.position,
            velocity: command.velocity,
            state: DriveState::Enabled,
        })
    );
    bus.shutdown();
}

/**
 * Shutdown disables every moving drive, preserves its position, and prevents
 * later exchanges from applying motion. It remains safe when repeated.
 */
#[test]
fn shutdown_disables_all_drives_and_prevents_further_motion() {
    let mut bus = VirtualBus::default();
    let axes = ["X", "SLIDE"].map(|id| Axis {
        id: id.into(),
        initial: 2.,
    });
    let mut feedback = [Feedback::default(); 2];
    bus.initialize(&axes, Duration::from_millis(1), &mut feedback)
        .unwrap();
    let commands = [
        Setpoint {
            position: 2.01,
            velocity: 10.,
        },
        Setpoint {
            position: 1.98,
            velocity: -20.,
        },
    ];
    bus.step(&commands, &mut feedback).unwrap();
    let interface: &mut dyn Bus = &mut bus;
    interface.shutdown();
    let attempted_motion = [Setpoint {
        position: 100.,
        velocity: 50.,
    }; 2];
    for _ in 0..2 {
        bus.step(&attempted_motion, &mut feedback).unwrap();
        for (drive, previous) in feedback.iter().zip(commands) {
            assert_eq!(drive.state, DriveState::Disabled);
            assert_eq!(drive.position, previous.position);
            assert_eq!(drive.velocity, 0.);
        }
        bus.shutdown();
    }
}

/**
 * A latched injected fault cannot prevent shutdown or cause a later cyclic
 * exchange to restore either faulted or enabled outputs.
 */
#[test]
fn shutdown_after_fault_disables_faulted_and_healthy_drives() {
    let mut bus = VirtualBus::with_fault(2, 1);
    let axes = ["X", "Y"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let mut feedback = [Feedback::default(); 2];
    bus.initialize(&axes, Duration::from_millis(1), &mut feedback)
        .unwrap();
    let command = Setpoint {
        position: 0.01,
        velocity: 10.,
    };
    bus.step(&[command; 2], &mut feedback).unwrap();
    assert_eq!(
        bus.step(&[command; 2], &mut feedback),
        Err(DriveFault::Axis(1))
    );
    assert_eq!(feedback[0].state, DriveState::Enabled);
    assert_eq!(feedback[1].state, DriveState::Faulted);
    assert_eq!(feedback[0].velocity, 10.);
    bus.shutdown();
    bus.shutdown();
    bus.step(&[command; 2], &mut feedback).unwrap();
    assert_eq!(
        feedback,
        [Feedback {
            position: command.position,
            velocity: 0.,
            state: DriveState::Disabled,
        }; 2]
    );
}

/**
 * Shutdown is valid before initialization and after setup or batch failures.
 */
#[test]
fn shutdown_is_safe_before_initialization_and_after_rejected_operations() {
    let mut bus = VirtualBus::default();
    let axes = [Axis {
        id: "X".into(),
        initial: 3.,
    }];
    let mut feedback = [Feedback::default(); 1];
    bus.shutdown();
    assert_eq!(
        bus.initialize(&axes, Duration::ZERO, &mut feedback),
        Err(DriveFault::Configuration)
    );
    bus.shutdown();
    assert_eq!(
        bus.step(&[Setpoint::default()], &mut feedback),
        Err(DriveFault::Batch)
    );
    bus.initialize(&axes, Duration::from_millis(1), &mut feedback)
        .unwrap();
    assert_eq!(
        bus.step(
            &[Setpoint {
                position: f64::NAN,
                velocity: 1.,
            }],
            &mut feedback,
        ),
        Err(DriveFault::Batch)
    );
    bus.shutdown();
    bus.step(&[Setpoint::default()], &mut feedback).unwrap();
    assert_eq!(
        feedback[0],
        Feedback {
            position: 3.,
            velocity: 0.,
            state: DriveState::Disabled,
        }
    );
}

/**
 * Explicit successful initialization re-enables shutdown drives and resets
 * their coordinates and cycle count, retaining configured fault injection.
 */
#[test]
fn explicit_initialization_reenables_shutdown_drives() {
    let mut bus = VirtualBus::with_fault(2, 0);
    let mut axes = [Axis {
        id: "X".into(),
        initial: 0.,
    }];
    let mut feedback = [Feedback::default(); 1];
    let command = Setpoint {
        position: 1.,
        velocity: 10.,
    };
    bus.initialize(&axes, Duration::from_millis(1), &mut feedback)
        .unwrap();
    bus.step(&[command], &mut feedback).unwrap();
    assert_eq!(
        bus.step(&[command], &mut feedback),
        Err(DriveFault::Axis(0))
    );
    bus.shutdown();
    axes[0].initial = 5.;
    bus.initialize(&axes, Duration::from_millis(1), &mut feedback)
        .unwrap();
    assert_eq!(
        feedback[0],
        Feedback {
            position: 5.,
            velocity: 0.,
            state: DriveState::Enabled,
        }
    );
    bus.step(&[command], &mut feedback).unwrap();
    assert_eq!(feedback[0].position, 1.);
    assert_eq!(
        bus.step(&[command], &mut feedback),
        Err(DriveFault::Axis(0))
    );
}
