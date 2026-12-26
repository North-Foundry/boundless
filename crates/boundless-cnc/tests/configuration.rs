use boundless_cnc::{Axis, Bus, Configuration, Controller, Error, Limits, Mode};
use boundless_hal::{DriveFault, DriveState, Feedback, Setpoint};
use boundless_sim::VirtualBus;
use std::{
    sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    },
    time::Duration,
};

/**
 * Build a machine configuration with the supplied axis names in order.
 */
fn configuration(names: &[&str]) -> Configuration {
    Configuration {
        id: "test".into(),
        axes: names
            .iter()
            .map(|&id| Axis {
                id: id.into(),
                initial: 0.,
            })
            .collect(),
        limits: Limits {
            velocity: 100.,
            acceleration: 1000.,
            jerk: 10000.,
            cycle: Duration::from_millis(1),
        },
    }
}

/**
 * Reject invalid machine identity, axes, periods and motion limits.
 */
#[test]
fn invalid_configurations_are_rejected() {
    let invalid = vec![
        Configuration {
            id: String::new(),
            ..configuration(&["X", "U"])
        },
        configuration(&[]),
        Configuration {
            axes: (0..17)
                .map(|index| Axis {
                    id: format!("A{index}"),
                    initial: 0.,
                })
                .collect(),
            ..configuration(&["X", "U"])
        },
        configuration(&["X", "X"]),
        configuration(&[""]),
        Configuration {
            limits: Limits {
                cycle: Duration::from_micros(99),
                ..configuration(&["X", "U"]).limits
            },
            ..configuration(&["X", "U"])
        },
        Configuration {
            limits: Limits {
                cycle: Duration::from_millis(51),
                ..configuration(&["X", "U"]).limits
            },
            ..configuration(&["X", "U"])
        },
        Configuration {
            limits: Limits {
                velocity: 0.,
                ..configuration(&["X", "U"]).limits
            },
            ..configuration(&["X", "U"])
        },
        Configuration {
            limits: Limits {
                acceleration: -1.,
                ..configuration(&["X", "U"]).limits
            },
            ..configuration(&["X", "U"])
        },
        Configuration {
            limits: Limits {
                jerk: f64::NAN,
                ..configuration(&["X", "U"]).limits
            },
            ..configuration(&["X", "U"])
        },
        Configuration {
            limits: Limits {
                acceleration: 20.,
                ..configuration(&["X", "U"]).limits
            },
            ..configuration(&["X", "U"])
        },
    ];
    for configuration in invalid {
        assert!(matches!(
            Controller::builder(
                configuration,
                VirtualBus::default(),
                boundless_cnc::MotionConfig::default()
            )
            .dialect(|names| boundless_runtime::Runtime::new(
                names,
                boundless_standard::dialects::standard
            ))
            .build(),
            Err(Error::Configuration)
        ));
    }
}

/**
 * Record shutdown calls from a bus that fails initialization.
 */
struct FailingBus {
    shutdowns: Arc<AtomicUsize>,
}

impl Bus for FailingBus {
    /**
     * Report a configuration fault before filling feedback.
     */
    fn initialize(
        &mut self,
        _axes: &[Axis],
        _cycle: Duration,
        _feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        Err(DriveFault::Configuration)
    }

    /**
     * Never called because initialization fails.
     */
    fn exchange(
        &mut self,
        _commands: &[Setpoint],
        _outputs: &boundless_sdk::hal::ProcessOutputs,
        _feedback: &mut [Feedback],
        _inputs: &mut boundless_sdk::hal::ProcessInputs,
    ) -> Result<(), DriveFault> {
        panic!("cyclic exchange after failed initialization")
    }

    /**
     * Count the owner's cleanup call.
     */
    fn shutdown(&mut self) {
        self.shutdowns.fetch_add(1, Ordering::SeqCst);
    }
}

/**
 * Release a bus whose initialization failed so outputs cannot stay enabled.
 */
#[test]
fn initialization_failure_releases_the_bus() {
    let shutdowns = Arc::new(AtomicUsize::new(0));
    let result = Controller::builder(
        configuration(&["X", "U"]),
        FailingBus {
            shutdowns: Arc::clone(&shutdowns),
        },
        boundless_cnc::MotionConfig::default(),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build();
    assert!(matches!(
        result,
        Err(Error::Drive(DriveFault::Configuration))
    ));
    assert_eq!(shutdowns.load(Ordering::SeqCst), 1);
}

/**
 * Report enabled drives that already carry velocity during initialization.
 */
struct MovingBus {
    shutdowns: Arc<AtomicUsize>,
}

impl Bus for MovingBus {
    /**
     * Fill every slot with enabled drives that already report velocity.
     */
    fn initialize(
        &mut self,
        axes: &[Axis],
        _cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        for (axis, slot) in axes.iter().zip(feedback) {
            *slot = Feedback {
                position: axis.initial,
                velocity: 0.5,
                state: DriveState::Enabled,
            };
        }
        Ok(())
    }

    /**
     * Never called because startup rejects moving feedback.
     */
    fn exchange(
        &mut self,
        _commands: &[Setpoint],
        _outputs: &boundless_sdk::hal::ProcessOutputs,
        _feedback: &mut [Feedback],
        _inputs: &mut boundless_sdk::hal::ProcessInputs,
    ) -> Result<(), DriveFault> {
        panic!("cyclic exchange after moving initial feedback")
    }

    /**
     * Count the owner's cleanup call.
     */
    fn shutdown(&mut self) {
        self.shutdowns.fetch_add(1, Ordering::SeqCst);
    }
}

/**
 * Reject moving initial feedback and release the bus on startup failure.
 */
#[test]
fn moving_initial_feedback_is_rejected_and_releases_the_bus() {
    let shutdowns = Arc::new(AtomicUsize::new(0));
    let result = Controller::builder(
        configuration(&["X", "U"]),
        MovingBus {
            shutdowns: Arc::clone(&shutdowns),
        },
        boundless_cnc::MotionConfig::default(),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build();
    assert!(matches!(result, Err(Error::Configuration)));
    assert_eq!(shutdowns.load(Ordering::SeqCst), 1);
}

/**
 * Reject snapshots compiled by a different controller even with the same axes.
 */
#[test]
fn prepared_snapshot_must_match_machine_axes() {
    let source = "G90 G01 X5 F600".to_string();
    let first = Controller::builder(
        configuration(&["X", "U"]),
        VirtualBus::default(),
        boundless_cnc::MotionConfig::default(),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build()
    .unwrap();
    let reordered = Controller::builder(
        configuration(&["U", "X"]),
        VirtualBus::default(),
        boundless_cnc::MotionConfig::default(),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build()
    .unwrap();
    let renamed = Controller::builder(
        configuration(&["X", "Y"]),
        VirtualBus::default(),
        boundless_cnc::MotionConfig::default(),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build()
    .unwrap();

    let same_axes = Controller::builder(
        configuration(&["X", "U"]),
        VirtualBus::default(),
        boundless_cnc::MotionConfig::default(),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build()
    .unwrap();
    assert!(matches!(
        same_axes.download_mdi(first.compile(source.clone()).unwrap()),
        Err(Error::Configuration)
    ));

    let compiled = first.compile(source.clone()).unwrap();
    assert!(matches!(
        renamed.download_auto("user/a.bl".into(), compiled),
        Err(Error::Configuration)
    ));
    let compiled = first.compile(source).unwrap();
    assert!(matches!(
        reordered.download_mdi(compiled),
        Err(Error::Configuration)
    ));

    first.shutdown();
    reordered.shutdown();
    renamed.shutdown();
    same_axes.shutdown();
}

/**
 * Inhibit play in manual mode and report an empty execution in program modes.
 */
#[test]
fn play_requires_a_loaded_buffer() {
    let cnc = Controller::builder(
        configuration(&["X", "U"]),
        VirtualBus::default(),
        boundless_cnc::MotionConfig::default(),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build()
    .unwrap();
    assert!(matches!(cnc.play(), Err(Error::Inhibited)));
    cnc.mode(Mode::Auto).unwrap();
    assert!(matches!(cnc.play(), Err(Error::Empty)));
    cnc.mode(Mode::Mdi).unwrap();
    assert!(matches!(cnc.play(), Err(Error::Empty)));
    cnc.shutdown();
}
