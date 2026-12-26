use boundless_cnc::{
    Axis, AxisOwnership, Bus, Configuration, Controller, DriveFault, Error, Feedback, Limits, Mode,
    Setpoint,
};
use boundless_sim::VirtualBus;
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

/**
 * Configure axes in the supplied bus order.
 */
fn configuration(names: &[&str]) -> Configuration {
    Configuration {
        id: "planned".into(),
        axes: names
            .iter()
            .map(|&name| Axis {
                id: name.into(),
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
 * Supply measured origins independently of configuration and observe held slots.
 */
struct MeasuredBus {
    inner: VirtualBus,
    held_changed: Arc<AtomicBool>,
}

impl Bus for MeasuredBus {
    /**
     * Initialize the virtual drives at their measured positions.
     */
    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        let mut measured = axes.to_vec();
        for (index, axis) in measured.iter_mut().enumerate() {
            axis.initial = 11. + 10. * index as f64;
        }
        self.inner.initialize(&measured, cycle, feedback)
    }

    /**
     * Check every command for movement in the unowned slots.
     */
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &boundless_sdk::hal::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut boundless_sdk::hal::ProcessInputs,
    ) -> Result<(), DriveFault> {
        if commands.len() != 5
            || [0, 2, 4].iter().any(|&index| {
                commands[index].position != 11. + 10. * index as f64
                    || commands[index].velocity != 0.
            })
        {
            self.held_changed.store(true, Ordering::SeqCst);
        }
        self.inner.exchange(commands, outputs, feedback, inputs)
    }

    /**
     * Disable the virtual drives.
     */
    fn shutdown(&mut self) {
        self.inner.shutdown();
    }
}

/**
 * Wait for completion with a deadline and surface any fault in the timeout output.
 */
fn complete(cnc: &Controller) {
    let start = Instant::now();
    let registry = cnc.registry();
    loop {
        let execution = registry.read("/cnc/execution").unwrap();
        if execution == "completed" {
            return;
        }
        assert!(
            execution != "faulted" && start.elapsed() < Duration::from_secs(5),
            "execution: {execution}, fault: {:?}",
            registry.read("/cnc/fault")
        );
        thread::sleep(Duration::from_millis(5));
    }
}

/**
 * Execute a compact program in machine order from measured, nonzero origins.
 */
#[test]
fn noncontiguous_planned_axes() {
    let held_changed = Arc::new(AtomicBool::new(false));
    let cnc = Controller::builder(
        configuration(&["X", "U", "Y", "V", "Z"]),
        MeasuredBus {
            inner: VirtualBus::default(),
            held_changed: Arc::clone(&held_changed),
        },
        boundless_cnc::MotionConfig::Planned {
            axes: Some(AxisOwnership::new(5, &[3, 1]).unwrap()),
        },
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build()
    .unwrap();
    let registry = cnc.registry();
    for (index, name) in ["X", "U", "Y", "V", "Z"].iter().enumerate() {
        assert_eq!(
            registry
                .read(&format!("/motion/axes/{name}/actual"))
                .unwrap(),
            11. + 10. * index as f64
        );
        assert!(
            registry
                .read(&format!("/motion/joints/{name}/actual"))
                .is_ok()
        );
    }
    assert!(cnc.compile("G01 X1 F600".into()).is_err());
    assert!(cnc.compile("G91 G01 Y1 F600".into()).is_err());
    assert!(cnc.compile("G01 U1 X0.000001 F600".into()).is_err());
    let program = cnc.compile("G91 G01 U2 V-3 F600\nU-1\nV1".into()).unwrap();
    cnc.download_auto("user/compact.bl".into(), program)
        .unwrap();
    cnc.mode(Mode::Auto).unwrap();
    cnc.play().unwrap();
    complete(&cnc);
    for (name, expected) in [("X", 11.), ("U", 22.), ("Y", 31.), ("V", 39.), ("Z", 51.)] {
        for field in ["actual", "commanded"] {
            assert_eq!(
                registry
                    .read(&format!("/motion/axes/{name}/{field}"))
                    .unwrap(),
                expected
            );
        }
        assert_eq!(
            registry
                .read(&format!("/motion/axes/{name}/velocity"))
                .unwrap(),
            0.
        );
    }
    cnc.try_shutdown().unwrap();
    assert!(!held_changed.load(Ordering::SeqCst));
}

/**
 * Reject programs compiled for a different ordered planner space.
 */
#[test]
fn downloads_require_matching_planned_axes() {
    let compact = Controller::builder(
        configuration(&["X", "U", "Y", "V"]),
        VirtualBus::default(),
        boundless_cnc::MotionConfig::Planned {
            axes: Some(AxisOwnership::new(4, &[1, 3]).unwrap()),
        },
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build()
    .unwrap();
    let full = Controller::builder(
        configuration(&["X", "U", "Y", "V"]),
        VirtualBus::default(),
        boundless_cnc::MotionConfig::default(),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build()
    .unwrap();
    let reversed = Controller::builder(
        configuration(&["X", "V", "Y", "U"]),
        VirtualBus::default(),
        boundless_cnc::MotionConfig::Planned {
            axes: Some(AxisOwnership::new(4, &[1, 3]).unwrap()),
        },
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build()
    .unwrap();
    let source = "G01 U1 V2 F600";
    assert!(matches!(
        compact.download_auto("user/full.bl".into(), full.compile(source.into()).unwrap()),
        Err(Error::Configuration)
    ));
    assert!(matches!(
        compact.download_mdi(reversed.compile(source.into()).unwrap()),
        Err(Error::Configuration)
    ));
    assert!(matches!(
        full.download_mdi(compact.compile(source.into()).unwrap()),
        Err(Error::Configuration)
    ));
    compact.try_shutdown().unwrap();
    full.try_shutdown().unwrap();
    reversed.try_shutdown().unwrap();
}

/**
 * Validate ownership width and all machine names, including unowned axes.
 */
#[test]
fn invalid_machine_or_ownership_is_rejected() {
    assert!(matches!(
        Controller::builder(
            configuration(&["X", "U", "Y"]),
            VirtualBus::default(),
            boundless_cnc::MotionConfig::Planned {
                axes: Some(AxisOwnership::new(4, &[1]).unwrap())
            }
        )
        .dialect(|names| boundless_runtime::Runtime::new(
            names,
            boundless_standard::dialects::standard
        ))
        .build(),
        Err(Error::Configuration)
    ));
    assert!(matches!(
        Controller::builder(
            configuration(&["X", "U", "X"]),
            VirtualBus::default(),
            boundless_cnc::MotionConfig::Planned {
                axes: Some(AxisOwnership::new(3, &[1]).unwrap())
            }
        )
        .dialect(|names| boundless_runtime::Runtime::new(
            names,
            boundless_standard::dialects::standard
        ))
        .build(),
        Err(Error::Configuration)
    ));
}

/**
 * The default controller still plans all machine axes.
 */
#[test]
fn default_plans_all_axes() {
    let cnc = Controller::builder(
        configuration(&["X", "U", "V"]),
        VirtualBus::default(),
        boundless_cnc::MotionConfig::default(),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build()
    .unwrap();
    cnc.download_mdi(cnc.compile("G90 G01 X1 U-2 V3 F600".into()).unwrap())
        .unwrap();
    cnc.mode(Mode::Mdi).unwrap();
    cnc.play().unwrap();
    complete(&cnc);
    for (name, expected) in [("X", 1.), ("U", -2.), ("V", 3.)] {
        assert_eq!(
            cnc.registry()
                .read(&format!("/motion/axes/{name}/actual"))
                .unwrap(),
            expected
        );
    }
    cnc.try_shutdown().unwrap();
}
