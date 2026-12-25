//! Public command lifecycle tests using virtual drives.

use boundless_cnc::{
    Axis, Configuration, Controller, Error, Limits, Mode, ShutdownError, StartInputs,
};
use boundless_primitives::VirtualBus;
use std::{
    thread,
    time::{Duration, Instant},
};

/**
 * Use a stationary X axis and an independently driven Y axis.
 */
fn configuration() -> Configuration {
    Configuration {
        id: "commands".into(),
        axes: [("X", 7.), ("Y", -3.)]
            .into_iter()
            .map(|(id, initial)| Axis {
                id: id.into(),
                initial,
            })
            .collect(),
        limits: Limits {
            velocity: 10.,
            acceleration: 100.,
            jerk: 1000.,
            cycle: Duration::from_millis(1),
        },
    }
}

/**
 * Select standalone velocity control on Y.
 */
fn reactive() -> Controller {
    Controller::builder(
        configuration(),
        VirtualBus::default(),
        boundless_cnc::MotionConfig::Reactive { axis: 1 },
    )
    .build()
    .unwrap()
}

/**
 * Wait for the requested feedback with a bounded timeout.
 */
fn wait_velocity(cnc: &Controller, velocity: f64) {
    let registry = cnc.registry();
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let current = registry
            .read("/motion/axes/Y/velocity")
            .unwrap()
            .as_f64()
            .unwrap();
        if (current - velocity).abs() < 1e-9 {
            return;
        }
        assert!(Instant::now() < deadline, "velocity: {current}");
        thread::sleep(Duration::from_millis(1));
    }
}

/**
 * Read the execution state published before a command acknowledgement.
 */
fn execution(cnc: &Controller) -> serde_json::Value {
    cnc.registry().read("/cnc/execution").unwrap()
}

/**
 * Starting and resuming have distinct state requirements.
 */
#[test]
fn reactive_start_and_resume() {
    let cnc = reactive();
    let commands = cnc.reactive().unwrap();
    assert!(matches!(cnc.resume(), Err(Error::Inhibited)));
    assert!(matches!(commands.set_velocity(3.), Err(Error::Inhibited)));
    assert!(matches!(
        execution(&cnc).as_str(),
        Some("empty" | "stopped")
    ));
    cnc.start().unwrap();
    assert_eq!(execution(&cnc), "running");
    assert!(matches!(cnc.start(), Err(Error::Inhibited)));
    assert!(matches!(cnc.resume(), Err(Error::Inhibited)));
    commands.set_velocity(4.).unwrap();
    wait_velocity(&cnc, 4.);
    cnc.pause().unwrap();
    assert_eq!(execution(&cnc), "paused");
    assert!(matches!(cnc.start(), Err(Error::Inhibited)));
    assert!(matches!(commands.set_velocity(2.), Err(Error::Inhibited)));
    cnc.resume().unwrap();
    wait_velocity(&cnc, 4.);
    cnc.stop().unwrap();
    assert!(matches!(cnc.resume(), Err(Error::Inhibited)));
    assert!(matches!(commands.set_velocity(2.), Err(Error::Inhibited)));
    cnc.start().unwrap();
    wait_velocity(&cnc, 0.);
    cnc.stop().unwrap();
    cnc.try_shutdown().unwrap();
}

/**
 * Validate initial input before activation and brake on a live invalid target.
 */
#[test]
fn reactive_inputs_are_atomic() {
    for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let cnc = reactive();
        let initial = execution(&cnc);
        assert!(matches!(
            cnc.start_with(StartInputs::reactive_velocity(invalid)),
            Err(Error::Configuration)
        ));
        assert_eq!(execution(&cnc), initial);
        assert!(cnc.registry().read("/cnc/fault").unwrap().is_null());
        cnc.start_with(StartInputs::reactive_velocity(5.)).unwrap();
        wait_velocity(&cnc, 5.);
        assert!(matches!(
            cnc.start_with(StartInputs::reactive_velocity(1.)),
            Err(Error::Inhibited)
        ));
        assert!(matches!(
            cnc.reactive().unwrap().set_velocity(invalid),
            Err(Error::Fault)
        ));
        assert_eq!(execution(&cnc), "faulted");
        wait_velocity(&cnc, 0.);
        assert!(matches!(
            cnc.start(),
            Err(Error::Inhibited | Error::Unavailable)
        ));
        assert_eq!(
            cnc.try_shutdown(),
            Err(ShutdownError::Motion("INVALID_REQUEST"))
        );
    }
}

/**
 * Planned execution rejects reactive inputs and handles without changing its state.
 */
#[test]
fn planned_commands_and_source_mismatch() {
    let cnc = Controller::builder(
        configuration(),
        VirtualBus::default(),
        boundless_cnc::MotionConfig::default(),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build()
    .unwrap();
    assert!(matches!(cnc.reactive(), Err(Error::Inhibited)));
    assert!(matches!(
        cnc.start_with(StartInputs::reactive_velocity(2.)),
        Err(Error::Inhibited)
    ));
    assert!(matches!(
        cnc.start_with(StartInputs::reactive_velocity(f64::NAN)),
        Err(Error::Inhibited)
    ));
    assert!(matches!(cnc.resume(), Err(Error::Inhibited)));
    cnc.download_mdi(cnc.compile("G91 G01 X100 F60".into()).unwrap())
        .unwrap();
    cnc.mode(Mode::Mdi).unwrap();
    assert!(matches!(
        cnc.start_with(StartInputs::reactive_velocity(0.)),
        Err(Error::Inhibited)
    ));
    assert_eq!(execution(&cnc), "ready");
    cnc.start().unwrap();
    assert!(matches!(cnc.start(), Err(Error::Inhibited)));
    cnc.pause().unwrap();
    assert!(matches!(cnc.start(), Err(Error::Inhibited)));
    cnc.resume().unwrap();
    cnc.stop().unwrap();
    cnc.try_shutdown().unwrap();
}

/**
 * Legacy commands retain their existing start, update and resume behavior.
 */
#[test]
fn legacy_commands() {
    let cnc = reactive();
    cnc.set_velocity(3.).unwrap();
    wait_velocity(&cnc, 3.);
    cnc.set_velocity(-2.).unwrap();
    wait_velocity(&cnc, -2.);
    cnc.pause().unwrap();
    cnc.play().unwrap();
    wait_velocity(&cnc, -2.);
    cnc.stop().unwrap();
    cnc.try_shutdown().unwrap();

    let cnc = Controller::builder(
        configuration(),
        VirtualBus::default(),
        boundless_cnc::MotionConfig::default(),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build()
    .unwrap();
    cnc.download_mdi(cnc.compile("G91 G01 X100 F60".into()).unwrap())
        .unwrap();
    cnc.mode(Mode::Mdi).unwrap();
    cnc.play().unwrap();
    cnc.pause().unwrap();
    cnc.play().unwrap();
    cnc.stop().unwrap();
    cnc.try_shutdown().unwrap();
}

/**
 * Shutdown closes command admission.
 */
#[test]
fn shutdown_inhibits_commands() {
    let cnc = reactive();
    cnc.start_with(StartInputs::reactive_velocity(3.)).unwrap();
    cnc.try_shutdown().unwrap();
    assert!(matches!(
        cnc.start(),
        Err(Error::Unavailable | Error::Inhibited)
    ));
    assert!(matches!(
        cnc.resume(),
        Err(Error::Unavailable | Error::Inhibited)
    ));
    assert!(matches!(
        cnc.reactive().unwrap().set_velocity(1.),
        Err(Error::Unavailable | Error::Inhibited)
    ));
}
