use boundless_cnc::{Axis, Bus, Configuration, Controller, Error, Limits, Mode, ShutdownError};
use boundless_hal::{DriveFault, Feedback, Setpoint};
use boundless_sim::VirtualBus;
use serde_json::Value;
use std::time::{Duration, Instant};

/**
 * Build a live two-axis machine using a non-XYZ coordinate.
 */
fn machine(bus: impl Bus) -> Controller {
    Controller::builder(
        Configuration {
            id: "test".into(),
            axes: ["X", "U"]
                .map(|id| Axis {
                    id: id.into(),
                    initial: 0.,
                })
                .into(),
            limits: Limits {
                velocity: 100.,
                acceleration: 1000.,
                jerk: 10000.,
                cycle: Duration::from_millis(1),
            },
        },
        bus,
        boundless_cnc::MotionConfig::default(),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build()
    .unwrap()
}

/**
 * Wait for autonomous feedback with a deadline.
 */
fn wait(machine: &Controller, path: &str, condition: impl Fn(&Value) -> bool) {
    let start = Instant::now();
    loop {
        let snapshot = machine.registry().read(path).unwrap();
        if condition(&snapshot) {
            return;
        }
        assert!(
            start.elapsed() < Duration::from_secs(5),
            "{:?}",
            machine.registry().read("/")
        );
        std::thread::sleep(Duration::from_millis(5));
    }
}

/**
 * Exercise real interpolation, stable holds, restart and independent replacement.
 */
#[test]
fn independent_programs() {
    let cnc = machine(VirtualBus::default());
    let state = cnc.registry();
    assert!(cnc.play().is_err());
    cnc.download_auto(
        "user/a.bl".into(),
        cnc.compile("G90 G01 X10 F600".into()).unwrap(),
    )
    .unwrap();
    cnc.download_mdi(cnc.compile("G91 G01 U1 F600".into()).unwrap())
        .unwrap();
    assert!(cnc.compile("G99".into()).is_err());
    assert_eq!(state.read("/cnc/auto/path").unwrap(), "user/a.bl");
    assert_eq!(state.read("/cnc/mdi/source").unwrap(), "G91 G01 U1 F600");
    cnc.mode(Mode::Auto).unwrap();
    cnc.play().unwrap();
    assert!(cnc.mode(Mode::Manual).is_err());
    assert!(cnc.play().is_err());
    let actual = "/motion/axes/X/actual";
    wait(&cnc, actual, |value| value.as_f64().unwrap() > 0.1);
    cnc.pause().unwrap();
    assert!(cnc.mode(Mode::Mdi).is_err());
    let held = state.read(actual).unwrap();
    assert_eq!(state.read("/motion/axes/X/velocity").unwrap(), 0.);
    std::thread::sleep(Duration::from_millis(40));
    assert_eq!(state.read(actual).unwrap(), held);
    cnc.play().unwrap();
    wait(&cnc, actual, |value| value.as_f64() > held.as_f64());
    cnc.stop().unwrap();
    assert_eq!(state.read("/cnc/execution").unwrap(), "stopped");
    cnc.mode(Mode::Mdi).unwrap();
    cnc.play().unwrap();
    wait(&cnc, "/cnc/execution", |value| value == "completed");
    assert_eq!(state.read("/motion/joints/U/actual").unwrap(), 1.);
    cnc.mode(Mode::Auto).unwrap();
    cnc.play().unwrap();
    wait(&cnc, "/cnc/execution", |value| value == "completed");
    assert_eq!(state.read(actual).unwrap(), 10.);
}

/**
 * Confirm a spontaneous bus fault inhibits subsequent commands.
 */
#[test]
fn fault() {
    let cnc = machine(VirtualBus::with_fault(10, 0));
    wait(&cnc, "/cnc/execution", |value| value == "faulted");
    assert_eq!(
        cnc.registry().read("/cnc/commands/download").unwrap(),
        false
    );
    assert!(cnc.play().is_err());
}

/**
 * Publish the complete standard state tree and the SHA-256 of loaded source.
 */
#[test]
fn published_state_describes_machine_and_buffers() {
    let cnc = machine(VirtualBus::default());
    let state = cnc.registry();
    assert_eq!(state.read("/machine/id").unwrap(), "test");
    assert_eq!(state.read("/machine/kinematics").unwrap(), "cartesian");
    assert_eq!(state.read("/cnc/mode").unwrap(), "manual");
    assert_eq!(state.read("/cnc/execution").unwrap(), "empty");
    assert!(state.read("/cnc/active").unwrap().is_null());
    assert!(state.read("/cnc/fault").unwrap().is_null());
    assert_eq!(state.read("/cnc/auto/loaded").unwrap(), false);
    assert_eq!(state.read("/cnc/mdi/loaded").unwrap(), false);
    assert!(state.read("/cnc/auto/path").unwrap().is_null());
    assert!(state.read("/cnc/mdi/source").unwrap().is_null());
    assert_eq!(state.read("/cnc/commands/play").unwrap(), false);
    assert_eq!(state.read("/cnc/commands/download").unwrap(), true);
    assert_eq!(state.read("/cnc/commands/mode/manual").unwrap(), true);
    assert_eq!(state.read("/motion/axes/X/unit").unwrap(), "mm");
    assert_eq!(state.read("/motion/axes/X/actual").unwrap(), 0.);
    assert_eq!(state.read("/motion/axes/X/commanded").unwrap(), 0.);
    assert_eq!(state.read("/motion/axes/X/velocity").unwrap(), 0.);
    assert_eq!(state.read("/motion/joints/U/actual").unwrap(), 0.);
    assert!(
        state
            .read("/machine/timing/cycles")
            .unwrap()
            .as_u64()
            .is_some()
    );

    cnc.download_auto(
        "user/card.bl".into(),
        cnc.compile("G90 G01 X5 F600".into()).unwrap(),
    )
    .unwrap();
    assert_eq!(state.read("/cnc/auto/loaded").unwrap(), true);
    assert_eq!(state.read("/cnc/auto/path").unwrap(), "user/card.bl");
    assert_eq!(
        state.read("/cnc/auto/hash").unwrap(),
        "cebd29b7ce3cf46b6c94254f9c6cb9deb4d4b67844d420dc0c6aee79389de470"
    );
    cnc.mode(Mode::Auto).unwrap();
    assert_eq!(state.read("/cnc/execution").unwrap(), "ready");
    assert_eq!(state.read("/cnc/commands/play").unwrap(), true);

    assert_eq!(cnc.try_shutdown(), Ok(()));
    assert_eq!(cnc.try_shutdown(), Ok(()));
    assert_eq!(state.read("/cnc/execution").unwrap(), "stopped");
    assert_eq!(state.read("/cnc/commands/play").unwrap(), false);
}

/**
 * Publish runtime diagnostic codes and inhibit commands after a producer fault.
 */
#[test]
fn runtime_diagnostic_fault_is_published() {
    let cnc = machine(VirtualBus::default());
    let state = cnc.registry();
    cnc.download_mdi(cnc.compile("G04 P0.5".into()).unwrap())
        .unwrap();
    cnc.mode(Mode::Mdi).unwrap();
    assert!(matches!(cnc.play(), Ok(()) | Err(Error::Fault)));
    wait(&cnc, "/cnc/execution", |value| value == "faulted");
    assert_eq!(
        state.read("/cnc/fault").unwrap(),
        "boundless.gcode.dwell_failed"
    );
    assert_eq!(state.read("/cnc/commands/download").unwrap(), false);
    assert_eq!(state.read("/cnc/commands/play").unwrap(), false);
    assert_eq!(
        cnc.try_shutdown(),
        Err(ShutdownError::Motion("boundless.gcode.dwell_failed"))
    );
}

/**
 * Fail one exchange after leaving diagnostic values in the feedback slots.
 */
struct CorruptingBus {
    inner: VirtualBus,
    exchanges: u32,
}

impl Bus for CorruptingBus {
    /**
     * Delegate initialization to the wrapped virtual bus.
     */
    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.inner.initialize(axes, cycle, feedback)
    }

    /**
     * Succeed once, then return an error after corrupting every feedback slot.
     */
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &boundless_sdk::hal::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut boundless_sdk::hal::ProcessInputs,
    ) -> Result<(), DriveFault> {
        self.exchanges += 1;
        if self.exchanges >= 2 {
            for drive in feedback {
                drive.position = 1234.5;
                drive.velocity = 99.0;
            }
            return Err(DriveFault::Axis(0));
        }
        self.inner.exchange(commands, outputs, feedback, inputs)
    }

    /**
     * Disable the wrapped virtual bus.
     */
    fn shutdown(&mut self) {
        self.inner.shutdown();
    }
}

/**
 * Publish the last complete feedback sample when an exchange fails partway.
 */
#[test]
fn failed_exchange_keeps_last_valid_feedback() {
    let cnc = machine(CorruptingBus {
        inner: VirtualBus::default(),
        exchanges: 0,
    });
    let state = cnc.registry();
    wait(&cnc, "/cnc/execution", |value| value == "faulted");
    assert_eq!(state.read("/cnc/fault").unwrap(), "DRIVE_FAULT");
    assert_eq!(state.read("/motion/axes/X/actual").unwrap(), 0.);
    assert_eq!(state.read("/motion/axes/X/velocity").unwrap(), 0.);
    assert_eq!(state.read("/motion/joints/U/actual").unwrap(), 0.);
    assert_eq!(
        cnc.try_shutdown(),
        Err(ShutdownError::Motion("DRIVE_FAULT"))
    );
}
