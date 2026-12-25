use boundless_cnc::{
    Axis, AxisOwnership, Configuration, Controller, CycleScheduler, Error, Limits, Mode,
    SchedulingError, SchedulingStatus,
};
use boundless_primitives::VirtualBus;
use std::{
    cell::Cell,
    sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

struct Scheduler;

impl CycleScheduler for Scheduler {
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "test",
            fallback: None,
        })
    }

    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        thread::sleep(Duration::from_micros(200));
        Ok(())
    }
}

fn configuration() -> Configuration {
    Configuration {
        id: "composite".into(),
        axes: [("X", 7.), ("Y", -3.), ("Z", 11.)]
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

fn planned() -> AxisOwnership {
    AxisOwnership::new(3, &[2, 0]).unwrap()
}

fn controller() -> Controller {
    let observations = Arc::new(AtomicUsize::new(0));
    let count = Arc::clone(&observations);
    let cnc = Controller::builder(
        configuration(),
        VirtualBus::default(),
        boundless_cnc::MotionConfig::composite(planned(), 1, |first, second| {
            first == planned() && second.indices().eq([1])
        }),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .scheduler(Scheduler)
    .cycle_timing(move |_| {
        count.fetch_add(1, Ordering::Relaxed);
    })
    .build()
    .unwrap();
    // The timing callback is installed on the actual cyclic worker.
    let deadline = Instant::now() + Duration::from_secs(5);
    while observations.load(Ordering::Relaxed) == 0 {
        assert!(Instant::now() < deadline);
        thread::yield_now();
    }
    cnc
}

fn load(cnc: &Controller) {
    let program = cnc.compile("G91 G01 X100 Z-100 F600".into()).unwrap();
    cnc.download_auto("user/test.bl".into(), program).unwrap();
    cnc.mode(Mode::Auto).unwrap();
}

fn wait_for_position(cnc: &Controller, axis: &str, predicate: impl Fn(f64) -> bool) {
    let registry = cnc.registry();
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let position = registry
            .read(&format!("/motion/axes/{axis}/actual"))
            .unwrap()
            .as_f64()
            .unwrap();
        if predicate(position) {
            return;
        }
        assert!(Instant::now() < deadline, "{axis} position: {position}");
        thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn rejects_invalid_ownership_and_mechanical_coupling() {
    for (ownership, axis) in [
        (AxisOwnership::new(4, &[0]).unwrap(), 1),
        (planned(), 0),
        (planned(), 3),
        (planned(), usize::MAX),
    ] {
        assert!(matches!(
            Controller::builder(
                configuration(),
                VirtualBus::default(),
                boundless_cnc::MotionConfig::composite(ownership, axis, |_, _| true)
            )
            .dialect(|names| boundless_runtime::Runtime::new(
                names,
                boundless_standard::dialects::standard
            ))
            .build(),
            Err(Error::Configuration)
        ));
    }

    let called = Cell::new(0);
    assert!(matches!(
        Controller::builder(
            configuration(),
            VirtualBus::default(),
            boundless_cnc::MotionConfig::composite(planned(), 1, |first, second| {
                called.set(called.get() + 1);
                assert_eq!(first, planned());
                assert!(second.indices().eq([1]));
                false
            })
        )
        .dialect(|names| boundless_runtime::Runtime::new(
            names,
            boundless_standard::dialects::standard
        ))
        .build(),
        Err(Error::Configuration)
    ));
    assert_eq!(called.get(), 1);
}

#[test]
fn programs_only_planned_axes_and_checks_download_compatibility() {
    let cnc = controller();
    assert!(cnc.compile("G01 Y1 F600".into()).is_err());
    assert!(cnc.compile("G01 X1 Y0 Z1 F600".into()).is_err());
    assert!(cnc.compile("G01 X1 Z1 F600".into()).is_ok());

    let full = Controller::builder(
        configuration(),
        VirtualBus::default(),
        boundless_cnc::MotionConfig::default(),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build()
    .unwrap();
    let foreign = full.compile("G01 X1 Y2 Z3 F600".into()).unwrap();
    assert!(matches!(
        cnc.download_mdi(foreign),
        Err(Error::Configuration)
    ));
    load(&cnc);
    full.try_shutdown().unwrap();
    cnc.try_shutdown().unwrap();
}

#[test]
fn initial_admission_and_zero_velocity_play() {
    let cnc = controller();
    assert!(matches!(cnc.play(), Err(Error::Inhibited | Error::Empty)));
    assert!(matches!(cnc.play_with_velocity(1.), Err(Error::Inhibited)));
    assert!(matches!(cnc.set_velocity(1.), Err(Error::Inhibited)));
    load(&cnc);
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(matches!(
            cnc.play_with_velocity(value),
            Err(Error::Configuration)
        ));
    }
    cnc.play().unwrap();
    // Zero is a valid initial reactive target; the planned source still runs.
    wait_for_position(&cnc, "X", |position| position > 7.0001);
    assert_eq!(cnc.registry().read("/motion/axes/Y/actual").unwrap(), -3.);
    assert!(matches!(cnc.play_with_velocity(2.), Err(Error::Inhibited)));
    cnc.set_velocity(2.).unwrap();
    wait_for_position(&cnc, "Y", |position| position > -2.99);
    cnc.set_velocity(0.).unwrap();
    cnc.stop().unwrap();
    assert!(matches!(cnc.set_velocity(1.), Err(Error::Inhibited)));
    cnc.play().unwrap();
    cnc.stop().unwrap();
    cnc.try_shutdown().unwrap();
}

#[test]
fn replacement_is_refused_during_execution_and_hold() {
    let cnc = controller();
    load(&cnc);
    let replacement = || cnc.compile("G01 X1 Z2 F600".into()).unwrap();
    cnc.play_with_velocity(-2.).unwrap();
    wait_for_position(&cnc, "Y", |position| position < -3.01);
    assert!(matches!(cnc.play_with_velocity(0.), Err(Error::Inhibited)));
    assert!(matches!(cnc.mode(Mode::Mdi), Err(Error::Inhibited)));
    assert!(matches!(
        cnc.download_auto("user/replacement.bl".into(), replacement()),
        Err(Error::Inhibited)
    ));
    assert!(matches!(
        cnc.download_mdi(replacement()),
        Err(Error::Inhibited)
    ));

    cnc.pause().unwrap();
    assert!(matches!(cnc.set_velocity(1.), Err(Error::Inhibited)));
    assert!(matches!(cnc.play_with_velocity(1.), Err(Error::Inhibited)));
    assert!(matches!(
        cnc.download_mdi(replacement()),
        Err(Error::Inhibited)
    ));
    cnc.play().unwrap();
    cnc.stop().unwrap();
    cnc.download_mdi(replacement()).unwrap();
    cnc.play_with_velocity(1.).unwrap();
    cnc.stop().unwrap();
    cnc.download_auto("user/replacement.bl".into(), replacement())
        .unwrap();
    cnc.mode(Mode::Auto).unwrap();
    cnc.play().unwrap();
    cnc.stop().unwrap();
    cnc.try_shutdown().unwrap();
}

#[test]
fn zero_reactive_speed_completes_at_planned_endpoint_and_allows_replay() {
    let cnc = controller();
    let program = || cnc.compile("G01 X8 Z10 F600".into()).unwrap();
    cnc.download_mdi(program()).unwrap();
    cnc.mode(Mode::Mdi).unwrap();
    cnc.play().unwrap();

    wait_for_position(&cnc, "X", |position| position == 8.);
    wait_for_position(&cnc, "Z", |position| position == 10.);
    let registry = cnc.registry();
    assert_eq!(registry.read("/motion/axes/Y/actual").unwrap(), -3.);
    assert_eq!(registry.read("/motion/axes/Y/velocity").unwrap(), 0.);
    let deadline = Instant::now() + Duration::from_secs(5);
    while registry.read("/cnc/execution").unwrap() != "completed" {
        assert!(Instant::now() < deadline);
        thread::yield_now();
    }
    cnc.play().unwrap();
    while registry.read("/cnc/execution").unwrap() != "completed" {
        assert!(Instant::now() < deadline);
        thread::yield_now();
    }
    cnc.download_mdi(program()).unwrap();
    cnc.download_auto("user/replacement.bl".into(), program())
        .unwrap();
    cnc.mode(Mode::Auto).unwrap();
    cnc.play().unwrap();
    while registry.read("/cnc/execution").unwrap() != "completed" {
        assert!(Instant::now() < deadline);
        thread::yield_now();
    }
    cnc.try_shutdown().unwrap();
}
