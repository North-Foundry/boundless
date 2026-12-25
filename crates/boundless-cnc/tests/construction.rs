//! Compare the common construction path with the original controller API.

use boundless_cnc::{
    Axis, AxisOwnership, Configuration, Controller, Error, Limits, Mode, MotionConfig,
    PortableScheduler,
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

/**
 * Place the reactive slot between the two planned coordinates.
 */
fn configuration() -> Configuration {
    Configuration {
        id: "construction".into(),
        axes: ["X", "U", "Y"]
            .into_iter()
            .map(|id| Axis {
                id: id.into(),
                initial: 0.,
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
 * Wait for the simulated machine and fail early on a terminal fault.
 */
fn wait_until(cnc: &Controller, ready: impl Fn() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(5);
    while !ready() {
        assert!(Instant::now() < deadline, "execution timed out");
        assert_ne!(cnc.registry().read("/cnc/execution").unwrap(), "faulted");
        thread::sleep(Duration::from_millis(1));
    }
}

/**
 * Read one published coordinate or velocity.
 */
fn axis(cnc: &Controller, name: &str, field: &str) -> f64 {
    cnc.registry()
        .read(&format!("/motion/axes/{name}/{field}"))
        .unwrap()
        .as_f64()
        .unwrap()
}

/**
 * Wait for a settled program endpoint.
 */
fn complete(cnc: &Controller) {
    wait_until(cnc, || {
        cnc.registry().read("/cnc/execution").unwrap() == "completed"
    });
}

/**
 * Execute the same path with full or partial ownership and return feedback.
 */
fn planned(legacy: bool, partial: bool) -> [f64; 3] {
    let ownership = AxisOwnership::new(3, &[2, 0]).unwrap();
    let cnc = if legacy {
        if partial {
            Controller::new_with_independent_planned_axes(
                configuration(),
                VirtualBus::default(),
                ownership,
            )
        } else {
            Controller::new(configuration(), VirtualBus::default())
        }
    } else {
        let motion = if partial {
            MotionConfig::Planned {
                axes: Some(ownership),
            }
        } else {
            MotionConfig::default()
        };
        let ticks = Arc::new(AtomicUsize::new(0));
        let observed = Arc::clone(&ticks);
        let builder = Controller::builder(configuration(), VirtualBus::default(), motion);
        let observe = move |_| {
            observed.fetch_add(1, Ordering::Relaxed);
        };
        let result = if partial {
            builder
                .cycle_timing(observe)
                .scheduler(PortableScheduler)
                .build()
        } else {
            builder
                .scheduler(PortableScheduler)
                .cycle_timing(observe)
                .build()
        };
        let cnc = result.unwrap();
        wait_until(&cnc, || ticks.load(Ordering::Relaxed) > 0);
        Ok(cnc)
    }
    .unwrap();
    if partial {
        assert!(cnc.compile("G01 U1 F600".into()).is_err());
    }
    let source = if partial {
        "G01 X1 Y-2 F600"
    } else {
        "G01 X1 U3 Y-2 F600"
    };
    cnc.download_mdi(cnc.compile(source.into()).unwrap())
        .unwrap();
    cnc.mode(Mode::Mdi).unwrap();
    cnc.play().unwrap();
    complete(&cnc);
    let positions = ["X", "U", "Y"].map(|name| axis(&cnc, name, "actual"));
    cnc.try_shutdown().unwrap();
    positions
}

/**
 * Check both scheduling option orders and both planned ownership policies.
 */
#[test]
fn planned_matches_legacy() {
    for (partial, expected) in [(false, [1., 3., -2.]), (true, [1., 0., -2.])] {
        assert_eq!(planned(false, partial), expected);
        assert_eq!(planned(true, partial), expected);
    }
}

/**
 * Run an independent axis and sample tracking and stopped velocities.
 */
fn reactive(legacy: bool) -> [f64; 2] {
    let cnc = if legacy {
        Controller::new_reactive(configuration(), VirtualBus::default(), 1)
    } else {
        Controller::builder(
            configuration(),
            VirtualBus::default(),
            MotionConfig::Reactive { axis: 1 },
        )
        .build()
    }
    .unwrap();
    assert!(matches!(cnc.mode(Mode::Mdi), Err(Error::Inhibited)));
    cnc.set_velocity(2.).unwrap();
    wait_until(&cnc, || axis(&cnc, "U", "velocity") >= 1.99);
    let moving = axis(&cnc, "U", "velocity");
    cnc.stop().unwrap();
    let stopped = axis(&cnc, "U", "velocity");
    assert_eq!(axis(&cnc, "X", "actual"), 0.);
    assert_eq!(axis(&cnc, "Y", "actual"), 0.);
    cnc.try_shutdown().unwrap();
    [moving, stopped]
}

/**
 * Compare the bounded target and final rest across construction paths.
 */
#[test]
fn reactive_matches_legacy() {
    let built = reactive(false);
    let legacy = reactive(true);
    assert!((built[0] - 2.).abs() < 0.02 && (legacy[0] - 2.).abs() < 0.02);
    assert_eq!(built[1], legacy[1]);
}

/**
 * Replay a relative program and exercise the reactive axis on the second run.
 */
fn composite(legacy: bool) -> [[f64; 2]; 2] {
    let ownership = AxisOwnership::new(3, &[2, 0]).unwrap();
    let calls = Cell::new(0);
    let check = |planned, reactive: AxisOwnership| {
        calls.set(calls.get() + 1);
        assert_eq!(planned, ownership);
        assert!(reactive.indices().eq([1]));
        true
    };
    let cnc = if legacy {
        Controller::new_composite(configuration(), VirtualBus::default(), ownership, 1, check)
    } else {
        Controller::builder(
            configuration(),
            VirtualBus::default(),
            MotionConfig::composite(ownership, 1, check),
        )
        .build()
    }
    .unwrap();
    assert_eq!(calls.get(), 1);
    assert!(cnc.compile("G01 U1 F600".into()).is_err());
    cnc.download_mdi(cnc.compile("G91 G01 X1 Y-2 F600".into()).unwrap())
        .unwrap();
    cnc.mode(Mode::Mdi).unwrap();
    let mut endpoints = [[0.; 2]; 2];
    for (run, endpoint) in endpoints.iter_mut().enumerate() {
        cnc.play_with_velocity(if run == 0 { 0. } else { 2. })
            .unwrap();
        if run == 1 {
            wait_until(&cnc, || axis(&cnc, "U", "velocity") > 1.);
            cnc.set_velocity(0.).unwrap();
        }
        complete(&cnc);
        assert_eq!(axis(&cnc, "U", "velocity"), 0.);
        if run == 0 {
            assert_eq!(axis(&cnc, "U", "actual"), 0.);
        } else {
            assert!(axis(&cnc, "U", "actual") > 0.);
        }
        *endpoint = ["X", "Y"].map(|name| axis(&cnc, name, "actual"));
    }
    cnc.try_shutdown().unwrap();
    assert_eq!(calls.get(), 1);
    endpoints
}

/**
 * Check cumulative planned endpoints and a single mechanical check per controller.
 */
#[test]
fn composite_replay_matches_legacy() {
    let expected = [[1., -2.], [2., -4.]];
    assert_eq!(composite(false), expected);
    assert_eq!(composite(true), expected);
}

/**
 * Reject invalid assignments, coupling and limits before starting motion.
 */
#[test]
fn rejects_invalid_motion_and_limits() {
    let ownership = AxisOwnership::new(3, &[0, 2]).unwrap();
    for motion in [
        MotionConfig::Reactive { axis: 3 },
        MotionConfig::Reactive { axis: usize::MAX },
        MotionConfig::Planned {
            axes: Some(AxisOwnership::new(4, &[0]).unwrap()),
        },
        MotionConfig::composite(ownership, 0, |_, _| true),
        MotionConfig::composite(ownership, 3, |_, _| true),
        MotionConfig::composite(AxisOwnership::new(4, &[0]).unwrap(), 1, |_, _| true),
        MotionConfig::composite(ownership, 1, |_, _| false),
    ] {
        assert!(matches!(
            Controller::builder(configuration(), VirtualBus::default(), motion).build(),
            Err(Error::Configuration)
        ));
    }
    for limits in [
        Limits {
            velocity: 0.,
            ..configuration().limits
        },
        Limits {
            acceleration: -1.,
            ..configuration().limits
        },
        Limits {
            jerk: f64::NAN,
            ..configuration().limits
        },
        Limits {
            cycle: Duration::from_micros(99),
            ..configuration().limits
        },
    ] {
        assert!(matches!(
            Controller::builder(
                Configuration {
                    limits,
                    ..configuration()
                },
                VirtualBus::default(),
                MotionConfig::default(),
            )
            .build(),
            Err(Error::Configuration)
        ));
    }
}

/**
 * Validate process ownership independently of machine-axis numbering.
 */
#[test]
fn process_channel_requires_reactive_motion_and_an_existing_slot() {
    for (motion, channel) in [
        (MotionConfig::default(), 0),
        (
            MotionConfig::Reactive { axis: 1 },
            boundless_cnc::ProcessInputs::NUMERIC_COUNT,
        ),
    ] {
        let result = Controller::builder(configuration(), VirtualBus::default(), motion)
            .process_velocity(channel)
            .scheduler(PortableScheduler)
            .cycle_timing(|_| {})
            .build();
        assert!(matches!(result, Err(Error::Configuration)));
    }
}
