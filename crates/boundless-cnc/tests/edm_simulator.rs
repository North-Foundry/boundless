//! Exercise EDM signals through the public reactive traversal controller.
use boundless_cnc::{
    Axis, Configuration, Controller, CycleScheduler, Limits, MotionConfig, SchedulingError,
    SchedulingStatus, Setpoint,
};
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, TraversalConfig, TraversalItem,
    TraversalPath, TraversalSequence,
    hal::{ProcessLayout, Sample},
    process::ProcessMapping,
    state::{Access, Component, Registry, StateDefinition, StateLifetime, StateSchema},
};
use boundless_sim::{
    VirtualBus,
    edm::{EdmControl, EdmScenarioStep, EdmSimulator},
};
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

struct Scheduler;

impl CycleScheduler for Scheduler {
    /**
     * Select a portable logical test clock.
     */
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "edm_test",
            fallback: None,
        })
    }

    /**
     * Pace the worker so the caller can change manual signals.
     */
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        thread::sleep(Duration::from_micros(200));
        Ok(())
    }
}

#[derive(Default)]
struct Trace {
    position: AtomicU64,
    velocity: AtomicU64,
    off_path: AtomicBool,
    phase: AtomicU8,
}

/**
 * Wait for a reference satisfying a predicate, with a wall time deadline.
 */
fn wait_reference(trace: &Trace, predicate: impl Fn(Setpoint) -> bool) {
    let deadline = Instant::now() + Duration::from_secs(8);
    loop {
        let reference = Setpoint {
            position: f64::from_bits(trace.position.load(Ordering::Acquire)),
            velocity: f64::from_bits(trace.velocity.load(Ordering::Acquire)),
        };
        if predicate(reference) {
            return;
        }
        assert!(
            Instant::now() < deadline,
            "reference timeout: {reference:?}"
        );
        thread::sleep(Duration::from_millis(1));
    }
}

/**
 * Build a mapped two-axis traversal and a device using the same layout.
 */
fn fixture(automatic: bool) -> (Controller, EdmControl, Arc<Trace>) {
    let mut channels = ProcessLayout::builder();
    let demand = channels.input::<f64>("edm.demand").unwrap();
    let ready = channels.input::<bool>("edm.ready").unwrap();
    let enabled = channels.output::<bool>("edm.enabled").unwrap();
    let layout = channels.build().unwrap();

    let registry = Registry::new();
    let authority = registry.authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::<f64>::uninitialized("/sensor")
            .lifetime(StateLifetime::ProcessInput)
            .external_access(Access::ReadWrite)
            .allow_write(&authority),
    );
    component.require_write::<f64>("/sensor");
    component.declare(
        StateDefinition::<bool>::uninitialized("/ready")
            .lifetime(StateLifetime::ProcessInput)
            .external_access(Access::ReadWrite)
            .allow_write(&authority),
    );
    component.require_write::<bool>("/ready");
    component.declare(
        StateDefinition::new("/set", true)
            .lifetime(StateLifetime::Configuration)
            .external_access(Access::ReadOnly)
            .allow_read(&authority)
            .allow_write(&authority),
    );
    component.require_read_write::<bool>("/set");
    let mut schema = StateSchema::default();
    let id = schema.add(&authority, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap().clone();
    let mapping = ProcessMapping::builder(registry, bindings)
        .input("/sensor", demand)
        .input("/ready", ready)
        .output("/set", enabled)
        .build()
        .unwrap();

    let mut builder = EdmSimulator::builder()
        .demand_output(demand)
        .ready_output(ready)
        .enabled_input(enabled);
    if automatic {
        builder = builder.scenario(vec![
            EdmScenarioStep {
                cycles: 40,
                demand: Sample::Value(1.),
                ready: true,
            },
            EdmScenarioStep {
                cycles: 40,
                demand: Sample::Value(0.),
                ready: true,
            },
            EdmScenarioStep {
                cycles: 40,
                demand: Sample::Value(-1.),
                ready: true,
            },
            EdmScenarioStep {
                cycles: 1000,
                demand: Sample::Value(1.),
                ready: true,
            },
        ]);
    } else {
        builder = builder.initial(1., true);
    }
    let edm = builder.build().unwrap();
    let control = edm.control();
    let trace = Arc::new(Trace::default());
    let observed = Arc::clone(&trace);
    let bus = edm
        .attach(VirtualBus::default().with_channels(layout))
        .unwrap()
        .with_observer(move |_, commands, _| {
            let [x, y] = commands else { return };
            if (y.position - 2. * x.position).abs() > 1e-8 {
                observed.off_path.store(true, Ordering::Release);
            }
            let phase = observed.phase.load(Ordering::Acquire);
            if (phase == 0 || phase == 3) && x.velocity > 0.1
                || phase == 1 && x.velocity.abs() < 1e-9
                || phase == 2 && x.velocity < -0.1
            {
                observed.phase.store(phase + 1, Ordering::Release);
            }
            observed
                .position
                .store(x.position.to_bits(), Ordering::Release);
            observed
                .velocity
                .store(x.velocity.to_bits(), Ordering::Release);
        });
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let line = LinearPath::new(
        axes.position([0., 0.]).unwrap(),
        axes.position([5., 10.]).unwrap(),
    )
    .unwrap();
    let limit = AxisKinematicLimit::new(Some(4.), Some(40.), Some(40.), Some(400.)).unwrap();
    let limits = AxisKinematicLimits::new(axes, [limit; 2]).unwrap();
    let sequence = TraversalSequence {
        items: vec![TraversalItem {
            path: TraversalPath::Line(line),
            config: TraversalConfig {
                periodic: None,
                channel: demand.index(),
                max_duration: Duration::from_secs(30),
                max_advance_velocity: 1.,
                max_retract_velocity: 1.,
                return_velocity: 2.,
            },
        }],
    };
    let machine = Configuration {
        id: "edm".into(),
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
            cycle: Duration::from_millis(10),
        },
    };
    let cnc = Controller::builder(
        machine,
        bus,
        MotionConfig::traversals(sequence, limits, |o| o.indices().eq([0, 1])),
    )
    .process_mapping(mapping)
    .scheduler(Scheduler)
    .build()
    .unwrap();
    (cnc, control, trace)
}

/**
 * Change manual demand, pause and resume, and preserve the line geometry.
 */
#[test]
fn manual_traversal() {
    let (cnc, control, trace) = fixture(false);
    cnc.play().unwrap();
    wait_reference(&trace, |s| s.velocity > 0.1);
    control.set_demand(0.5).unwrap();
    wait_reference(&trace, |s| s.velocity > 0.15 && s.velocity < 0.3);
    control.set_demand(0.).unwrap();
    wait_reference(&trace, |s| s.velocity.abs() < 1e-9);
    control.set_demand(-1.).unwrap();
    wait_reference(&trace, |s| s.velocity < -0.1);
    cnc.pause().unwrap();
    control.set_ready(false);
    control.set_demand(1.).unwrap();
    cnc.resume().unwrap();
    wait_reference(&trace, |s| s.velocity > 0.1);
    assert!(!trace.off_path.load(Ordering::Acquire));
    cnc.stop().unwrap();
    cnc.try_shutdown().unwrap();
}

/**
 * Verify the automatic forward, hold, reverse and restart sequence.
 */
#[test]
fn automatic_traversal() {
    let (cnc, _, trace) = fixture(true);
    cnc.play().unwrap();
    let deadline = Instant::now() + Duration::from_secs(15);
    while cnc.registry().read("/cnc/execution").unwrap() != "completed" {
        assert!(Instant::now() < deadline, "traversal did not complete");
        thread::sleep(Duration::from_millis(2));
    }
    assert_eq!(trace.phase.load(Ordering::Acquire), 4);
    assert!(!trace.off_path.load(Ordering::Acquire));
    cnc.try_shutdown().unwrap();
}

/**
 * Invalid reactive demand brakes and faults regardless of consent.
 */
#[test]
fn injected_faults() {
    for sample in [
        Sample::Missing,
        Sample::Stale,
        Sample::Invalid,
        Sample::Value(f64::NAN),
        Sample::Value(2.),
    ] {
        let (cnc, control, trace) = fixture(false);
        cnc.play().unwrap();
        wait_reference(&trace, |s| s.velocity > 0.1);
        control.set_ready(false);
        control.inject_demand(sample);
        let deadline = Instant::now() + Duration::from_secs(8);
        while cnc.registry().read("/cnc/fault").unwrap() != "INVALID_INPUT" {
            assert!(
                Instant::now() < deadline,
                "fault not published: {:?}",
                sample
            );
            thread::sleep(Duration::from_millis(2));
        }
        cnc.shutdown();
    }
}
