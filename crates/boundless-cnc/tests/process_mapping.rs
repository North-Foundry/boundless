//! Exercise symbolic mappings through the public controller and SDK APIs.

use boundless_cnc::{
    Axis, Configuration, Controller, Execution, Limits, MotionConfig, ProcessValue,
};
use boundless_sdk::{
    hal::{ChannelLayout, DriveFault, Input, Output, ProcessLayout, Sample},
    process::ProcessMapping,
    state::{Access, Bindings, Component, Registry, StateDefinition, StateLifetime, StateSchema},
};
use boundless_sim::VirtualBus;
use std::{
    sync::{
        Arc,
        atomic::{AtomicI64, AtomicU64, AtomicUsize, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

struct Fixture {
    registry: Registry,
    bindings: Bindings,
    layout: ChannelLayout,
    sensor: Input<f64>,
    first: Output<f64>,
    second: Output<f64>,
    code: Output<i64>,
    boolean: Output<bool>,
    integer: Output<i64>,
}

impl Fixture {
    /**
     * Link generic application states and declare independent typed channels.
     */
    fn new() -> Self {
        let mut channels = ProcessLayout::builder();
        let sensor = channels.input::<f64>("sensor").unwrap();
        let first = channels.output::<f64>("first").unwrap();
        let second = channels.output::<f64>("second").unwrap();
        let code = channels.output::<i64>("execution").unwrap();
        let boolean = channels.output::<bool>("boolean").unwrap();
        let integer = channels.output::<i64>("integer").unwrap();
        let layout = channels.build().unwrap();
        let registry = Registry::new();
        let authority = registry.authority();
        let mut component = Component::default();
        component.declare(
            StateDefinition::<f64>::uninitialized("/sensor")
                .range(-1., 1.)
                .lifetime(StateLifetime::ProcessInput)
                .external_access(Access::ReadWrite)
                .allow_write(&authority),
        );
        component.require_write::<f64>("/sensor");
        for (path, value) in [("/set", 1_f64), ("/other", 1_f64)] {
            component.declare(
                StateDefinition::new(path, value)
                    .lifetime(StateLifetime::Configuration)
                    .external_access(Access::ReadOnly)
                    .allow_read(&authority)
                    .allow_write(&authority),
            );
            component.require_read_write::<f64>(path);
        }
        component.declare(
            StateDefinition::new("/programmed", 2_f64)
                .lifetime(StateLifetime::Program)
                .allow_read(&authority),
        );
        component.require_read::<f64>("/programmed");
        component.declare(StateDefinition::new("/private", 3_f64));
        component.declare(
            StateDefinition::new("/runtime", 0_i64)
                .lifetime(StateLifetime::Runtime)
                .external_access(Access::ReadOnly)
                .allow_read(&authority)
                .allow_write(&authority),
        );
        component.require_read_write::<i64>("/runtime");
        Execution::declare_code(&mut component, &authority);
        let mut schema = StateSchema::default();
        let id = schema.add(&authority, component);
        let linked = registry.link(schema).unwrap();
        let bindings = linked.bindings(id).unwrap().clone();
        Self {
            registry,
            bindings,
            layout,
            sensor,
            first,
            second,
            code,
            boolean,
            integer,
        }
    }

    /**
     * Build the normal mapping, including fanout and lifecycle output.
     */
    fn mapping(&self) -> Result<ProcessMapping, boundless_sdk::hal::DriveFault> {
        ProcessMapping::builder(self.registry.clone(), self.bindings.clone())
            .input("/sensor", self.sensor)
            .output("/set", self.first)
            .output("/set", self.second)
            .output("/cnc/execution_code", self.code)
            .build()
    }
}

/**
 * Configure one independent reactive axis.
 */
fn configuration() -> Configuration {
    Configuration {
        id: "mapping".into(),
        axes: vec![Axis {
            id: "X".into(),
            initial: 0.,
        }],
        limits: Limits {
            velocity: 10.,
            acceleration: 100.,
            jerk: 1000.,
            cycle: Duration::from_millis(1),
        },
    }
}

/**
 * Wait for a publication or device observation with a bounded deadline.
 */
fn wait_until(mut condition: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(5);
    while !condition() {
        assert!(Instant::now() < deadline, "mapping did not advance");
        thread::sleep(Duration::from_millis(1));
    }
}

/**
 * Observe mapped inputs, fanout, atomic configuration changes and lifecycle
 * on the device side of the actual worker.
 */
#[test]
fn mapping_fanout_transactions_and_lifecycle() {
    let fixture = Fixture::new();
    let mapping = fixture.mapping().unwrap();
    let observed = Arc::new(AtomicU64::new(0));
    let state_code = Arc::new(AtomicI64::new(i64::MIN));
    let invalid = Arc::new(AtomicU64::new(0));
    let (values, codes, errors) = (observed.clone(), state_code.clone(), invalid.clone());
    let (sensor, first, second, code) =
        (fixture.sensor, fixture.first, fixture.second, fixture.code);
    let bus = VirtualBus::default()
        .with_channels(fixture.layout.clone())
        .with_device(move |outputs, inputs| {
            let a = first.get(outputs)?;
            let b = second.get(outputs)?;
            if a != b {
                errors.fetch_add(1, Ordering::Relaxed);
            }
            values.store(a.to_bits(), Ordering::Release);
            codes.store(code.get(outputs)?, Ordering::Release);
            sensor.set(inputs, Sample::Value(0.75))
        });
    let cnc = Controller::builder(configuration(), bus, MotionConfig::Reactive { axis: 0 })
        .process_mapping(mapping)
        .build()
        .unwrap();
    wait_until(|| {
        fixture
            .registry
            .read("/sensor")
            .ok()
            .and_then(|v| v.as_f64())
            == Some(0.75)
    });
    wait_until(|| observed.load(Ordering::Acquire) == 1_f64.to_bits());
    let set = fixture.bindings.read_write::<f64>("/set").unwrap();
    cnc.start().unwrap();
    wait_until(|| state_code.load(Ordering::Acquire) == Execution::Running.code());
    set.write(4.).unwrap();
    wait_until(|| observed.load(Ordering::Acquire) == 4_f64.to_bits());
    cnc.pause().unwrap();
    wait_until(|| state_code.load(Ordering::Acquire) == Execution::Paused.code());
    assert_eq!(observed.load(Ordering::Acquire), 4_f64.to_bits());
    cnc.resume().unwrap();
    wait_until(|| state_code.load(Ordering::Acquire) == Execution::Running.code());
    cnc.stop().unwrap();
    wait_until(|| state_code.load(Ordering::Acquire) == Execution::Stopped.code());
    assert_eq!(observed.load(Ordering::Acquire), 4_f64.to_bits());
    cnc.try_shutdown().unwrap();
    assert_eq!(invalid.load(Ordering::Acquire), 0);
}

/**
 * Reject missing, unauthorized, incompatible, foreign and ambiguous bindings
 * at either mapping construction or controller setup.
 */
#[test]
fn rejects_invalid_bindings() {
    for case in 0..8 {
        let fixture = Fixture::new();
        let mut foreign = ProcessLayout::builder();
        let foreign_output = foreign.output::<f64>("foreign").unwrap();
        let wrong_type = fixture.boolean;
        let mapping = match case {
            0 => ProcessMapping::builder(fixture.registry.clone(), fixture.bindings.clone())
                .output("/missing", fixture.first)
                .build(),
            1 => ProcessMapping::builder(fixture.registry.clone(), fixture.bindings.clone())
                .output("/set", wrong_type)
                .build(),
            2 => ProcessMapping::builder(fixture.registry.clone(), fixture.bindings.clone())
                .output("/private", fixture.first)
                .build(),
            3 => ProcessMapping::builder(fixture.registry.clone(), fixture.bindings.clone())
                .output("/set", foreign_output)
                .build(),
            4 => ProcessMapping::builder(fixture.registry.clone(), fixture.bindings.clone())
                .input("/sensor", fixture.sensor)
                .input("/sensor", fixture.sensor)
                .build(),
            5 => ProcessMapping::builder(fixture.registry.clone(), fixture.bindings.clone())
                .input("/set", fixture.sensor)
                .build(),
            7 => ProcessMapping::builder(Registry::new(), fixture.bindings.clone())
                .output("/set", fixture.first)
                .build(),
            _ => ProcessMapping::builder(fixture.registry.clone(), fixture.bindings.clone())
                .output("/programmed", fixture.first)
                .build(),
        };
        if let Ok(mapping) = mapping {
            let bus = VirtualBus::default().with_channels(fixture.layout);
            assert!(
                Controller::builder(configuration(), bus, MotionConfig::Reactive { axis: 0 })
                    .process_mapping(mapping)
                    .build()
                    .is_err(),
                "case {case}"
            );
        }
    }
}

/**
 * Concurrent authorized transactions must never expose mixed cycle values.
 */
#[test]
fn concurrent_transactions_are_published_as_pairs() {
    let fixture = Fixture::new();
    let mapping = ProcessMapping::builder(fixture.registry.clone(), fixture.bindings.clone())
        .output("/set", fixture.first)
        .output("/other", fixture.second)
        .build()
        .unwrap();
    let errors = Arc::new(AtomicU64::new(0));
    let count = Arc::new(AtomicU64::new(0));
    let (device_errors, device_count) = (errors.clone(), count.clone());
    let (first, second) = (fixture.first, fixture.second);
    let bus = VirtualBus::default()
        .with_channels(fixture.layout)
        .with_device(move |outputs, _| {
            if first.get(outputs)? != second.get(outputs)? {
                device_errors.fetch_add(1, Ordering::Relaxed);
            }
            device_count.fetch_add(1, Ordering::Release);
            Ok(())
        });
    let cnc = Controller::builder(configuration(), bus, MotionConfig::Reactive { axis: 0 })
        .process_mapping(mapping)
        .build()
        .unwrap();
    let bindings = fixture.bindings;
    let writer = thread::spawn(move || {
        let first = bindings.write::<f64>("/set").unwrap();
        let second = bindings.write::<f64>("/other").unwrap();
        let deadline = Instant::now() + Duration::from_secs(30);
        for index in 0..2000 {
            loop {
                let mut transaction = bindings.transaction();
                transaction.set(&first, index as f64).unwrap();
                transaction.set(&second, index as f64).unwrap();
                match transaction.commit() {
                    Err(boundless_state::Error::OutputBusy) => {
                        assert!(Instant::now() < deadline);
                        thread::sleep(Duration::from_micros(100));
                    }
                    result => {
                        result.unwrap();
                        break;
                    }
                }
            }
        }
    });
    wait_until(|| count.load(Ordering::Acquire) >= 2);
    writer.join().unwrap();
    let target = count.load(Ordering::Acquire) + 3;
    wait_until(|| count.load(Ordering::Acquire) >= target);
    cnc.try_shutdown().unwrap();
    assert_eq!(errors.load(Ordering::Acquire), 0);
}

/**
 * A finite program publishes its completed lifecycle code to the device.
 */
#[test]
fn completed_execution_is_transmitted() {
    let fixture = Fixture::new();
    let mapping = fixture.mapping().unwrap();
    let observed = Arc::new(AtomicI64::new(i64::MIN));
    let device_code = observed.clone();
    let code = fixture.code;
    let bus = VirtualBus::default()
        .with_channels(fixture.layout)
        .with_device(move |outputs, inputs| {
            device_code.store(code.get(outputs)?, Ordering::Release);
            inputs.set_numeric(0, Sample::Value(0.5))
        });
    let cnc = Controller::builder(configuration(), bus, MotionConfig::default())
        .dialect(|names| {
            boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
        })
        .process_mapping(mapping)
        .build()
        .unwrap();
    cnc.download_mdi(cnc.compile("G91 G01 X0.01 F600".into()).unwrap())
        .unwrap();
    cnc.mode(boundless_cnc::Mode::Mdi).unwrap();
    cnc.play().unwrap();
    wait_until(|| observed.load(Ordering::Acquire) == Execution::Completed.code());
    cnc.try_shutdown().unwrap();
}

/**
 * Preserve input quality and clear the published leaf until a fresh valid
 * sample arrives, including a valid zero.
 */
#[test]
fn input_quality_and_range_are_observable() {
    let fixture = Fixture::new();
    let mapping = fixture.mapping().unwrap();
    let phase = Arc::new(AtomicUsize::new(0));
    let device_phase = phase.clone();
    let sensor = fixture.sensor;
    let bus = VirtualBus::default()
        .with_channels(fixture.layout)
        .with_device(move |_, inputs| {
            let sample = match device_phase.load(Ordering::Acquire) {
                0 => Sample::Value(0.5),
                1 => Sample::Missing,
                2 => Sample::Value(2.),
                3 => Sample::Stale,
                _ => Sample::Value(0.),
            };
            sensor.set(inputs, sample)
        });
    let cnc = Controller::builder(configuration(), bus, MotionConfig::Reactive { axis: 0 })
        .process_mapping(mapping)
        .build()
        .unwrap();
    wait_until(|| {
        fixture
            .registry
            .read("/sensor")
            .ok()
            .and_then(|v| v.as_f64())
            == Some(0.5)
    });
    for (phase_index, expected) in [
        (1, Sample::Missing),
        (2, Sample::Invalid),
        (3, Sample::Stale),
    ] {
        phase.store(phase_index, Ordering::Release);
        wait_until(|| {
            cnc.process_status().is_some_and(|s| {
                s.inputs
                    .iter()
                    .any(|(path, value)| path == "/sensor" && *value == expected)
            })
        });
        assert!(fixture.registry.read("/sensor").is_err());
    }
    phase.store(4, Ordering::Release);
    wait_until(|| {
        cnc.process_status().is_some_and(|s| {
            s.inputs.iter().any(|(path, value)| {
                path == "/sensor" && *value == Sample::Value(ProcessValue::Numeric(0.))
            })
        })
    });
    assert_eq!(fixture.registry.read("/sensor").unwrap().as_f64(), Some(0.));
    cnc.try_shutdown().unwrap();
}

/**
 * A failed transfer reports the newly acquired value while retaining the
 * last confirmed transmission and publishing the fault code locally.
 */
#[test]
fn failed_exchange_does_not_confirm_new_output() {
    let fixture = Fixture::new();
    let mapping = fixture.mapping().unwrap();
    let first = fixture.first;
    let bus = VirtualBus::default()
        .with_channels(fixture.layout)
        .with_device(move |outputs, _| {
            if first.get(outputs)? == 4. {
                return Err(DriveFault::Axis(0));
            }
            Ok(())
        });
    let cnc = Controller::builder(configuration(), bus, MotionConfig::Reactive { axis: 0 })
        .process_mapping(mapping)
        .build()
        .unwrap();
    wait_until(|| {
        cnc.process_status()
            .is_some_and(|s| s.transmitted_at.is_some())
    });
    fixture
        .bindings
        .write::<f64>("/set")
        .unwrap()
        .write(4.)
        .unwrap();
    wait_until(|| {
        fixture
            .registry
            .read("/cnc/execution_code")
            .ok()
            .and_then(|v| v.as_i64())
            == Some(8)
    });
    wait_until(|| {
        cnc.process_status().is_some_and(|s| {
            s.acquired
                .contains(&("/set".into(), ProcessValue::Numeric(4.)))
        })
    });
    let status = cnc.process_status().unwrap();
    assert!(status.transmitted_at.is_some());
    assert!(
        status
            .transmitted
            .contains(&("/set".into(), ProcessValue::Numeric(1.)))
    );
    assert!(status.acquired_for.unwrap() > status.transmitted_at.unwrap());
    cnc.shutdown();
}

/**
 * Runtime state uses the full signed integer channel without conversion
 * through floating point or the lifecycle code projection.
 */
#[test]
fn runtime_integer_outputs_preserve_full_range() {
    let fixture = Fixture::new();
    let mapping = ProcessMapping::builder(fixture.registry.clone(), fixture.bindings.clone())
        .output("/runtime", fixture.integer)
        .build()
        .unwrap();
    let observed = Arc::new(AtomicI64::new(0));
    let device_value = observed.clone();
    let integer = fixture.integer;
    let bus = VirtualBus::default()
        .with_channels(fixture.layout)
        .with_device(move |outputs, _| {
            device_value.store(integer.get(outputs)?, Ordering::Release);
            Ok(())
        });
    let cnc = Controller::builder(configuration(), bus, MotionConfig::Reactive { axis: 0 })
        .process_mapping(mapping)
        .build()
        .unwrap();
    let writer = fixture.bindings.write::<i64>("/runtime").unwrap();
    for value in [i64::MIN, i64::MAX, -1, 0] {
        writer.write(value).unwrap();
        wait_until(|| observed.load(Ordering::Acquire) == value);
        wait_until(|| {
            cnc.process_status().is_some_and(|s| {
                s.transmitted
                    .contains(&("/runtime".into(), ProcessValue::Integer(value)))
            })
        });
    }
    cnc.try_shutdown().unwrap();
}
