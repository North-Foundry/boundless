//! Exercise EDM signals through the virtual bus.
use boundless_hal::{
    Axis, Bus, DriveFault, Feedback, ProcessInputs, ProcessLayout, ProcessOutputs, Sample, Setpoint,
};
use boundless_sim::{
    VirtualBus,
    edm::{EdmScenarioStep, EdmSimulator},
};
use std::time::Duration;

/**
 * Check manual quality, observations and deterministic intervals.
 */
#[test]
fn signals() {
    for automatic in [false, true] {
        let mut b = ProcessLayout::builder();
        let demand = b.input::<f64>("demand").unwrap();
        let ready = b.input::<bool>("ready").unwrap();
        let enabled = b.output::<bool>("enabled").unwrap();
        let vector = b.output::<i64>("vector").unwrap();
        let layout = b.build().unwrap();
        let mut builder = EdmSimulator::builder()
            .demand_output(demand)
            .ready_output(ready)
            .enabled_input(enabled)
            .vector_input(vector);
        if automatic {
            builder = builder.scenario(vec![
                EdmScenarioStep {
                    cycles: 2,
                    demand: Sample::Value(1.),
                    ready: true,
                },
                EdmScenarioStep {
                    cycles: 1,
                    demand: Sample::Value(-1.),
                    ready: false,
                },
                EdmScenarioStep {
                    cycles: 1,
                    demand: Sample::Stale,
                    ready: true,
                },
            ]);
        }
        let edm = builder.build().unwrap();
        let control = edm.control();
        assert!(control.set_demand(f64::NAN).is_err());
        let mut bus = edm
            .attach(VirtualBus::default().with_channels(layout.clone()))
            .unwrap();
        let mut feedback = [Feedback::default()];
        bus.initialize(
            &[Axis {
                id: "X".into(),
                initial: 0.,
            }],
            Duration::from_millis(1),
            &mut feedback,
        )
        .unwrap();
        let mut inputs = ProcessInputs::new(layout.layout().inputs).unwrap();
        let mut outputs = ProcessOutputs::new(layout.layout().outputs).unwrap();
        enabled.set(&mut outputs, true).unwrap();
        vector.set(&mut outputs, 5).unwrap();
        for n in 1..=4 {
            if !automatic {
                control.set_demand(0.5).unwrap();
                control.set_ready(true);
                if n == 2 {
                    control.inject_demand(Sample::Missing);
                }
                if n == 3 {
                    control.inject_demand(Sample::Stale);
                }
                if n == 4 {
                    control.inject_demand(Sample::Value(2.));
                }
            }
            inputs.begin(n);
            bus.exchange(&[Setpoint::default()], &outputs, &mut feedback, &mut inputs)
                .unwrap();
            let expected = if automatic {
                [
                    Sample::Value(1.),
                    Sample::Value(1.),
                    Sample::Value(-1.),
                    Sample::Stale,
                ][n as usize - 1]
            } else {
                [
                    Sample::Value(0.5),
                    Sample::Missing,
                    Sample::Stale,
                    Sample::Value(2.),
                ][n as usize - 1]
            };
            assert_eq!(demand.get(&inputs), Ok(expected));
            assert!(control.enabled());
            assert_eq!(control.vector(), 5);
        }
    }
}

/**
 * Reject foreign channel handles during connection.
 */
#[test]
fn foreign_layout() {
    let mut b = ProcessLayout::builder();
    let demand = b.input::<f64>("d").unwrap();
    let ready = b.input::<bool>("r").unwrap();
    let layout = b.build().unwrap();
    let mut other = ProcessLayout::builder();
    other.input::<f64>("d").unwrap();
    other.input::<bool>("r").unwrap();
    let other = other.build().unwrap();
    let edm = EdmSimulator::builder()
        .demand_output(demand)
        .ready_output(ready)
        .build()
        .unwrap();
    assert!(matches!(
        edm.attach(VirtualBus::default().with_channels(other)),
        Err(DriveFault::Configuration)
    ));
    assert!(layout.contains_input(demand));
}

/**
 * A held zero is a new valid observation every exchange. The normal control
 * cannot inject a numerical fault or change the last accepted command on error.
 */
#[test]
fn fresh_defaults_and_command_limits() {
    let mut channels = ProcessLayout::builder();
    let demand = channels.input::<f64>("demand").unwrap();
    let ready = channels.input::<bool>("ready").unwrap();
    let layout = channels.build().unwrap();
    let device = || {
        EdmSimulator::builder()
            .demand_output(demand)
            .ready_output(ready)
    };
    assert!(device().initial(-1.01, true).build().is_err());
    for (cycles, value) in [(0, 0.), (1, 1.01), (2, f64::INFINITY)] {
        assert!(
            device()
                .scenario(vec![EdmScenarioStep {
                    cycles,
                    demand: Sample::Value(value),
                    ready: false
                }])
                .build()
                .is_err()
        );
    }
    let edm = device().build().unwrap();
    let control = edm.control();
    let mut bus = edm
        .attach(VirtualBus::default().with_channels(layout.clone()))
        .unwrap();
    let mut feedback = [Feedback::default()];
    bus.initialize(
        &[Axis {
            id: "X".into(),
            initial: 0.,
        }],
        Duration::from_millis(1),
        &mut feedback,
    )
    .unwrap();
    let mut inputs = ProcessInputs::new(layout.layout().inputs).unwrap();
    for n in 1..=4 {
        if n == 3 {
            control.set_demand(-0.75).unwrap();
            control.set_ready(true);
            for invalid in [1.01, -1.01, f64::NAN, f64::INFINITY] {
                assert!(control.set_demand(invalid).is_err());
            }
        }
        inputs.begin(n);
        bus.exchange(
            &[Setpoint::default()],
            &ProcessOutputs::default(),
            &mut feedback,
            &mut inputs,
        )
        .unwrap();
        assert_eq!(
            demand.get(&inputs),
            Ok(Sample::Value(if n < 3 { 0. } else { -0.75 }))
        );
        assert_eq!(ready.get(&inputs), Ok(Sample::Value(n >= 3)));
    }
    bus.shutdown();
}
