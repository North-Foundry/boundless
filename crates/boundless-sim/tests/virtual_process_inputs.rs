//! Exercise automatic and externally controlled virtual devices.

use boundless_hal::{
    Axis, Bus, Channels, DriveFault, Feedback, ProcessInputs, ProcessLayout, ProcessOutputs,
    Sample, Setpoint,
};
use boundless_sim::VirtualBus;
use std::sync::{
    Arc,
    atomic::{AtomicU64, Ordering},
};
use std::time::Duration;

/**
 * Describe the configured typed channel counts.
 */
fn layout() -> ProcessLayout {
    ProcessLayout {
        inputs: Channels {
            numeric: 1,
            digital: 1,
            integer: 1,
        },
        outputs: Channels {
            numeric: 1,
            digital: 1,
            integer: 1,
        },
    }
}

/**
 * Establish initial stationary feedback in machine order.
 */
fn initialize(bus: &mut VirtualBus) -> [Feedback; 1] {
    let mut feedback = [Feedback::default()];
    bus.initialize(
        &[Axis {
            id: "X".into(),
            initial: 1.,
        }],
        Duration::from_millis(1),
        &mut feedback,
    )
    .unwrap();
    feedback
}

/**
 * Exercise stateful output response, invalid and stale data.
 */
#[test]
fn automatic_device_reacts_to_current_outputs_and_preserves_sample_quality() {
    let mut count = 0;
    let mut bus =
        VirtualBus::default()
            .with_layout(layout())
            .with_device(move |outputs, inputs| {
                count += 1;
                inputs.set_numeric(
                    0,
                    if count == 1 {
                        Sample::Value(outputs.numeric(0)? * 2.)
                    } else {
                        Sample::Stale
                    },
                )?;
                inputs.set_digital(0, Sample::Value(true))?;
                inputs.set_integer(0, Sample::Invalid)
            });
    let mut feedback = initialize(&mut bus);
    let mut outputs = ProcessOutputs::new(layout().outputs).unwrap();
    let mut inputs = ProcessInputs::new(layout().inputs).unwrap();
    outputs.set_numeric(0, 3.).unwrap();
    inputs.begin(1);
    bus.exchange(&[Setpoint::default()], &outputs, &mut feedback, &mut inputs)
        .unwrap();
    assert_eq!(inputs.exchange(), 1);
    assert_eq!(inputs.numeric(0).unwrap(), Sample::Value(6.));
    assert_eq!(inputs.digital(0).unwrap(), Sample::Value(true));
    assert_eq!(inputs.integer(0).unwrap(), Sample::Invalid);
    inputs.begin(2);
    bus.exchange(&[Setpoint::default()], &outputs, &mut feedback, &mut inputs)
        .unwrap();
    assert_eq!(inputs.numeric(0).unwrap(), Sample::Stale);
}

/**
 * Sample an external atomic request without sharing the bus.
 */
#[test]
fn manual_device_reads_atomic_external_request() {
    let request = Arc::new(AtomicU64::new(1.0_f64.to_bits()));
    let device_request = Arc::clone(&request);
    let mut bus = VirtualBus::default()
        .with_layout(layout())
        .with_device(move |_, inputs| {
            inputs.set_numeric(
                0,
                Sample::Value(f64::from_bits(device_request.load(Ordering::Relaxed))),
            )
        });
    let mut feedback = initialize(&mut bus);
    let outputs = ProcessOutputs::new(layout().outputs).unwrap();
    let mut inputs = ProcessInputs::new(layout().inputs).unwrap();
    for value in [1.0_f64, -2.] {
        request.store(value.to_bits(), Ordering::Relaxed);
        inputs.begin(1);
        bus.exchange(&[Setpoint::default()], &outputs, &mut feedback, &mut inputs)
            .unwrap();
        assert_eq!(inputs.numeric(0).unwrap(), Sample::Value(value));
    }
}

/**
 * Reject incorrect image shapes and propagate device failure.
 */
#[test]
fn rejects_layout_mismatch_and_propagates_device_fault() {
    let mut bus = VirtualBus::default()
        .with_layout(layout())
        .with_device(|_, _| Err(DriveFault::Axis(0)));
    let mut feedback = initialize(&mut bus);
    let mut inputs = ProcessInputs::new(layout().inputs).unwrap();
    inputs.begin(1);
    assert_eq!(
        bus.exchange(
            &[Setpoint::default()],
            &ProcessOutputs::default(),
            &mut feedback,
            &mut inputs
        ),
        Err(DriveFault::Batch)
    );
    let outputs = ProcessOutputs::new(layout().outputs).unwrap();
    assert_eq!(
        bus.exchange(&[Setpoint::default()], &outputs, &mut feedback, &mut inputs),
        Err(DriveFault::Axis(0))
    );
    bus.shutdown();
}

/**
 * Exercise zero, unidirectional and mixed images beyond the old limits.
 */
#[test]
fn devices_exchange_all_types_in_one_batch() {
    let empty = Channels::default();
    let large = Channels {
        numeric: 33,
        digital: 51,
        integer: 20,
    };
    for (incoming, outgoing) in [
        (empty, empty),
        (large, empty),
        (empty, large),
        (large, large),
    ] {
        let mut bus = VirtualBus::default()
            .with_layout(ProcessLayout {
                inputs: incoming,
                outputs: outgoing,
            })
            .with_device(move |o, i| {
                if outgoing != empty {
                    assert_eq!(o.integer(19)?, i64::MAX);
                    assert!(o.digital(50)?);
                    assert_eq!(o.numeric(32)?, -2.);
                }
                if incoming != empty {
                    i.set_integer(19, Sample::Value(i64::MIN))?;
                    i.set_digital(50, Sample::Value(true))?;
                }
                Ok(())
            })
            .with_device(move |_, i| {
                if incoming != empty {
                    i.set_numeric(32, Sample::Value(4.))?;
                }
                Ok(())
            });
        let mut feedback = initialize(&mut bus);
        let mut inputs = ProcessInputs::new(incoming).unwrap();
        let mut outputs = ProcessOutputs::new(outgoing).unwrap();
        if outgoing != empty {
            outputs.set_numeric(32, -2.).unwrap();
            outputs.set_integer(19, i64::MAX).unwrap();
            outputs.set_digital(50, true).unwrap();
        }
        inputs.begin(42);
        bus.exchange(
            &[Setpoint {
                position: 3.,
                velocity: -1.,
            }],
            &outputs,
            &mut feedback,
            &mut inputs,
        )
        .unwrap();
        assert_eq!((feedback[0].position, feedback[0].velocity), (3., -1.));
        if incoming != empty {
            assert_eq!(inputs.integer(19), Ok(Sample::Value(i64::MIN)));
            assert_eq!(inputs.numeric(32), Ok(Sample::Value(4.)));
            assert_eq!(inputs.digital(50), Ok(Sample::Value(true)));
        }
    }
}

/**
 * A callback cannot take over a channel claimed by another device,
 * even across exchanges or when the first explicitly reported absence.
 */
#[test]
fn rejects_competing_device_writers() {
    for slot in 0..3 {
        let mut bus = VirtualBus::default().with_layout(layout());
        for id in 1..=2 {
            bus = bus.with_device(move |_, image| {
                if image.exchange() == id {
                    let _ = match slot {
                        0 => image.set_numeric(0, Sample::Missing),
                        1 => image.set_integer(0, Sample::Value(41)),
                        _ => image.set_digital(0, Sample::Stale),
                    };
                }
                Ok(())
            });
        }
        let mut feedback = initialize(&mut bus);
        let mut inputs = ProcessInputs::new(layout().inputs).unwrap();
        let outputs = ProcessOutputs::new(layout().outputs).unwrap();
        for n in 1..=2 {
            inputs.begin(n);
            let result = bus.exchange(&[Setpoint::default()], &outputs, &mut feedback, &mut inputs);
            assert_eq!(
                result,
                if n == 1 {
                    Ok(())
                } else {
                    Err(DriveFault::Batch)
                }
            );
        }
    }
}
