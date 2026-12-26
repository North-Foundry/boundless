use boundless_sdk::hal::{Feedback, Setpoint};
use boundless_sim::trace::Trace;
use std::{io, time::Duration};

/**
 * Round-trip each measured and commanded value in axis order, including a quoted axis name.
 */
#[test]
fn observed_coordinates_round_trip_deterministically() {
    let mut trace = Trace::new(2, 1).unwrap();
    let commands = [
        Setpoint {
            position: -0.12345678901234568,
            velocity: 0.25,
        },
        Setpoint {
            position: 9876543210.123456,
            velocity: -0.5,
        },
    ];
    let feedback = [
        Feedback {
            position: -0.1,
            velocity: 0.24,
            ..Default::default()
        },
        Feedback {
            position: 9876543210.,
            velocity: -0.45,
            ..Default::default()
        },
    ];
    assert!(trace.record(21, &commands, &feedback));
    let serialize = || {
        let mut bytes = Vec::new();
        trace
            .write_csv(
                &mut bytes,
                &["X,axis".into(), "q\"axis".into()],
                Duration::from_nanos(1),
            )
            .unwrap();
        String::from_utf8(bytes).unwrap()
    };
    let csv = serialize();
    assert_eq!(csv, serialize());
    let mut lines = csv.lines();
    let header = lines.next().unwrap();
    assert!(header.starts_with("exchange,logical_time_ns,\"X,axis.command.position\""));
    assert!(header.ends_with("\"q\"\"axis.feedback.velocity\""));
    let row = lines
        .next()
        .unwrap()
        .split(',')
        .map(|value| value.parse::<f64>().unwrap())
        .collect::<Vec<_>>();
    assert_eq!(
        row,
        [
            21.,
            0.,
            commands[0].position,
            commands[0].velocity,
            feedback[0].position,
            feedback[0].velocity,
            commands[1].position,
            commands[1].velocity,
            feedback[1].position,
            feedback[1].velocity
        ]
    );
    assert!(lines.next().is_none());
}

/**
 * Check logical time at the full exchange range and detect multiplication overflow.
 */
#[test]
fn checked_extreme_timestamps() {
    let mut trace = Trace::new(1, 2).unwrap();
    for id in [0, u64::MAX] {
        assert!(trace.record(id, &[Setpoint::default()], &[Feedback::default()]));
    }
    let names = ["X".into()];
    let mut bytes = Vec::new();
    trace
        .write_csv(&mut bytes, &names, Duration::from_nanos(1))
        .unwrap();
    let csv = String::from_utf8(bytes).unwrap();
    assert_eq!(
        csv.lines().last().unwrap().split(',').nth(1).unwrap(),
        u64::MAX.to_string()
    );
    assert!(trace.write_csv(io::sink(), &names, Duration::MAX).is_err());
    assert!(trace.write_csv(io::sink(), &names, Duration::ZERO).is_err());
    assert!(
        trace
            .write_csv(io::sink(), &[], Duration::from_secs(1))
            .is_err()
    );
}
