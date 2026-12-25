use std::{sync::Arc, time::Duration};

use boundless_runtime::{Diagnostic, Limits, Program, Runtime, RuntimeError, run};
use boundless_standard::dialects::standard;

/**
 * Report unsupported and invalid dwells at their source before emitting motion.
 */
#[test]
fn dwell_reports_a_source_diagnostic_without_emitting_commands() {
    for (source, expected_code) in [
        ("G90\n  G04 P0.5", "boundless.gcode.dwell_failed"),
        ("G90\n  G04 P0", "boundless.gcode.invalid_dwell_time"),
    ] {
        let program = Arc::new(compile_standard(&["X".into()], source).unwrap());
        let result = run(program, &[0.0], limits(), |_| {
            panic!("dwell emitted motion")
        });
        assert!(matches!(
            result,
            Err(RuntimeError::Diagnostic(Diagnostic { code, line: 2, column: 3 }))
                if code == expected_code
        ));
    }
}

/**
 * Use finite limits with a deterministic 1 ms logical cycle.
 */
fn limits() -> Limits {
    Limits {
        velocity: 50.0,
        acceleration: 200.0,
        jerk: 4000.0,
        cycle: Duration::from_millis(1),
    }
}

/**
 * Collect all commanded positions through the public runtime contract.
 */
fn samples(axes: &[&str], source: &str, initial: &[f64], limits: Limits) -> Vec<Vec<f64>> {
    let axes = axes
        .iter()
        .map(|name| (*name).to_owned())
        .collect::<Vec<_>>();
    let program = Arc::new(compile_standard(&axes, source).unwrap());
    let mut output = Vec::new();
    run(program, initial, limits, |position| {
        output.push(position.to_vec());
        true
    })
    .unwrap();
    output
}

/**
 * G01 interpolates every axis in configured order, retaining unspecified axes.
 */
#[test]
fn g01_uses_real_interpolation_and_dynamic_axis_order() {
    let output = samples(
        &["Z", "SLIDE", "U", "V"],
        "G90\nG01 SLIDE10 U-5 F600",
        &[7.0, 0.0, 0.0, 9.0],
        limits(),
    );
    assert_eq!(output.last().unwrap(), &[7.0, 10.0, -5.0, 9.0]);
    assert!(output.len() > 1000);
    assert!(output[0][1] > 0.0 && output[0][1] < 0.001);
    for position in &output {
        assert_eq!(position[0], 7.0);
        assert_eq!(position[3], 9.0);
        assert!((position[1] + 2.0 * position[2]).abs() < 1e-12);
    }
}

/**
 * Standard mode priority, implicit motion, modal feed, and no-op handling work.
 */
#[test]
fn distance_modes_and_feed_persist_per_run() {
    let output = samples(
        &["X", "Y"],
        "G01 X10 F600\nG91\nX2 Y-3\nF1200\nX0 Y0\nG01 X0 G90\nY0",
        &[5.0, 4.0],
        limits(),
    );
    assert_eq!(output.last().unwrap(), &[0.0, 0.0]);
    assert!(output.iter().any(|point| point[0] > 10.0 && point[1] < 4.0));
}

/**
 * Modal-only and zero-length programs never invent motion cycles.
 */
#[test]
fn no_motion_emits_nothing() {
    for source in ["", "; comment", "G90\nG91", "G01 F60", "G01 X3"] {
        assert!(samples(&["X"], source, &[3.0], limits()).is_empty());
    }
}

/**
 * Replaying an absolute target at its endpoint is a valid no-op, including
 * without a feed. The same source still diagnoses a missing feed when moving.
 */
#[test]
fn replaying_absolute_move_at_target_does_not_fault() {
    for source in ["G90 G01 X10 F600", "G90 G01 X10"] {
        let program = Arc::new(compile_standard(&["X".into()], source).unwrap());
        if source.contains('F') {
            let mut last = 0.0;
            run(Arc::clone(&program), &[0.0], limits(), |point| {
                last = point[0];
                true
            })
            .unwrap();
            assert_eq!(last, 10.0);
        } else {
            let error = run(Arc::clone(&program), &[0.0], limits(), |_| {
                panic!("missing-feed motion emitted")
            })
            .unwrap_err();
            let RuntimeError::Diagnostic(diagnostic) = error else {
                panic!("{error:?}")
            };
            assert_eq!(diagnostic.code, "boundless.gcode.missing_feed_rate");
        }
        run(program, &[10.0], limits(), |_| {
            panic!("replay must not emit motion")
        })
        .unwrap();
    }
}

/**
 * A no-op target still updates modal F for the following actual movement.
 */
#[test]
fn no_op_move_can_establish_feed_for_following_motion() {
    let output = samples(&["X"], "G90 G01 X10 F60\nX11", &[10.0], limits());
    assert_eq!(output.last().unwrap(), &[11.0]);
    assert!(output.len() >= 1000);
}

/**
 * A missing feed is diagnosed at the actual standard instruction invocation.
 */
#[test]
fn runtime_diagnostic_identifies_preparing_source() {
    let program = Arc::new(compile_standard(&["X".into()], "G90\n  G01 X1").unwrap());
    let error = run(program, &[0.0], limits(), |_| panic!("no motion accepted")).unwrap_err();
    let RuntimeError::Diagnostic(diagnostic) = error else {
        panic!("{error:?}")
    };
    assert_eq!(
        (diagnostic.code, diagnostic.line, diagnostic.column),
        ("boundless.gcode.missing_feed_rate", 2, 3)
    );
}

/**
 * Source geometry is resolved at execution against the actual initial point.
 */
#[test]
fn one_program_can_run_repeatedly_and_concurrently() {
    let program = Arc::new(compile_standard(&["X".into()], "G91\nG01 X2 F600").unwrap());
    let threads = [0.0, 5.0, -10.0].map(|start| {
        let program = Arc::clone(&program);
        std::thread::spawn(move || {
            let mut last = start;
            run(program, &[start], limits(), |point| {
                last = point[0];
                true
            })
            .unwrap();
            assert_eq!(last, start + 2.0);
        })
    });
    for thread in threads {
        thread.join().unwrap();
    }
}

/**
 * Short collinear blocks share velocity, rather than stopping at each G01.
 */
#[test]
fn lookahead_maintains_speed_through_window_refills() {
    let source = format!("G91\nG01 F600\n{}", "X1\n".repeat(100));
    let output = samples(&["X"], &source, &[0.0], limits());
    assert_eq!(output.last().unwrap(), &[100.0]);
    assert!(output.len() < 11000, "duration {} ms", output.len());
    for boundary in [1.0, 31.0, 32.0, 33.0, 63.0, 64.0, 96.0] {
        let index = output
            .iter()
            .position(|point| point[0] >= boundary)
            .unwrap();
        let velocity = (output[index][0] - output[index - 1][0]) / 0.001;
        assert!(velocity > 9.0, "boundary {boundary}: {velocity}");
    }
}

/**
 * Large cycles carry remaining time across both execution and window limits.
 */
#[test]
fn one_logical_cycle_can_cross_many_operations_and_windows() {
    let source = format!("G91\nG01 F600\n{}", "X1\n".repeat(100));
    let mut configuration = limits();
    configuration.cycle = Duration::from_secs(60);
    let output = samples(&["X"], &source, &[0.0], configuration);
    assert_eq!(output, vec![vec![100.0]]);
}

/**
 * A full window followed by VM Halt must still publish the last partial cycle.
 */
#[test]
fn exact_window_length_drains_the_final_endpoint_once() {
    for count in [1, 31, 32, 33, 64, 65] {
        let source = format!("G91\nG01 F600\n{}", "X1\n".repeat(count));
        let mut configuration = limits();
        configuration.cycle = Duration::from_secs(60);
        let output = samples(&["X"], &source, &[0.0], configuration);
        assert_eq!(output, vec![vec![count as f64]], "{count} operations");
    }
}

/**
 * Sampled derivatives respect feed and the configured axis derivative limits.
 */
#[test]
fn commanded_samples_respect_velocity_acceleration_and_jerk() {
    let configuration = limits();
    let output = samples(&["X"], "G01 X20 F6000", &[0.0], configuration);
    let mut points = vec![0.0, 0.0, 0.0];
    // The final endpoint can be a partial cycle; finite differences below use
    // only complete cycles to avoid assigning it an incorrect time interval.
    points.extend(output[..output.len() - 1].iter().map(|point| point[0]));
    for window in points.windows(4) {
        let velocity = (window[3] - window[2]) / 0.001;
        let acceleration = (window[3] - 2.0 * window[2] + window[1]) / 1e-6;
        let jerk = (window[3] - 3.0 * window[2] + 3.0 * window[1] - window[0]) / 1e-9;
        assert!((0.0..=configuration.velocity + 1e-7).contains(&velocity));
        assert!(acceleration.abs() <= configuration.acceleration + 1e-5);
        assert!(jerk.abs() <= configuration.jerk + 1e-3, "{jerk}");
    }
}

/**
 * Compile using an explicitly configured standard dialect.
 */
fn compile_standard(axes: &[String], source: &str) -> Result<Program, Diagnostic> {
    Runtime::new(axes, standard)
        .expect("valid test axes")
        .compile(source)
}
