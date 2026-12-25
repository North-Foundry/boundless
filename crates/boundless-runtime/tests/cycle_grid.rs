use std::{sync::Arc, time::Duration};

use boundless_primitives::{ForwardBackwardLookAhead, SCurveMotionLaw};
use boundless_runtime::{Diagnostic, Limits, Program, Runtime, run};
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, FeedRate, LinearPath, MotionBlock,
    MotionPlanner,
};
use boundless_standard::dialects::standard;

/**
 * Compare the streaming runtime against finite sequence planning at the exact
 * global grid, including a final partial cycle and changes within one cycle.
 */
#[test]
fn runtime_matches_finite_s_curve_plan_on_every_cycle() {
    let axes = AxisSpace::builder()
        .linear("U")
        .linear("V")
        .build()
        .unwrap();
    for (points, feeds) in [
        (
            vec![[0.0, 0.0], [1.0, 2.0], [3.0, 6.0], [4.0, 8.0]],
            vec![60.0, 90.0, 120.0],
        ),
        (
            vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [-1.0, 1.0]],
            vec![600.0; 3],
        ),
        (
            vec![[0.0, 0.0], [0.01, 0.0], [0.02, 0.0], [0.01, 0.0]],
            vec![600.0; 3],
        ),
    ] {
        let mut source = String::from("G90\n");
        let blocks = points
            .windows(2)
            .zip(&feeds)
            .map(|(pair, &feed)| {
                source.push_str(&format!("G01 U{} V{} F{feed}\n", pair[1][0], pair[1][1]));
                MotionBlock::new(
                    LinearPath::new(
                        axes.position(pair[0]).unwrap(),
                        axes.position(pair[1]).unwrap(),
                    )
                    .unwrap(),
                    FeedRate::millimeters_per_minute(feed).unwrap(),
                )
            })
            .collect::<Vec<_>>();
        let limit =
            AxisKinematicLimit::new(Some(10.0), Some(100.0), Some(100.0), Some(1000.0)).unwrap();
        let kinematics = AxisKinematicLimits::new(axes.clone(), vec![limit; 2]).unwrap();
        let finite = MotionPlanner::new()
            .plan_sequence(
                &blocks,
                &kinematics,
                &SCurveMotionLaw,
                &ForwardBackwardLookAhead,
            )
            .unwrap();
        for cycle in [
            Duration::from_millis(1),
            Duration::from_millis(17),
            finite.duration(),
            finite.duration() * 2,
        ] {
            let program = Arc::new(compile_standard(&["U".into(), "V".into()], &source).unwrap());
            let limits = Limits {
                velocity: 10.0,
                acceleration: 100.0,
                jerk: 1000.0,
                cycle,
            };
            let mut observed = Vec::new();
            run(program, &[0.0, 0.0], limits, |point| {
                observed.push(point.to_vec());
                true
            })
            .unwrap();
            let count = finite.duration().as_nanos().div_ceil(cycle.as_nanos()) as usize;
            assert_eq!(observed.len(), count, "cycle {cycle:?}, source {source}");
            for (index, point) in observed.iter().enumerate() {
                let elapsed = (cycle * (index as u32 + 1)).min(finite.duration());
                let expected = finite.sample_at(elapsed).unwrap();
                for (observed, expected) in point.iter().zip(expected.position().as_slice()) {
                    assert!(
                        (observed - expected).abs() < 1e-11,
                        "at {elapsed:?}: {observed} != {expected}"
                    );
                }
            }
        }
    }
}

/**
 * Long stretches of VM-only preparation must not introduce stationary samples.
 */
#[test]
fn preparation_budgets_do_not_add_logical_cycles() {
    let source = format!(
        "{}G91\nG01 X1 F60\n{}X1\n{}",
        "G90\n".repeat(1000),
        "G91\n".repeat(1000),
        "G90\n".repeat(1000)
    );
    let limits = Limits {
        velocity: 10.0,
        acceleration: 100.0,
        jerk: 1000.0,
        cycle: Duration::from_secs(60),
    };
    let program = Arc::new(compile_standard(&["X".into()], &source).unwrap());
    let mut output = Vec::new();
    run(program, &[0.0], limits, |point| {
        output.push(point.to_vec());
        true
    })
    .unwrap();
    assert_eq!(output, vec![vec![2.0]]);
}

/**
 * Target overflow is a source diagnostic, and never an invalid command.
 */
#[test]
fn finite_incremental_inputs_that_overflow_fail_without_emission() {
    let source = format!("G91\nG01 X{:.0} F60", 1e308);
    let program = Arc::new(compile_standard(&["X".into()], &source).unwrap());
    let limits = Limits {
        velocity: 10.0,
        acceleration: 100.0,
        jerk: 1000.0,
        cycle: Duration::from_millis(1),
    };
    let error = run(program, &[1e308], limits, |_| {
        panic!("invalid command emitted")
    })
    .unwrap_err();
    let boundless_runtime::RuntimeError::Diagnostic(diagnostic) = error else {
        panic!("{error:?}")
    };
    assert_eq!(diagnostic.code, "boundless.gcode.target_resolution");
    assert_eq!(diagnostic.line, 2);
}

/**
 * Compile using an explicitly configured standard dialect.
 */
fn compile_standard(axes: &[String], source: &str) -> Result<Program, Diagnostic> {
    Runtime::new(axes, standard)
        .expect("valid test axes")
        .compile(source)
}
