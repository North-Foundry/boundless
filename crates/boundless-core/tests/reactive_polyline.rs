use std::time::Duration;

use boundless_core::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CursorError, LinearPath, OnlineMotionError,
    OnlineMotionState, ReactivePathError, ReactivePolyline,
};

const PERIOD: Duration = Duration::from_millis(1);

fn limit(velocity: f64, acceleration: f64, jerk: f64) -> AxisKinematicLimit {
    AxisKinematicLimit::new(
        Some(velocity),
        Some(acceleration),
        Some(acceleration),
        Some(jerk),
    )
    .unwrap()
}

fn space2() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap()
}

fn line(space: &AxisSpace, start: [f64; 2], end: [f64; 2]) -> LinearPath {
    LinearPath::new(space.position(start).unwrap(), space.position(end).unwrap()).unwrap()
}

fn limits(space: AxisSpace, entries: [AxisKinematicLimit; 2]) -> AxisKinematicLimits {
    AxisKinematicLimits::new(space, entries).unwrap()
}

fn polyline(points: &[[f64; 2]], limits: &AxisKinematicLimits) -> ReactivePolyline {
    let space = limits.axis_space().clone();
    let segments = points.windows(2).map(|pair| line(&space, pair[0], pair[1]));
    ReactivePolyline::new(segments, limits).unwrap()
}

fn close(left: f64, right: f64, tolerance: f64) {
    assert!(
        (left - right).abs() <= tolerance,
        "{left} != {right} within {tolerance}"
    );
}

#[test]
fn l_shape_stops_at_corner_and_returns() {
    let space = space2();
    let limits = limits(space.clone(), [limit(4.0, 16.0, 80.0); 2]);
    let mut motion = polyline(&[[0., 0.], [3., 0.], [3., 4.]], &limits);
    assert_eq!(motion.length().value(), 7.0);
    assert_eq!(motion.state().position, 0.0);
    let corner = 3.0;
    let mut arrived = false;
    for tick in 0..20_000 {
        let old = motion.state();
        let state = motion.tick(4.0, PERIOD).unwrap();
        let axes = motion.axes();
        if state.position == corner && state.velocity == 0.0 && state.acceleration == 0.0 {
            assert_eq!(motion.active_segment(), 0);
            assert_eq!(axes[0].position, 3.0);
            assert_eq!(axes[1].position, 0.0);
            arrived = true;
            let next = motion.tick(4.0, PERIOD).unwrap();
            assert_eq!(motion.active_segment(), 1);
            assert!(next.velocity > 0.0 && next.position > corner);
            assert_eq!(motion.axes()[0].position, 3.0);
            assert_eq!(motion.axes()[0].velocity, 0.0);
            assert_eq!(motion.axes()[0].acceleration, 0.0);
            assert!(motion.axes()[1].position >= 0.0 && motion.axes()[1].velocity > 0.0);
            break;
        }
        assert!(tick < 19_999, "never reached the corner");
        if state.position < corner {
            assert_eq!(motion.active_segment(), 0);
            close(axes[0].position, state.position, 1e-11);
            assert_eq!(axes[1].position, 0.0);
        }
        assert!(state.position >= old.position);
    }
    assert!(arrived);
    let mut reached_end = false;
    for _ in 0..20_000 {
        let state = motion.tick(4.0, PERIOD).unwrap();
        if state.position == 7.0 && state.velocity == 0.0 && state.acceleration == 0.0 {
            assert_eq!(motion.axes()[0].position, 3.0);
            assert_eq!(motion.axes()[1].position, 4.0);
            reached_end = true;
            break;
        }
    }
    assert!(reached_end);
    // Execution remains live and outward requests stay at rest at the end.
    for _ in 0..10 {
        assert_eq!(motion.tick(20.0, PERIOD).unwrap().position, 7.0);
    }
    let mut reached_corner_back = false;
    for _ in 0..20_000 {
        let state = motion.tick(-20.0, PERIOD).unwrap();
        if state.position == 3.0 && state.velocity == 0.0 && state.acceleration == 0.0 {
            assert_eq!(motion.axes()[1].position, 0.0);
            assert_eq!(motion.axes()[0].position, 3.0);
            reached_corner_back = true;
            let next = motion.tick(-20.0, PERIOD).unwrap();
            assert!(next.position < 3.0 && next.velocity < 0.0);
            assert_eq!(motion.active_segment(), 0);
            assert_eq!(motion.axes()[1].position, 0.0);
            assert_eq!(motion.axes()[1].velocity, 0.0);
            break;
        }
    }
    assert!(reached_corner_back);
    let mut reached_start = false;
    for _ in 0..20_000 {
        let state = motion.tick(-20.0, PERIOD).unwrap();
        if state.position == 0.0 && state.velocity == 0.0 && state.acceleration == 0.0 {
            assert_eq!(motion.axes()[0].position, 0.0);
            assert_eq!(motion.axes()[1].position, 0.0);
            reached_start = true;
            break;
        }
    }
    assert!(reached_start);
    for _ in 0..10 {
        assert_eq!(motion.tick(-20.0, PERIOD).unwrap().position, 0.0);
    }
}

/** Check geometry, axis synchronization and all derivatives against the
 * originally programmed segments, independently of scalar tracker internals. */
fn check_reference(
    motion: &ReactivePolyline,
    points: &[[f64; 2]],
    bounds: [(f64, f64, f64); 2],
    dt: Duration,
    previous: &mut Option<[OnlineMotionState; 2]>,
) {
    let state = motion.state();
    let axes = motion.axes();
    assert_eq!(axes.len(), 2);
    let mut cumulative = vec![0.0];
    for pair in points.windows(2) {
        cumulative.push(
            cumulative.last().unwrap() + (pair[1][0] - pair[0][0]).hypot(pair[1][1] - pair[0][1]),
        );
    }
    assert!(state.position >= 0.0 && state.position <= *cumulative.last().unwrap());
    let segment = motion.active_segment();
    let pair = [points[segment], points[segment + 1]];
    let length = cumulative[segment + 1] - cumulative[segment];
    let direction = [
        (pair[1][0] - pair[0][0]) / length,
        (pair[1][1] - pair[0][1]) / length,
    ];
    let progress = if state.position == cumulative[segment + 1] {
        1.0
    } else if state.position == cumulative[segment] {
        0.0
    } else {
        (state.position - cumulative[segment]) / length
    };
    close(progress.clamp(0.0, 1.0), progress, 1e-10);
    for axis in 0..2 {
        let expected_position = (pair[1][axis] - pair[0][axis]).mul_add(progress, pair[0][axis]);
        let tolerance = 1e-8 * (1.0 + length + pair[1][axis].abs());
        close(axes[axis].position, expected_position, tolerance);
        close(
            axes[axis].velocity,
            direction[axis] * state.velocity,
            tolerance,
        );
        close(
            axes[axis].acceleration,
            direction[axis] * state.acceleration,
            tolerance,
        );
        let (v, a, j) = bounds[axis];
        assert!(axes[axis].velocity.abs() <= v + 1e-8);
        assert!(axes[axis].acceleration.abs() <= a + 1e-7);
        if let Some(old_axes) = previous.as_mut() {
            let seconds = dt.as_secs_f64();
            let acceleration_tolerance = 1e-7 * (1.0 + a + v / seconds.min(1.0));
            let acceleration_rate =
                (axes[axis].acceleration - old_axes[axis].acceleration).abs() / seconds;
            assert!(
                acceleration_rate <= j + 1e-5 * (1.0 + j),
                "axis {axis} jerk {acceleration_rate} exceeds {j}"
            );
            let acceleration = (axes[axis].velocity - old_axes[axis].velocity).abs() / seconds;
            assert!(acceleration <= a + acceleration_tolerance);
            old_axes[axis] = axes[axis];
        }
    }
    if previous.is_none() {
        *previous = Some([axes[0], axes[1]]);
    }
}

fn run_checked(
    motion: &mut ReactivePolyline,
    points: &[[f64; 2]],
    bounds: [(f64, f64, f64); 2],
    request: impl Fn(usize) -> f64,
    dt: impl Fn(usize) -> Duration,
    mut stop: impl FnMut(usize, OnlineMotionState) -> bool,
    limit: usize,
) -> usize {
    let mut previous = None;
    for tick in 0..limit {
        let dt = dt(tick);
        motion.tick(request(tick), dt).unwrap();
        check_reference(motion, points, bounds, dt, &mut previous);
        let state = motion.state();
        if stop(tick, state) {
            return tick + 1;
        }
    }
    panic!("condition not reached in {limit} ticks");
}

#[test]
fn reversal_inside_segment_and_at_junction() {
    let points = [[0., 0.], [4., 0.], [4., 4.]];
    let space = space2();
    let bounds = [(4., 16., 80.); 2];
    let limits = limits(space, bounds.map(|(v, a, j)| limit(v, a, j)));
    let mut motion = polyline(&points, &limits);
    let request = |tick| if tick < 120 { 4.0 } else { -4.0 };
    run_checked(
        &mut motion,
        &points,
        bounds,
        request,
        |_| PERIOD,
        |tick, state| tick >= 120 && state.velocity < 0.0,
        1000,
    );
    let turning = motion.state();
    assert!(turning.position > 0.0 && turning.position < 4.0);
    assert_eq!(motion.active_segment(), 0);
    assert_eq!(motion.axes()[1].position, 0.0);
    let mut saw_positive_acceleration = false;
    let mut previous = None;
    for _ in 0..1000 {
        motion.tick(-4.0, PERIOD).unwrap();
        check_reference(&motion, &points, bounds, PERIOD, &mut previous);
        if motion.state().acceleration > 0.0 && motion.state().velocity < 0.0 {
            saw_positive_acceleration = true;
        }
        if motion.state().position == 0.0 {
            break;
        }
    }
    assert!(
        saw_positive_acceleration,
        "braking precedes reverse acceleration"
    );
    assert_eq!(motion.state().position, 0.0);

    // Arrive at the corner, then reverse on the following request.
    let mut motion = polyline(&points, &limits);
    run_checked(
        &mut motion,
        &points,
        bounds,
        |_| 4.0,
        |_| PERIOD,
        |_, s| s.position == 4.0 && s.velocity == 0.0 && s.acceleration == 0.0,
        3000,
    );
    let mut previous = None;
    motion.tick(-4.0, PERIOD).unwrap();
    check_reference(&motion, &points, bounds, PERIOD, &mut previous);
    let state = motion.state();
    assert!(state.position < 4.0 && state.velocity < 0.0);
    assert_eq!(motion.active_segment(), 0);
    assert_eq!(motion.axes()[1].position, 0.0);
    assert_eq!(motion.axes()[1].velocity, 0.0);
}

#[test]
fn collinear_segments_cross_without_stopping_and_keep_original_selection() {
    let points = [[0., 0.], [1., 0.], [3., 0.]];
    let space = space2();
    let bounds = [(2., 8., 32.); 2];
    let limits = limits(space, bounds.map(|(v, a, j)| limit(v, a, j)));
    let mut motion = polyline(&points, &limits);
    let mut crossed = [false, false];
    let mut previous = None;
    let mut old_position = 0.0;
    for _ in 0..5000 {
        motion.tick(10.0, PERIOD).unwrap();
        check_reference(&motion, &points, bounds, PERIOD, &mut previous);
        let s = motion.state().position;
        assert!(s >= old_position);
        if old_position < 1.0 && s >= 1.0 && motion.state().velocity > 0.0 {
            assert!(motion.state().velocity > 0.0);
            crossed[0] = true;
        }
        if s == 1.0 && motion.state().velocity > 0.0 {
            assert_eq!(motion.active_segment(), 1);
        }
        if s > 1.0 && s < 3.0 {
            assert_eq!(motion.active_segment(), 1);
            crossed[1] = true;
        } else if s < 1.0 {
            assert_eq!(motion.active_segment(), 0);
        }
        old_position = s;
        if s == 3.0 && motion.state().velocity == 0.0 && motion.state().acceleration == 0.0 {
            break;
        }
    }
    assert_eq!(old_position, 3.0);
    assert_eq!(crossed, [true, true]);
    assert_eq!(motion.state().velocity, 0.0);

    // A backward crossing selects the incoming original segment at the vertex.
    let mut selected_backward = false;
    let mut previous = None;
    old_position = 3.0;
    for _ in 0..5000 {
        motion.tick(-10.0, PERIOD).unwrap();
        check_reference(&motion, &points, bounds, PERIOD, &mut previous);
        let s = motion.state().position;
        if s < 3.0 && s > 1.0 {
            assert_eq!(motion.active_segment(), 1);
            selected_backward = true;
        } else if s < 1.0 {
            assert_eq!(motion.active_segment(), 0);
        }
        assert!(s <= old_position);
        old_position = s;
        if s == 0.0 && motion.state().velocity == 0.0 {
            break;
        }
    }
    assert!(selected_backward);
    assert_eq!(old_position, 0.0);
}

#[test]
fn nonuniform_axis_limits_bind_each_segment_in_both_directions() {
    let points = [[0., 0.], [6., 8.], [6., 2.]];
    let space = space2();
    let bounds = [(6., 24., 240.), (3., 8., 40.)];
    let limits = limits(
        space,
        [
            limit(bounds[0].0, bounds[0].1, bounds[0].2),
            limit(bounds[1].0, bounds[1].1, bounds[1].2),
        ],
    );
    let mut motion = polyline(&points, &limits);
    let mut previous = None;
    let mut fastest = [0_f64; 2];
    for _ in 0..10_000 {
        motion.tick(100.0, PERIOD).unwrap();
        check_reference(&motion, &points, bounds, PERIOD, &mut previous);
        let state = motion.state();
        let segment = motion.active_segment();
        fastest[segment] = fastest[segment].max(state.velocity.abs());
        if state.position == motion.length().value()
            && state.velocity == 0.0
            && state.acceleration == 0.0
        {
            break;
        }
    }
    assert_eq!(motion.state().position, motion.length().value());
    // Diagonal projection: min(6 / .6, 3 / .8) = 3.75.
    close(fastest[0], 3.75, 1e-9);
    // The downward axis uses its own velocity cap.
    close(fastest[1], 3.0, 1e-9);
    assert_eq!(motion.axes()[0].position, 6.0);
    assert_eq!(motion.axes()[1].position, 2.0);

    let mut previous = None;
    let mut reverse_fastest = [0_f64; 2];
    for _ in 0..10_000 {
        motion.tick(-100.0, PERIOD).unwrap();
        check_reference(&motion, &points, bounds, PERIOD, &mut previous);
        let state = motion.state();
        let segment = motion.active_segment();
        reverse_fastest[segment] = reverse_fastest[segment].max(state.velocity.abs());
        if state.position == 0.0 && state.velocity == 0.0 && state.acceleration == 0.0 {
            break;
        }
    }
    assert_eq!(motion.state().position, 0.0);
    close(reverse_fastest[0], 3.75, 1e-9);
    close(reverse_fastest[1], 3.0, 1e-9);
    assert_eq!(motion.axes()[0].position, 0.0);
    assert_eq!(motion.axes()[1].position, 0.0);
}

#[test]
fn zero_request_stops_inside_and_next_request_departs() {
    let points = [[0., 0.], [6., 0.], [6., 4.]];
    let space = space2();
    let bounds = [(4., 20., 120.); 2];
    let limits = limits(space, bounds.map(|(v, a, j)| limit(v, a, j)));
    let mut motion = polyline(&points, &limits);
    let mut previous = None;
    let mut tick = 0;
    while motion.state().position <= 1.5 {
        motion.tick(10.0, PERIOD).unwrap();
        check_reference(&motion, &points, bounds, PERIOD, &mut previous);
        tick += 1;
        assert!(tick < 2000);
    }
    let mut previous = None;
    for _ in 0..2000 {
        motion.tick(0.0, PERIOD).unwrap();
        check_reference(&motion, &points, bounds, PERIOD, &mut previous);
        if motion.state().velocity == 0.0 && motion.state().acceleration == 0.0 {
            break;
        }
    }
    let stopped = motion.state();
    assert_eq!(stopped.velocity, 0.0);
    assert_eq!(stopped.acceleration, 0.0);
    assert!(stopped.position > 1.5 && stopped.position < 6.0);
    assert_eq!(motion.active_segment(), 0);
    for _ in 0..20 {
        assert_eq!(motion.tick(0.0, PERIOD).unwrap(), stopped);
        assert_eq!(motion.axes()[1].position, 0.0);
    }
    let mut previous = None;
    motion.tick(-10.0, PERIOD).unwrap();
    check_reference(&motion, &points, bounds, PERIOD, &mut previous);
    assert!(motion.state().position < stopped.position);
    assert!(motion.state().velocity < 0.0);
}

#[test]
fn self_intersection_uses_scalar_coordinate_not_coincident_position() {
    let points = [[0., 0.], [4., 4.], [0., 4.], [4., 0.]];
    let space = space2();
    let bounds = [(8., 32., 160.); 2];
    let limits = limits(space, bounds.map(|(v, a, j)| limit(v, a, j)));
    let mut motion = polyline(&points, &limits);
    let mut previous = None;
    let mut forward = [None; 2];
    for _ in 0..10_000 {
        motion.tick(8.0, PERIOD).unwrap();
        check_reference(&motion, &points, bounds, PERIOD, &mut previous);
        let [x, y] = [motion.axes()[0].position, motion.axes()[1].position];
        if (x - 2.0).abs() < 0.05 && (y - 2.0).abs() < 0.05 {
            let segment = motion.active_segment();
            if segment == 0 {
                forward[0] = Some(motion.state().position);
            } else if segment == 2 {
                forward[1] = Some(motion.state().position);
            }
        }
        let state = motion.state();
        if state.position == motion.length().value()
            && state.velocity == 0.0
            && state.acceleration == 0.0
        {
            break;
        }
    }
    let first_crossing = forward[0].expect("first diagonal reaches its midpoint");
    let second_crossing = forward[1].expect("third segment crosses the first diagonal");
    assert!(second_crossing - first_crossing > 9.0);
    close(first_crossing, 2.0_f64.sqrt() * 2.0, 0.1);
    close(second_crossing, 4.0 + 6.0 * 2.0_f64.sqrt(), 0.1);

    let mut previous = None;
    let mut backward = [false; 2];
    for _ in 0..10_000 {
        motion.tick(-8.0, PERIOD).unwrap();
        check_reference(&motion, &points, bounds, PERIOD, &mut previous);
        let [x, y] = [motion.axes()[0].position, motion.axes()[1].position];
        if (x - 2.0).abs() < 0.05 && (y - 2.0).abs() < 0.05 {
            let segment = motion.active_segment();
            if segment == 0 || segment == 2 {
                backward[if segment == 2 { 0 } else { 1 }] = true;
            }
        }
        let state = motion.state();
        if state.position == 0.0 && state.velocity == 0.0 && state.acceleration == 0.0 {
            break;
        }
    }
    assert_eq!(backward, [true, true]);
}

#[test]
fn very_short_segments_accept_variable_timesteps() {
    let tiny = 1e-6;
    let points = [[0., 0.], [tiny, 0.], [tiny, tiny], [2. * tiny, tiny]];
    let space = space2();
    let bounds = [(1e-2, 1., 100.); 2];
    let limits = limits(space, bounds.map(|(v, a, j)| limit(v, a, j)));
    let mut motion = polyline(&points, &limits);
    let durations = [1_u64, 500_000, 1_000_000, 250_000, 4_000_000];
    let dt = |tick: usize| Duration::from_nanos(durations[tick % durations.len()]);
    let mut previous = None;
    let total = motion.length().value();
    let mut old_position = 0.0;
    let mut reached = false;
    for tick in 0..20_000 {
        motion.tick(10.0, dt(tick)).unwrap();
        check_reference(&motion, &points, bounds, dt(tick), &mut previous);
        let state = motion.state();
        assert!(state.position >= old_position);
        assert!(state.position <= total);
        old_position = state.position;
        if state.position == total && state.velocity == 0.0 && state.acceleration == 0.0 {
            reached = true;
            break;
        }
    }
    assert!(reached);
    assert_eq!(motion.axes()[0].position, 2. * tiny);
    assert_eq!(motion.axes()[1].position, tiny);
    let mut previous = None;
    old_position = total;
    let mut returned = false;
    for tick in 0..20_000 {
        motion.tick(-10.0, dt(tick)).unwrap();
        check_reference(&motion, &points, bounds, dt(tick), &mut previous);
        let state = motion.state();
        assert!(state.position <= old_position);
        old_position = state.position;
        if state.position == 0.0 && state.velocity == 0.0 && state.acceleration == 0.0 {
            returned = true;
            break;
        }
    }
    assert!(returned);
    assert_eq!(motion.axes()[0].position, 0.0);
    assert_eq!(motion.axes()[1].position, 0.0);
}

#[test]
fn invalid_sequences_and_missing_constraints_are_rejected() {
    let space = space2();
    let complete = limits(space.clone(), [limit(1., 1., 1.); 2]);
    let empty: Vec<LinearPath> = Vec::new();
    assert!(matches!(
        ReactivePolyline::new(empty, &complete),
        Err(ReactivePathError::Sequence(CursorError::EmptyTrajectory))
    ));
    assert!(matches!(
        ReactivePolyline::new(
            [
                line(&space, [0., 0.], [1., 0.]),
                line(&space, [2., 0.], [2., 1.]),
            ],
            &complete,
        ),
        Err(ReactivePathError::Sequence(
            CursorError::DisconnectedSegments
        ))
    ));
    assert!(matches!(
        ReactivePolyline::new([line(&space, [0., 0.], [0., 0.])], &complete),
        Err(ReactivePathError::Sequence(CursorError::ZeroLengthSegment))
    ));
    let three = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let foreign = LinearPath::new(
        three.position([0., 0., 0.]).unwrap(),
        three.position([1., 0., 0.]).unwrap(),
    )
    .unwrap();
    assert!(matches!(
        ReactivePolyline::new([line(&space, [0., 0.], [1., 0.]), foreign], &complete),
        Err(ReactivePathError::Sequence(
            CursorError::IncompatibleAxisSpace
        ))
    ));
    let reordered = AxisSpace::builder()
        .linear("Y")
        .linear("X")
        .build()
        .unwrap();
    let swapped = LinearPath::new(
        reordered.position([0., 0.]).unwrap(),
        reordered.position([1., 0.]).unwrap(),
    )
    .unwrap();
    assert!(ReactivePolyline::new([swapped], &complete).is_err());
    let missing_y = AxisKinematicLimits::new(
        space.clone(),
        [limit(1., 1., 1.), AxisKinematicLimit::default()],
    )
    .unwrap();
    assert!(matches!(
        ReactivePolyline::new([line(&space, [0., 0.], [1., 1.])], &missing_y),
        Err(ReactivePathError::Tracking(
            OnlineMotionError::MissingLimits
        ))
    ));
    let huge = LinearPath::new(
        space.position([-f64::MAX, 0.]).unwrap(),
        space.position([f64::MAX, 0.]).unwrap(),
    )
    .unwrap();
    assert!(ReactivePolyline::new([huge], &complete).is_err());
    for y in [1., 2.] {
        let segments = [
            line(&space, [0., 0.], [1e16, 0.]),
            line(&space, [1e16, 0.], [1e16, y]),
        ];
        assert!(matches!(
            ReactivePolyline::new(segments, &complete),
            Err(ReactivePathError::Sequence(
                CursorError::CumulativeOrderingLost
            ))
        ));
    }
}

#[test]
fn long_ticks_stop_at_each_turn_and_rejected_ticks_preserve_the_boundary() {
    let limits = limits(space2(), [limit(4., 16., 80.); 2]);
    let points = [[0., 0.], [1., 0.], [0., 0.], [0., 1.]];
    let mut path = polyline(&points, &limits);
    let dt = Duration::from_secs(10);
    for (request, index, position) in [
        (1., 0, 1.),
        (1., 1, 2.),
        (1., 2, 3.),
        (1., 2, 3.),
        (-1., 2, 2.),
        (-1., 1, 1.),
        (-1., 0, 0.),
        (-1., 0, 0.),
    ] {
        let state = path.tick(request, dt).unwrap();
        assert_eq!(
            (state.position, state.velocity, state.acceleration),
            (position, 0., 0.)
        );
        assert_eq!(path.active_segment(), index);
        let axes = path.axes().to_vec();
        assert!(path.tick(request, Duration::ZERO).is_err());
        assert!(path.tick(f64::NAN, dt).is_err());
        assert_eq!(path.tick(0., dt).unwrap(), state);
        assert_eq!(path.axes(), axes);
        assert_eq!(path.active_segment(), index);
    }
}

#[test]
fn exact_collinear_knot_selects_the_segment_in_the_direction_of_travel() {
    let limits = limits(space2(), [limit(1., 2., 4.); 2]);
    let mut path = polyline(&[[0., 0.], [1., 0.], [2., 0.]], &limits);
    // One second to reach cruise over 0.5 units, then another 0.5 at cruise.
    let dt = Duration::from_millis(1500);
    for (request, index) in [(1., 1), (-1., 0)] {
        let state = path.tick(request, dt).unwrap();
        assert_eq!(
            (state.position, state.velocity, state.acceleration),
            (1., request, 0.)
        );
        assert_eq!(path.active_segment(), index);
        assert_eq!(path.axes()[0], state);
        path.tick(request, Duration::from_secs(3)).unwrap();
    }
}

#[test]
fn short_leg_after_long_run_uses_local_braking_distance() {
    let far = 1e12;
    let short = 0.001;
    let limits = limits(
        space2(),
        [limit(far, 2. * far, 4. * far), limit(1., 2., 4.)],
    );
    let mut path = polyline(&[[0., 0.], [far, 0.], [far, short]], &limits);
    assert_eq!(
        path.tick(far, Duration::from_secs(4)).unwrap().position,
        far
    );
    let mut reference = boundless_core::ReactiveLinearPath::new(
        line(limits.axis_space(), [far, 0.], [far, short]),
        &limits,
    )
    .unwrap();
    for _ in 0..500 {
        let state = path.tick(1., PERIOD).unwrap();
        reference.tick(1., PERIOD).unwrap();
        assert_eq!(path.axes(), reference.axes());
        assert_eq!(state, path.state());
        assert_eq!(path.active_segment(), 1);
    }
    assert_eq!(path.axes()[1].position, short);
    assert_eq!(path.state().velocity, 0.);
}

/**
 * Cumulative rounding must not certify a stopped but unfinished last run.
 */
#[test]
fn translated_rest_is_distinct_from_the_terminal_knot() {
    let offset = 2_f64.powi(50);
    let bounds = limits(
        space2(),
        [limit(offset, offset, offset), limit(1., 10., 100.)],
    );
    let mut path = polyline(&[[0., 0.], [offset, 0.], [offset, 1.]], &bounds);
    let second = Duration::from_secs(1);
    let corner = path.tick(offset, second * 10).unwrap();
    assert_eq!(corner.position, offset);
    path.tick(0.95, second).unwrap();
    let rest = path.tick(0., second).unwrap();
    assert_eq!((rest.velocity, rest.acceleration), (0., 0.));
    close(path.axes()[1].position, 0.95, 1e-12);
    assert!(rest.position < path.length().value());
    assert_eq!(rest, path.state());
    let end = path.tick(1., second).unwrap();
    assert_eq!(end.position, path.length().value());
    assert_eq!(path.axes()[1].position, 1.);
}
