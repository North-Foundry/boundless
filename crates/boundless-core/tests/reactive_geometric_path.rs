use std::{
    f64::consts::{FRAC_PI_2, PI, TAU},
    time::Duration,
};

use boundless_core::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath, OnlineMotionState,
    Path, PathElement, ReactiveGeometricPath, ReactivePolyline,
};

const PERIOD: Duration = Duration::from_millis(1);

/**
 * Build the Cartesian plane used by the fixtures.
 */
fn space() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap()
}

/**
 * Prepare equal limits on both axes.
 */
fn limits(space: &AxisSpace) -> AxisKinematicLimits {
    let bound = AxisKinematicLimit::new(Some(4.), Some(16.), None, Some(80.)).unwrap();
    AxisKinematicLimits::new(space.clone(), [bound; 2]).unwrap()
}

/**
 * Construct an affine element from its programmed endpoints.
 */
fn line(space: &AxisSpace, start: [f64; 2], end: [f64; 2]) -> LinearPath {
    LinearPath::new(space.position(start).unwrap(), space.position(end).unwrap()).unwrap()
}

/**
 * Construct an arc about the origin in the XY plane.
 */
fn arc(space: &AxisSpace, radius: f64, start: f64, sweep: f64) -> CircularArc {
    CircularArc::new(
        space.position([0., 0.]).unwrap(),
        [0, 1],
        radius,
        start,
        sweep,
    )
    .unwrap()
}

/**
 * Prepare a tangent line, quarter circle and tangent line.
 */
fn mixed(space: &AxisSpace, limits: &AxisKinematicLimits) -> ReactiveGeometricPath {
    let arc = arc(space, 2., 0., FRAC_PI_2);
    let mut start = [0.; 2];
    let mut end = [0.; 2];
    arc.sample(0., &mut start).unwrap();
    arc.sample(1., &mut end).unwrap();
    ReactiveGeometricPath::new(
        [
            PathElement::Line(line(space, [2., -3.], start)),
            PathElement::Arc(arc),
            PathElement::Line(line(space, end, [-3., 2.])),
        ],
        limits,
    )
    .unwrap()
}

/**
 * Compare finite floating point values with an absolute tolerance.
 */
fn close(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "{actual} != {expected}"
    );
}

/**
 * Identify a stationary scalar reference.
 */
fn at_rest(state: OnlineMotionState) -> bool {
    state.velocity == 0. && state.acceleration == 0.
}

/**
 * Drive until a specified knot is reached at rest.
 */
fn reach(path: &mut ReactiveGeometricPath, request: f64, knot: f64) {
    for _ in 0..30_000 {
        let state = path.tick(request, PERIOD).unwrap();
        assert!((0. ..=path.length().value()).contains(&state.position));
        if state.position == knot && at_rest(state) {
            return;
        }
    }
    panic!("failed to reach {knot}: {:?}", path.state());
}

/**
 * Compare all scalar and axis components of two references.
 */
fn compare_state(a: OnlineMotionState, b: OnlineMotionState) {
    close(a.position, b.position, 1e-9);
    close(a.velocity, b.velocity, 1e-9);
    close(a.acceleration, b.acceleration, 1e-9);
}

/**
 * A tangent join still stops when curvature changes.
 */
#[test]
fn tangent_line_arc_line_stops_at_both_curvature_changes() {
    let space = space();
    let mut path = mixed(&space, &limits(&space));
    close(path.length().value(), 6. + PI, 1e-14);
    reach(&mut path, 4., 3.);
    assert_eq!(path.active_element(), 0);
    assert!(path.axes().iter().all(|axis| at_rest(*axis)));
    close(path.axes()[0].position, 2., 1e-14);
    close(path.axes()[1].position, 0., 1e-14);
    let next = path.tick(4., PERIOD).unwrap();
    assert!(next.position > 3. && next.velocity > 0.);
    assert_eq!(path.active_element(), 1);
    reach(&mut path, 4., 3. + PI);
    assert_eq!(path.active_element(), 1);
    assert!(path.axes().iter().all(|axis| at_rest(*axis)));
    let next = path.tick(4., PERIOD).unwrap();
    assert!(next.position > 3. + PI);
    assert_eq!(path.active_element(), 2);
    reach(&mut path, 4., path_length());
    assert_eq!(path.active_element(), 2);
}

/**
 * Return the length of the mixed fixture.
 */
fn path_length() -> f64 {
    6. + PI
}

/**
 * Full turns retain distinct scalar endpoints in both directions.
 */
#[test]
fn arc_line_and_arc_arc_retrace_full_circles_without_wrapping() {
    let space = space();
    let limits = limits(&space);
    let first = arc(&space, 2., 0., TAU);
    let second = arc(&space, 2., 0., -TAU);
    let circle_length = first.length().value();
    let mut path = ReactiveGeometricPath::new(
        [
            PathElement::Arc(first),
            PathElement::Arc(second),
            PathElement::Line(line(&space, [2., 0.], [2., 3.])),
        ],
        &limits,
    )
    .unwrap();
    let start = path.axes().to_vec();
    reach(&mut path, 4., circle_length);
    assert_eq!(path.active_element(), 0);
    assert_eq!(path.axes(), start);
    path.tick(4., PERIOD).unwrap();
    assert_eq!(path.active_element(), 1);
    assert!(path.axes()[1].velocity < 0.);
    reach(&mut path, 4., 2. * circle_length);
    assert_eq!(path.active_element(), 1);
    path.tick(4., PERIOD).unwrap();
    assert_eq!(path.active_element(), 2);
    let total = path.length().value();
    reach(&mut path, 4., total);
    let end = path.state();
    for _ in 0..10 {
        assert_eq!(path.tick(4., PERIOD).unwrap(), end);
    }
    reach(&mut path, -4., 2. * circle_length);
    assert_eq!(path.active_element(), 2);
    path.tick(-4., PERIOD).unwrap();
    assert_eq!(path.active_element(), 1);
    reach(&mut path, -4., circle_length);
    assert_eq!(path.active_element(), 1);
    path.tick(-4., PERIOD).unwrap();
    assert_eq!(path.active_element(), 0);
    reach(&mut path, -4., 0.);
    assert_eq!(path.axes(), start);
    let initial = path.state();
    assert_eq!(path.tick(-4., PERIOD).unwrap(), initial);
    assert!(path.tick(4., PERIOD).unwrap().velocity > 0.);
}

/**
 * Reverse within each geometry and at a stopped junction.
 */
#[test]
fn reversal_inside_line_and_arc_and_at_or_near_junction() {
    let space = space();
    let limits = limits(&space);
    for target in [1., 3. - 0.005, 3. + PI / 2.] {
        let mut path = mixed(&space, &limits);
        for _ in 0..30_000 {
            let state = path.tick(4., PERIOD).unwrap();
            if state.position >= target {
                break;
            }
        }
        let before = path.state();
        assert!(before.position >= target);
        let mut reversed = false;
        for _ in 0..30_000 {
            let state = path.tick(-4., PERIOD).unwrap();
            if state.velocity < 0. {
                reversed = true;
                break;
            }
        }
        assert!(reversed);
        reach(&mut path, -4., 0.);
    }
    let mut path = mixed(&space, &limits);
    reach(&mut path, 4., 3.);
    let state = path.tick(-4., PERIOD).unwrap();
    assert!(state.position < 3. && state.velocity < 0.);
    assert_eq!(path.active_element(), 0);
    assert_eq!(path.axes()[0].velocity, 0.);
}

/**
 * A zero request brakes on the arc and permits a later restart.
 */
#[test]
fn zero_request_stops_inside_arc_then_restarts() {
    let space = space();
    let mut path = mixed(&space, &limits(&space));
    for _ in 0..30_000 {
        let state = path.tick(4., PERIOD).unwrap();
        if state.position > 3. + PI / 3. {
            break;
        }
    }
    assert_eq!(path.active_element(), 1);
    let before = path.state().position;
    for _ in 0..30_000 {
        if at_rest(path.tick(0., PERIOD).unwrap()) {
            break;
        }
    }
    let stopped = path.state();
    assert!(at_rest(stopped) && stopped.position > before && stopped.position < 3. + PI);
    for _ in 0..10 {
        assert_eq!(path.tick(0., PERIOD).unwrap(), stopped);
    }
    assert!(path.tick(4., PERIOD).unwrap().position > stopped.position);
}

/**
 * Check physical derivatives and the acceleration change across a tangent join.
 */
#[test]
fn tangent_transition_has_no_centripetal_acceleration_jump() {
    let space = space();
    let mut path = mixed(&space, &limits(&space));
    let mut previous = path.axes().to_vec();
    let mut saw_knot = false;
    let mut saw_arc = false;
    for _ in 0..30_000 {
        let state = path.tick(4., PERIOD).unwrap();
        let axes = path.axes();
        for (axis, old) in axes.iter().zip(&previous) {
            assert!(axis.velocity.abs() <= 4. + 1e-9);
            assert!(axis.acceleration.abs() <= 16. + 1e-9);
            assert!(
                (axis.acceleration - old.acceleration).abs() <= 80. * PERIOD.as_secs_f64() + 1e-8
            );
            assert!((axis.velocity - old.velocity).abs() <= 16. * PERIOD.as_secs_f64() + 1e-8);
        }
        if state.position == 3. {
            assert!(at_rest(state));
            assert!(axes.iter().all(|axis| at_rest(*axis)));
            assert_eq!(path.active_element(), 0);
            saw_knot = true;
        }
        if path.active_element() == 1 && state.velocity != 0. {
            let angle = (state.position - 3.) / 2.;
            let (sin, cos) = angle.sin_cos();
            let normal = state.velocity.powi(2) / 2.;
            close(axes[0].position, 2. * cos, 1e-10);
            close(axes[1].position, 2. * sin, 1e-10);
            close(axes[0].velocity, -sin * state.velocity, 1e-10);
            close(axes[1].velocity, cos * state.velocity, 1e-10);
            close(
                axes[0].acceleration,
                -sin * state.acceleration - cos * normal,
                1e-9,
            );
            close(
                axes[1].acceleration,
                cos * state.acceleration - sin * normal,
                1e-9,
            );
            saw_arc = true;
        }
        previous.copy_from_slice(axes);
        if saw_arc && state.position > 3.5 {
            break;
        }
    }
    assert!(saw_knot && saw_arc);
}

/**
 * Compare line-only behavior with the established polyline source.
 */
#[test]
fn lines_match_polyline_including_continuous_collinear_crossings() {
    let space = space();
    let limits = limits(&space);
    let points = [[0., 0.], [1., 0.], [3., 0.], [3., 2.], [3., 4.]];
    let lines = || points.windows(2).map(|p| line(&space, p[0], p[1]));
    let mut reference = ReactivePolyline::new(lines(), &limits).unwrap();
    let mut path = ReactiveGeometricPath::new(lines().map(PathElement::Line), &limits).unwrap();
    assert_eq!(path.length(), reference.length());
    let mut crossed = false;
    for tick in 0..15_000 {
        let request = match tick {
            0..=6000 => 4.,
            6001..=12_000 => -4.,
            _ => 1.,
        };
        let expected = reference.tick(request, PERIOD).unwrap();
        let actual = path.tick(request, PERIOD).unwrap();
        compare_state(actual, expected);
        assert_eq!(path.active_element(), reference.active_segment());
        for (&a, &b) in path.axes().iter().zip(reference.axes()) {
            compare_state(a, b);
        }
        crossed |= actual.position > 1. && actual.position < 3. && actual.velocity > 0.;
    }
    assert!(crossed);
}

/**
 * Coincident Cartesian positions have distinct scalar selections.
 */
#[test]
fn self_intersection_is_selected_by_distance() {
    let space = space();
    let limits = limits(&space);
    let points = [[0., 0.], [4., 4.], [0., 4.], [4., 0.]];
    let mut path = ReactiveGeometricPath::new(
        points
            .windows(2)
            .map(|p| PathElement::Line(line(&space, p[0], p[1]))),
        &limits,
    )
    .unwrap();
    let mut crossings = [None; 2];
    for _ in 0..30_000 {
        let state = path.tick(4., PERIOD).unwrap();
        let axes = path.axes();
        if (axes[0].position - 2.).abs() < 0.02 && (axes[1].position - 2.).abs() < 0.02 {
            match path.active_element() {
                0 => crossings[0] = Some(state.position),
                2 => crossings[1] = Some(state.position),
                _ => panic!("unexpected crossing element"),
            }
        }
        if state.position == path.length().value() && at_rest(state) {
            break;
        }
    }
    let [first, second] = crossings.map(|v| v.expect("both crossings visited"));
    assert!(second - first > 9.);
    reach(&mut path, -4., 0.);
}

/**
 * Reject invalid geometry and incompatible coordinate spaces.
 */
#[test]
fn rejects_empty_disconnected_degenerate_and_incompatible_geometry() {
    let space = space();
    let limits = limits(&space);
    assert!(ReactiveGeometricPath::new([], &limits).is_err());
    assert!(
        ReactiveGeometricPath::new(
            [
                PathElement::Line(line(&space, [0., 0.], [1., 0.])),
                PathElement::Arc(arc(&space, 2., 0., FRAC_PI_2)),
            ],
            &limits
        )
        .is_err()
    );
    assert!(
        ReactiveGeometricPath::new(
            [PathElement::Line(line(&space, [0., 0.], [0., 0.])),],
            &limits
        )
        .is_err()
    );
    // The second length cannot be represented in the cumulative coordinate.
    assert!(
        ReactiveGeometricPath::new(
            [
                PathElement::Line(line(&space, [0., 0.], [1e16, 0.])),
                PathElement::Line(line(&space, [1e16, 0.], [1e16, 1e-4])),
            ],
            &limits
        )
        .is_err()
    );
    // Invalid circles must be rejected at their own construction boundary.
    assert!(CircularArc::new(space.position([0., 0.]).unwrap(), [0, 1], 0., 0., PI).is_err());
    assert!(CircularArc::new(space.position([0., 0.]).unwrap(), [0, 1], 1., 0., TAU + 1.).is_err());
    let rotary = AxisSpace::builder()
        .rotary("X")
        .rotary("Y")
        .build()
        .unwrap();
    let other = LinearPath::new(
        rotary.position([0., 0.]).unwrap(),
        rotary.position([1., 0.]).unwrap(),
    )
    .unwrap();
    assert!(ReactiveGeometricPath::new([PathElement::Line(other)], &limits).is_err());
    assert!(CircularArc::new(rotary.position([0., 0.]).unwrap(), [0, 1], 1., 0., PI).is_err());
}

/**
 * Traverse very short elements using varying tick durations.
 */
#[test]
fn very_short_mixed_elements_and_variable_periods() {
    let space = space();
    let limits = limits(&space);
    let r = 1e-6;
    let arc = arc(&space, r, 0., FRAC_PI_2);
    let mut end = [0.; 2];
    arc.sample(1., &mut end).unwrap();
    let mut path = ReactiveGeometricPath::new(
        [
            PathElement::Line(line(&space, [r, -r], [r, 0.])),
            PathElement::Arc(arc),
            PathElement::Line(line(&space, end, [-r, r])),
        ],
        &limits,
    )
    .unwrap();
    let total = path.length().value();
    let periods = [Duration::from_nanos(1), PERIOD, Duration::from_micros(500)];
    for tick in 0..30_000 {
        let state = path.tick(4., periods[tick % periods.len()]).unwrap();
        assert!((0. ..=total).contains(&state.position));
        if state.position == total && at_rest(state) {
            break;
        }
    }
    assert_eq!(path.state().position, total);
    for _ in 0..30_000 {
        let state = path.tick(-4., PERIOD).unwrap();
        if state.position == 0. && at_rest(state) {
            break;
        }
    }
    assert_eq!(path.state().position, 0.);
}

/**
 * Select elements in a long sequence without stopping at collinear knots.
 */
#[test]
fn large_collinear_sequence_keeps_selection_and_continuity() {
    let space = space();
    let limits = limits(&space);
    let n = 10_000;
    let step = 1. / 1024.;
    let elements = (0..n).map(|i| {
        PathElement::Line(line(
            &space,
            [i as f64 * step, 0.],
            [(i + 1) as f64 * step, 0.],
        ))
    });
    let mut path = ReactiveGeometricPath::new(elements, &limits).unwrap();
    assert_eq!(path.length().value(), n as f64 * step);
    let mut crossed_forward = false;
    for _ in 0..30_000 {
        let state = path.tick(4., PERIOD).unwrap();
        let index = path.active_element();
        assert!(index < n);
        assert!(state.position >= index as f64 * step - 1e-12);
        assert!(state.position <= (index + 1) as f64 * step + 1e-12);
        close(path.axes()[0].position, state.position, 1e-10);
        crossed_forward |= index > 100 && state.velocity > 0.;
        if state.position == path.length().value() && at_rest(state) {
            break;
        }
    }
    assert!(crossed_forward);
    assert_eq!(path.state().position, path.length().value());
    reach(&mut path, -4., 0.);
}

/**
 * Invalid requests leave all published state unchanged.
 */
#[test]
fn rejected_ticks_preserve_scalar_axes_and_selection() {
    let space = space();
    let mut path = mixed(&space, &limits(&space));
    reach(&mut path, 4., 3.);
    let state = path.state();
    let axes = path.axes().to_vec();
    let element = path.active_element();
    for (request, period) in [
        (f64::NAN, PERIOD),
        (f64::INFINITY, PERIOD),
        (4., Duration::ZERO),
    ] {
        assert!(path.tick(request, period).is_err());
        assert_eq!(path.state(), state);
        assert_eq!(path.axes(), axes);
        assert_eq!(path.active_element(), element);
    }
}

/**
 * A very long full turn must not hide a short first leg in the next block,
 * even when that block as a whole remains distinguishable.
 */
#[test]
fn every_global_knot_must_remain_distinct() {
    let xy = space();
    let circle =
        CircularArc::new(xy.position([-1e16, 0.]).unwrap(), [0, 1], 1e16, 0., TAU).unwrap();
    let elements = [
        PathElement::Arc(circle),
        PathElement::Line(line(&xy, [0., 0.], [0., 1.])),
        PathElement::Line(line(&xy, [0., 1.], [0., 101.])),
    ];
    assert!(matches!(
        ReactiveGeometricPath::new(elements, &limits(&xy)),
        Err(boundless_core::ReactivePathError::Sequence(
            boundless_core::CursorError::CumulativeOrderingLost
        ))
    ));
}

/** An interior stop must not round to the end after a long preceding block. */
#[test]
fn interior_stop_after_large_offset_is_not_the_endpoint() {
    let xy = space();
    let bound = AxisKinematicLimit::new(Some(1e18), Some(1e18), None, Some(1e18)).unwrap();
    let limits = AxisKinematicLimits::new(xy.clone(), [bound; 2]).unwrap();
    let arc = CircularArc::new(xy.position([-4., 0.]).unwrap(), [0, 1], 4., 0., FRAC_PI_2).unwrap();
    let mut path = ReactiveGeometricPath::new(
        [
            PathElement::Line(line(&xy, [-(2_f64.powi(53)), 0.], [0., 0.])),
            PathElement::Arc(arc),
        ],
        &limits,
    )
    .unwrap();
    let first = path.tick(1e17, Duration::from_secs(1)).unwrap();
    assert!(at_rest(first));
    let interior = path.tick(1., Duration::from_millis(5500)).unwrap();
    assert!(interior.velocity > 0.);
    let stopped = path.tick(0., Duration::from_secs(1)).unwrap();
    assert!(at_rest(stopped));
    assert_eq!(path.active_element(), 1);
    assert!(stopped.position < path.length().value());
    assert_eq!(path.state(), stopped);
    let end = path.tick(1., Duration::from_secs(2)).unwrap();
    assert!(at_rest(end));
    assert_eq!(end.position, path.length().value());
}

/**
 * Reverse on the tick after entering the arc. Reach the original knot
 * from the curved side before returning to the preceding line.
 */
#[test]
fn reversal_after_entry_retraces_the_first_arc_step() {
    let xy = space();
    let mut path = mixed(&xy, &limits(&xy));
    reach(&mut path, 4., 3.);
    let at_join = path.axes().to_vec();
    let first = path.tick(4., PERIOD).unwrap();
    assert!(first.position > 3. && first.velocity > 0.);
    assert_eq!(path.active_element(), 1);
    reach(&mut path, -4., 3.);
    assert_eq!(path.active_element(), 1);
    assert_eq!(path.axes(), at_join);
    assert!(path.tick(-4., PERIOD).unwrap().velocity < 0.);
    assert_eq!(path.active_element(), 0);
}

/**
 * A slow Z axis limits only the second arc. Both arcs share Y at the
 * transition, and neither may disturb the inactive coordinate.
 */
#[test]
fn different_planes_apply_their_own_limits_after_rest() {
    let xyz = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let xy = CircularArc::new(
        xyz.position([0., 0., 1.]).unwrap(),
        [0, 1],
        2.,
        0.,
        FRAC_PI_2,
    )
    .unwrap();
    let yz = CircularArc::new(
        xyz.position([0., 1., 1.]).unwrap(),
        [1, 2],
        1.,
        0.,
        -FRAC_PI_2,
    )
    .unwrap();
    let bounds = [4., 4., 0.25]
        .map(|speed| AxisKinematicLimit::new(Some(speed), Some(16.), None, Some(80.)).unwrap());
    let limits = AxisKinematicLimits::new(xyz, bounds).unwrap();
    let mut path =
        ReactiveGeometricPath::new([PathElement::Arc(xy), PathElement::Arc(yz)], &limits).unwrap();
    let mut peaks = [0_f64; 2];
    let mut stopped = false;
    for _ in 0..12_000 {
        let state = path.tick(4., PERIOD).unwrap();
        let index = path.active_element();
        peaks[index] = peaks[index].max(state.velocity);
        if index == 0 {
            assert_eq!(path.axes()[2].position, 1.);
            stopped |= state.position == PI && at_rest(state);
        } else {
            assert!(stopped);
            assert_eq!(path.axes()[0].position, 0.);
            assert!(path.axes()[2].velocity.abs() <= 0.25);
        }
    }
    assert!(peaks[0] > 1. && peaks[1] > 0.24 && peaks[1] <= 0.25);
    assert_eq!(path.state().position, path.length().value());
    reach(&mut path, -4., 0.);
}

/**
 * Include returning lines and a later full turn even though the complete
 * program has zero net displacement. Leave stationary coordinates free.
 */
#[test]
fn moving_axes_cover_all_elements_in_space_order() {
    let space = AxisSpace::builder()
        .linear("Y")
        .linear("W")
        .linear("Z")
        .linear("X")
        .build()
        .unwrap();
    let point = |x| space.position([1., 0., 0., x]).unwrap();
    let elements = [
        PathElement::Line(LinearPath::new(point(0.), point(1.)).unwrap()),
        PathElement::Line(LinearPath::new(point(1.), point(0.)).unwrap()),
        PathElement::Arc(
            CircularArc::new(space.position([0.; 4]).unwrap(), [0, 2], 1., 0., TAU).unwrap(),
        ),
    ];
    let limit = AxisKinematicLimit::new(Some(4.), Some(16.), None, Some(80.)).unwrap();
    let limits = AxisKinematicLimits::new(space, [limit; 4]).unwrap();
    let mut path = ReactiveGeometricPath::new(elements, &limits).unwrap();
    for _ in 0..4 {
        assert_eq!(path.moving_axes(), [0, 2, 3]);
        path.tick(2., Duration::from_secs(10)).unwrap();
    }
    assert_eq!(path.state().position, path.length().value());
}
