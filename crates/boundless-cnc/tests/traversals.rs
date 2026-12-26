//! Public extension examples for independently ordered and compound traversals.

use boundless_cnc::{
    Axis, AxisOwnership, Bus, Configuration, Controller, CycleScheduler, DriveFault, Feedback,
    Limits, MotionConfig, ProcessInputs, SchedulingError, SchedulingStatus, Setpoint,
};
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath, PathElement,
    TraversalConfig, TraversalItem, TraversalOutcome, TraversalPath, TraversalSequence,
};
use boundless_sim::VirtualBus;
use crossbeam_channel::{Sender, bounded};
use std::{
    f64::consts::{FRAC_PI_2, PI},
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

const TIMEOUT: Duration = Duration::from_secs(10);
const EPS: f64 = 1e-8;
const TRACE_CAPACITY: usize = 65_536;

/**
 * Advance logical time one exchange at a time without relying on wall clock pacing.
 */
struct Scheduler;

impl CycleScheduler for Scheduler {
    /**
     * Accept the logical cycle period for this test scheduler.
     */
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "test",
            fallback: None,
        })
    }

    /**
     * Yield between exchanges so the controller can publish observations.
     */
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        thread::sleep(Duration::from_micros(100));
        Ok(())
    }
}

/**
 * A sample in SDK coordinate order (X, Y), independent of machine axis order.
 */
type Point = [f64; 2];

/**
 * Follow the virtual drives and optionally reverse once on the mixed path.
 */
struct RecordingBus {
    inner: VirtualBus,
    trace: Sender<[Setpoint; 2]>,
    trace_overflow: Arc<AtomicBool>,
    recording: Arc<AtomicBool>,
    reverse_on_arc: bool,
    direction: i8,
    was_away: bool,
    home_delay: usize,
}

impl Bus for RecordingBus {
    /**
     * Initialize the virtual drives in machine order.
     */
    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.inner.initialize(axes, cycle, feedback)
    }

    /**
     * Forward exchanges without process inputs to the virtual drives.
     */
    fn layout(&self) -> boundless_sdk::hal::ProcessLayout {
        boundless_sdk::hal::ProcessLayout {
            inputs: boundless_sdk::hal::Channels {
                numeric: 4,
                ..Default::default()
            },
            ..Default::default()
        }
    }

    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &boundless_sdk::hal::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut ProcessInputs,
    ) -> Result<(), DriveFault> {
        self.inner.exchange(commands, outputs, feedback, inputs)?;
        // The machine order is Y, X. Demand changes are based on the actual
        // exchanged position, and take effect on the following exchange.
        let [y, x]: [Setpoint; 2] = commands.try_into().unwrap();
        let home = [x, y].iter().all(|s| s.position == 0. && s.velocity == 0.);
        if home && self.was_away {
            self.home_delay = 4;
        }
        self.was_away = !home;
        if home && self.home_delay > 0 {
            self.home_delay -= 1;
            // A stationary reference precedes the final feedback acknowledgement.
            feedback[0].velocity = 0.1;
        }
        if self.recording.load(Ordering::Acquire) && self.trace.try_send([x, y]).is_err() {
            self.trace_overflow.store(true, Ordering::Release);
            self.recording.store(false, Ordering::Release);
        }
        if self.reverse_on_arc {
            if self.direction == 0 && y.position > 0.3 {
                self.direction = -1;
            } else if self.direction == -1 && x.position < 0.7 {
                self.direction = 1;
            }
        }
        inputs.set_numeric(
            2,
            boundless_sdk::hal::Sample::Value(if self.direction == -1 { -1. } else { 1. }),
        )?;
        Ok(())
    }

    /**
     * Disable the virtual drives.
     */
    fn shutdown(&mut self) {
        self.inner.shutdown();
    }
}

/**
 * Build a machine whose axis order differs from the geometry's order.
 */
fn machine() -> Configuration {
    Configuration {
        id: "external-traversals".into(),
        axes: ["Y", "X"]
            .into_iter()
            .map(|id| Axis {
                id: id.into(),
                initial: 0.,
            })
            .collect(),
        limits: Limits {
            velocity: 20.,
            acceleration: 200.,
            jerk: 2000.,
            cycle: Duration::from_millis(10),
        },
    }
}

/**
 * Construct the geometry space and bounds supplied by the extension.
 */
fn geometry() -> (AxisSpace, AxisKinematicLimits) {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let limit = AxisKinematicLimit::new(Some(5.), Some(50.), Some(50.), Some(500.)).unwrap();
    let limits = AxisKinematicLimits::new(axes.clone(), [limit; 2]).unwrap();
    (axes, limits)
}

/**
 * Construct an SDK line in the extension's coordinate order.
 */
fn line(axes: &AxisSpace, start: Point, end: Point) -> LinearPath {
    LinearPath::new(axes.position(start).unwrap(), axes.position(end).unwrap()).unwrap()
}

/**
 * Configure a complete attempt, including its external input channel.
 */
fn settings() -> TraversalConfig {
    TraversalConfig {
        periodic: None,
        channel: 2,
        max_duration: Duration::from_secs(10),
        max_advance_velocity: 2.,
        max_retract_velocity: 2.,
        return_velocity: 2.,
    }
}

/**
 * Run to published completion and return the exchanged references.
 */
fn execute(
    paths: Vec<TraversalPath>,
    limits: AxisKinematicLimits,
    reverse_on_arc: bool,
) -> Vec<[Setpoint; 2]> {
    let count = paths.len();
    let sequence = TraversalSequence {
        items: paths
            .into_iter()
            .map(|path| TraversalItem {
                path,
                config: settings(),
            })
            .collect(),
    };
    let (send_trace, receive_trace) = bounded(TRACE_CAPACITY);
    let trace_overflow = Arc::new(AtomicBool::new(false));
    let recording = Arc::new(AtomicBool::new(false));
    let bus = RecordingBus {
        inner: VirtualBus::default().with_layout(boundless_sdk::hal::ProcessLayout {
            inputs: boundless_sdk::hal::Channels {
                numeric: 4,
                ..Default::default()
            },
            ..Default::default()
        }),
        trace: send_trace,
        trace_overflow: Arc::clone(&trace_overflow),
        recording: Arc::clone(&recording),
        reverse_on_arc,
        direction: 0,
        was_away: false,
        home_delay: 0,
    };
    let motion = MotionConfig::traversals(sequence, limits, |ownership: AxisOwnership| {
        ownership.indices().eq([0, 1])
    });
    let cnc = Controller::builder(machine(), bus, motion)
        .scheduler(Scheduler)
        .build()
        .unwrap();
    recording.store(true, Ordering::Release);
    cnc.play().unwrap();
    let deadline = Instant::now() + TIMEOUT;
    loop {
        assert!(
            !trace_overflow.load(Ordering::Acquire),
            "trace channel overflowed"
        );
        if let Some(status) = cnc.traversal_status()
            && status.completed == count
        {
            assert_eq!(status.active, None);
            assert_eq!(status.last_outcome, Some(TraversalOutcome::ReachedEnd));
            assert_eq!(status.items.len(), count);
            for item in status.items {
                assert!(item.completed);
                assert_eq!(item.attempts, 1);
                assert_eq!(item.attempt.outcome, Some(TraversalOutcome::ReachedEnd));
            }
            break;
        }
        assert!(Instant::now() < deadline, "traversal did not complete");
        thread::sleep(Duration::from_millis(1));
    }
    recording.store(false, Ordering::Release);
    cnc.try_shutdown().unwrap();
    assert!(
        !trace_overflow.load(Ordering::Acquire),
        "trace channel overflowed"
    );
    receive_trace.try_iter().collect()
}

/**
 * Partition attempts at confirmed stationary returns to the common origin.
 */
fn attempts(trace: &[[Setpoint; 2]]) -> Vec<Vec<[Setpoint; 2]>> {
    let mut result = Vec::new();
    let mut current = Vec::new();
    let mut departed = false;
    let mut home_exchanges = 0;
    for sample in trace {
        let home = sample.iter().all(|s| s.position == 0. && s.velocity == 0.);
        if !home {
            if !departed && !result.is_empty() {
                assert!(home_exchanges >= 5, "departed before feedback settled");
            }
            home_exchanges = 0;
            departed = true;
        } else {
            home_exchanges += 1;
        }
        if departed {
            current.push(*sample);
            if home {
                result.push(std::mem::take(&mut current));
                departed = false;
            }
        }
    }
    assert!(current.is_empty(), "last attempt did not settle at home");
    result
}

/**
 * Distance from a point to a finite line segment.
 */
fn segment_distance(p: Point, a: Point, b: Point) -> f64 {
    let d = [b[0] - a[0], b[1] - a[1]];
    let t =
        (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1])).clamp(0., 1.);
    (p[0] - a[0] - t * d[0]).hypot(p[1] - a[1] - t * d[1])
}

/**
 * A square strategy can select perimeter destinations in any order.
 */
#[test]
fn square_strategy_preserves_custom_order_and_stops() {
    let (axes, limits) = geometry();
    let perimeter = [
        [1., 0.],
        [1., 1.],
        [0., 1.],
        [-1., 1.],
        [-1., 0.],
        [-1., -1.],
        [0., -1.],
        [1., -1.],
    ];
    let order = [0, 4, 2, 6, 1, 7, 3, 5];
    let paths = order
        .iter()
        .map(|&index| TraversalPath::Line(line(&axes, [0., 0.], perimeter[index])))
        .collect();
    let trace = execute(paths, limits, false);
    let attempts = attempts(&trace);
    assert_eq!(attempts.len(), order.len());
    for (attempt, index) in attempts.iter().zip(order) {
        let target = perimeter[index];
        assert!(
            attempt.iter().any(|s| {
                (s[0].position - target[0]).hypot(s[1].position - target[1]) < EPS
                    && s.iter().all(|v| v.velocity == 0.)
            }),
            "missing stationary endpoint {target:?}"
        );
        for sample in attempt {
            let p = [sample[0].position, sample[1].position];
            assert!(segment_distance(p, [0., 0.], target) < EPS, "{p:?}");
        }
        assert!(attempt.last().unwrap().iter().all(|s| s.velocity == 0.));
    }
}

/**
 * Mixed geometry reverses along its arc and line before continuing to the end.
 * Subsequent independent polyline and arc attempts start only after returning home.
 */
#[test]
fn compound_path_reverses_without_leaving_geometry() {
    let (axes, limits) = geometry();
    let arc = CircularArc::new(
        axes.position([1., 1.]).unwrap(),
        [0, 1],
        1.,
        -FRAC_PI_2,
        FRAC_PI_2,
    )
    .unwrap();
    let mixed = TraversalPath::Mixed(vec![
        PathElement::Line(line(&axes, [0., 0.], [1., 0.])),
        PathElement::Arc(arc),
        PathElement::Line(line(&axes, [2., 1.], [2., 2.])),
    ]);
    let polyline = TraversalPath::Polyline(vec![
        line(&axes, [0., 0.], [0., 1.]),
        line(&axes, [0., 1.], [-1., 1.]),
    ]);
    let arc = TraversalPath::Arc(
        CircularArc::new(axes.position([-1., 0.]).unwrap(), [0, 1], 1., 0., PI / 2.).unwrap(),
    );
    let trace = execute(vec![mixed, polyline, arc], limits, true);
    let attempts = attempts(&trace);
    assert_eq!(attempts.len(), 3);
    let mixed = &attempts[0];
    let turn = mixed
        .iter()
        .position(|s| s[1].position > 0.3)
        .expect("forward travel onto the arc");
    let resume = mixed[turn..]
        .iter()
        .position(|s| s[0].position < 0.7)
        .expect("reverse travel back onto the first line");
    let end = mixed
        .iter()
        .position(|s| (s[0].position - 2.).abs() < EPS && (s[1].position - 2.).abs() < EPS)
        .expect("arrival at the end after resuming");
    assert!(turn < turn + resume && turn + resume < end);
    assert!(
        mixed
            .windows(2)
            .any(|p| p[1][1].position < p[0][1].position - EPS && p[0][1].position > 0.01),
        "expected reverse travel on the arc"
    );
    assert!(mixed.iter().any(|s| (s[0].position - 2.).abs() < EPS
        && (s[1].position - 2.).abs() < EPS
        && s.iter().all(|v| v.velocity == 0.)));
    for s in mixed {
        let p = [s[0].position, s[1].position];
        let arc_distance =
            if p[0] >= 1. - EPS && p[0] <= 2. + EPS && p[1] >= -EPS && p[1] <= 1. + EPS {
                ((p[0] - 1.).hypot(p[1] - 1.) - 1.).abs()
            } else {
                f64::INFINITY
            };
        let distance = segment_distance(p, [0., 0.], [1., 0.])
            .min(arc_distance)
            .min(segment_distance(p, [2., 1.], [2., 2.]));
        assert!(distance < EPS, "off mixed path: {p:?}");
    }
    assert!(attempts[1].iter().any(|s| s[0].position == -1.
        && s[1].position == 1.
        && s.iter().all(|v| v.velocity == 0.)));
    for s in &attempts[1] {
        let p = [s[0].position, s[1].position];
        assert!(
            segment_distance(p, [0., 0.], [0., 1.]).min(segment_distance(p, [0., 1.], [-1., 1.]))
                < EPS
        );
    }
    for s in &attempts[2] {
        assert!(((s[0].position + 1.).hypot(s[1].position) - 1.).abs() < EPS);
        assert!(s[1].position >= -EPS);
    }
    assert!(attempts[2].iter().any(|s| (s[0].position + 1.).abs() < EPS
        && (s[1].position - 1.).abs() < EPS
        && s.iter().all(|v| v.velocity == 0.)));
}
