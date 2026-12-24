//! Deterministic reference response, separate from timed worker trials.

use super::{Scale, axes, initial, run, signal};
use crate::{CycleScheduler, cycle::reactive::ReactivePath};
use boundless_runtime::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath, OnlineMotionState,
    PathElement, ReactiveGeometricPath,
};
use std::{f64::consts::FRAC_PI_2, time::Duration};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    Cruise,
    Rest,
    Rising,
    Accelerating,
    Decelerating,
    Return,
    Quick,
    Endpoint,
    Join,
    Arc,
}

#[derive(Clone, Copy, Debug)]
pub struct Case {
    pub name: &'static str,
    pub period: Duration,
    pub advance: f64,
    pub retract: f64,
    pub acceleration: f64,
    pub deceleration: f64,
    pub jerk: f64,
    phase: Phase,
}

/**
 * Use identical limits for phase comparisons, then vary period, speed,
 * acceleration, optional deceleration and jerk independently of geometry.
 */
pub fn cases() -> [Case; 12] {
    let base = Case {
        name: "cruise",
        period: Duration::from_millis(1),
        advance: 2.,
        retract: 1.5,
        acceleration: 20.,
        deceleration: 20.,
        jerk: 200.,
        phase: Phase::Cruise,
    };
    [
        base,
        Case {
            name: "rest",
            phase: Phase::Rest,
            ..base
        },
        Case {
            name: "rising",
            phase: Phase::Rising,
            ..base
        },
        Case {
            name: "accelerating",
            phase: Phase::Accelerating,
            ..base
        },
        Case {
            name: "decelerating",
            phase: Phase::Decelerating,
            ..base
        },
        Case {
            name: "return",
            phase: Phase::Return,
            ..base
        },
        Case {
            name: "quick",
            phase: Phase::Quick,
            ..base
        },
        Case {
            name: "endpoint",
            phase: Phase::Endpoint,
            ..base
        },
        Case {
            name: "join",
            phase: Phase::Join,
            ..base
        },
        Case {
            name: "arc",
            phase: Phase::Arc,
            retract: 0.75,
            ..base
        },
        Case {
            name: "fast",
            period: Duration::from_micros(500),
            advance: 4.,
            retract: 3.,
            acceleration: 80.,
            deceleration: 60.,
            jerk: 1200.,
            ..base
        },
        Case {
            name: "slow",
            period: Duration::from_millis(2),
            advance: 1.,
            retract: 0.5,
            acceleration: 10.,
            deceleration: 8.,
            jerk: 40.,
            ..base
        },
    ]
}

#[derive(Debug)]
pub struct Response {
    pub acquired: usize,
    pub applied: usize,
    pub first_difference: usize,
    pub initial: OnlineMotionState,
    pub target: f64,
    pub zero_lower: usize,
    pub zero_upper: usize,
    pub opposite: usize,
    pub residual: f64,
    pub travel: f64,
    pub reached: Option<usize>,
}

impl Case {
    /**
     * Prepare an X line, optionally followed by a tangent quarter circle.
     */
    fn geometry(self) -> (Vec<PathElement>, AxisKinematicLimits) {
        let space = AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .build()
            .unwrap();
        let length = match self.phase {
            Phase::Endpoint => 2.005,
            Phase::Join | Phase::Arc => 2.,
            _ => 20.,
        };
        let point = |x, y| space.position([x, y]).unwrap();
        let mut elements = vec![PathElement::Line(
            LinearPath::new(point(0., 0.), point(length, 0.)).unwrap(),
        )];
        if matches!(self.phase, Phase::Join | Phase::Arc) {
            elements.push(PathElement::Arc(
                CircularArc::new(point(length, 1.), [0, 1], 1., -FRAC_PI_2, FRAC_PI_2).unwrap(),
            ));
        }
        let limit = AxisKinematicLimit::new(
            Some(self.advance.max(self.retract)),
            Some(self.acceleration),
            Some(self.deceleration),
            Some(self.jerk),
        )
        .unwrap();
        (
            elements,
            AxisKinematicLimits::new(space, [limit; 2]).unwrap(),
        )
    }

    /**
     * Locate the request in one-based exchange time. For the junction,
     * wait for the first outgoing reference exactly at the protected join.
     */
    fn request(self) -> usize {
        let ms = match self.phase {
            Phase::Rising => 80,
            Phase::Accelerating => 150,
            Phase::Decelerating => 950,
            Phase::Return => 1400,
            Phase::Quick => 1202,
            Phase::Endpoint => 1040,
            Phase::Arc => 1600,
            Phase::Join => {
                let (parts, limits) = self.geometry();
                let mut path = ReactiveGeometricPath::new(parts, &limits).unwrap();
                return (2..2000)
                    .find(|_| {
                        let state = path.tick(self.advance, self.period).unwrap();
                        state.position == 2. && state.velocity == 0. && state.acceleration == 0.
                    })
                    .expect("protected arrival");
            }
            _ => 1000,
        };
        1 + ms * 1000 / self.period.as_micros() as usize
    }

    /**
     * Generate the initial state by actual travel, including early reversals.
     */
    fn before(self, n: usize) -> f64 {
        match self.phase {
            Phase::Rest if n >= 601 => 0.,
            Phase::Decelerating if n >= 901 => 0.25,
            Phase::Quick | Phase::Return if n >= 1001 => -1.,
            _ => 1.,
        }
    }

    /**
     * Run a separate untimed worker. The law records the echo of setpoint N
     * and the target actually supplied for N + 1 in preallocated storage.
     */
    pub fn measure(self, scheduler: impl CycleScheduler) -> Response {
        let acquired = self.request();
        let sign = if matches!(self.phase, Phase::Quick | Phase::Return) {
            1.
        } else {
            -1.
        };
        let scale = Scale::new(self.advance, self.retract).unwrap();
        let target = scale.velocity(sign).unwrap();
        let end = acquired + 1_000_000 / self.period.as_micros() as usize;
        let (elements, limits) = self.geometry();
        let mut reference = ReactiveGeometricPath::new(elements.clone(), &limits).unwrap();
        let mut unchanged = ReactiveGeometricPath::new(elements.clone(), &limits).unwrap();
        let mut trace = Vec::with_capacity(end);
        let source = ReactivePath::on_geometric_path(
            &axes(),
            elements,
            &limits,
            self.period,
            &initial(),
            |owned| {
                if matches!(self.phase, Phase::Arc | Phase::Join) {
                    owned.indices().eq([0, 1])
                } else {
                    owned.indices().eq([0])
                }
            },
        )
        .unwrap()
        .with_control(0, |value, context| {
            let request = scale.velocity(value)?;
            trace.push((
                context.inputs.exchange as usize,
                request,
                [context.feedback[0], context.feedback[1]],
            ));
            Ok(request)
        })
        .unwrap();
        run::<false, _>(
            source,
            (),
            self.period,
            end,
            move |n| {
                signal(
                    n,
                    if (n as usize) < acquired {
                        self.before(n as usize)
                    } else {
                        sign
                    },
                )
            },
            scheduler,
            |_| {},
        );
        assert_eq!(trace.len(), end);
        let held = scale.velocity(self.before(acquired - 1)).unwrap();
        let mut first_difference = None;
        let mut states = Vec::with_capacity(end);
        for (index, (n, request, feedback)) in trace.iter().enumerate() {
            assert_eq!(*n, index + 1);
            let expected = if *n < acquired {
                scale.velocity(self.before(*n)).unwrap()
            } else {
                target
            };
            assert_eq!(*request, expected);
            for (drive, axis) in feedback.iter().zip(reference.axes()) {
                assert_eq!(
                    (drive.position, drive.velocity),
                    (axis.position, axis.velocity)
                );
            }
            states.push(reference.state());
            reference.tick(*request, self.period).unwrap();
            unchanged
                .tick(if *n < acquired { *request } else { held }, self.period)
                .unwrap();
            if first_difference.is_none()
                && reference
                    .axes()
                    .iter()
                    .zip(unchanged.axes())
                    .any(|(a, b)| a.position != b.position || a.velocity != b.velocity)
            {
                first_difference = Some(*n);
            }
        }
        let applied = trace[acquired - 1].0;
        let states = &states[acquired - 1..];
        let initial = states[0];
        assert!(
            initial.velocity * sign <= 0.,
            "request must oppose current motion or depart from rest"
        );
        let zero_upper = states.iter().position(|s| s.velocity * sign >= 0.).unwrap();
        let zero_lower = if states[zero_upper].velocity == 0. {
            zero_upper
        } else {
            zero_upper - 1
        };
        let opposite = states.iter().position(|s| s.velocity * sign > 0.).unwrap();
        let reached = states
            .iter()
            .position(|s| s.velocity == target && s.acceleration == 0.);
        if reached.is_none() {
            let end = states.last().unwrap();
            assert_eq!(
                (end.position, end.velocity, end.acceleration),
                (0., 0., 0.),
                "unreached target must be explained by the return endpoint"
            );
        }
        let until = &states[..=opposite];
        let residual = until
            .iter()
            .map(|s| (initial.position - s.position) * sign)
            .fold(0., f64::max);
        let travel = until
            .windows(2)
            .map(|p| (p[1].position - p[0].position).abs())
            .sum();
        let first_difference = first_difference.unwrap();
        assert!((acquired..end).contains(&first_difference));
        Response {
            acquired,
            applied,
            first_difference,
            initial,
            target,
            zero_lower,
            zero_upper,
            opposite,
            residual,
            travel,
            reached,
        }
    }
}
