//! Prepared CNC source fixtures for the reactive path benchmark.

use crate::{
    Axis, DriveState, Execution,
    cycle::{
        Action, MotionExecution, Sample,
        reactive::{PathStatus, ReactivePath},
    },
};
use boundless_runtime::{AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath};
use std::{hint::black_box, time::Duration};

pub const PERIOD: Duration = Duration::from_millis(1);
pub const REQUEST: f64 = 1.;

/// One source and its exchanged sample, ready for a single measured tick.
pub struct Fixture {
    path: ReactivePath,
    sample: Sample,
}

impl Fixture {
    /**
     * Construct and prime the requested line outside the timed interval.
     */
    pub fn prepare(prime: usize, length: f64) -> Self {
        let space = AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .build()
            .unwrap();
        let line = LinearPath::new(
            space.position([0., 0.]).unwrap(),
            space.position([length * 0.6, length * 0.8]).unwrap(),
        )
        .unwrap();
        let limits = AxisKinematicLimits::new(
            space,
            vec![
                AxisKinematicLimit::new(Some(0.6), Some(60.), None, Some(6000.)).unwrap(),
                AxisKinematicLimit::new(Some(0.8), Some(80.), None, Some(8000.)).unwrap(),
            ],
        )
        .unwrap();
        let axes = ["X", "Y"].map(|id| Axis {
            id: id.into(),
            initial: 0.,
        });
        let mut sample = Sample::default();
        for drive in &mut sample.feedback[..2] {
            drive.state = DriveState::Enabled;
        }
        let mut path = ReactivePath::on_line(&axes, line, &limits, PERIOD, &sample, |_| true)
            .expect("valid line");
        path.apply(Action::Start(REQUEST), &sample);
        let mut fixture = Self { path, sample };
        for _ in 0..prime {
            fixture.advance();
            fixture.exchange();
        }
        fixture
    }

    /// Prepare one command using the same execution entry point as the worker.
    pub fn advance(&mut self) {
        self.path.prepare(&mut self.sample, 2, PERIOD);
        black_box(&self.sample.command[..2]);
    }

    fn exchange(&mut self) {
        for (drive, command) in self.sample.feedback[..2]
            .iter_mut()
            .zip(&self.sample.command[..2])
        {
            drive.position = command.position;
            drive.velocity = command.velocity;
        }
    }

    fn speed(&self) -> f64 {
        0.6 * self.sample.command[0].velocity + 0.8 * self.sample.command[1].velocity
    }

    /// Verify that the prepared state and following tick exercise the intended branch.
    pub fn preflight(mut fixture: Self, brake_seconds: f64) -> Option<u16> {
        assert_eq!(fixture.path.status().0, Execution::Running);
        assert!(!matches!(fixture.path.path_status(), PathStatus::Faulted));
        assert!((fixture.speed() - REQUEST).abs() < 1e-9);
        let mut tracker = fixture.path.benchmark_tracker().expect("single line");
        let (_, bisections) = tracker.tick_with_bisections(REQUEST, PERIOD).unwrap();
        fixture.advance();
        for (axis, command) in tracker.axes().iter().zip(&fixture.sample.command) {
            assert_eq!(axis.position, command.position);
            assert_eq!(axis.velocity, command.velocity);
        }
        assert_eq!(fixture.path.status().0, Execution::Running);
        assert!(!matches!(fixture.path.path_status(), PathStatus::Faulted));
        if brake_seconds == 0. {
            assert_eq!(bisections, None);
        } else {
            let probes = bisections.expect("endpoint braking begins during this tick");
            assert!((1..=160).contains(&probes));
            if brake_seconds != 0.0005 {
                assert!(probes > 1, "off-midpoint search must use multiple probes");
            }
        }
        // The first braking phase removes J t² / 2 from cruise speed.
        let expected = REQUEST - 5000. * brake_seconds.powi(2);
        assert!((fixture.speed() - expected).abs() < 1e-9);
        bisections
    }
}
