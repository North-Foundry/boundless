//! Partial and origin retraction on the same mirrored CNC worker.

use crate::{
    CycleScheduler, CycleTiming,
    cycle::{
        Action, MotionExecution,
        reactive::traversal::{
            InfeasibleRetractionPolicy, PeriodicRetractionConfig, RetractionDestination,
            RetractionPolicyExt, TimedTraversalConfig, TraversalOutcome, TraversalPhase,
            TraversalStatus,
        },
    },
    external_control_workload::{initial, run, signal},
    reactive_circular_path_workload::{LIMITS, axes},
    reactive_geometric_path_workload::{geometry, source},
};
use boundless_runtime::{ReactiveGeometricPath, ReactivePathError};
use std::time::Duration;

pub const PARTS: [&str; 7] = [
    "reactive",
    "trigger",
    "returning",
    "braking",
    "settling",
    "dwell",
    "resume",
];

/**
 * Both cases use the same path, demand, limits and timers.
 */
fn policy(partial: bool) -> PeriodicRetractionConfig {
    PeriodicRetractionConfig {
        interval: Duration::from_millis(60),
        dwell: Duration::from_millis(20),
        return_velocity: 1.,
        destination: if partial {
            RetractionDestination::Distance(0.015)
        } else {
            RetractionDestination::Origin
        },
        infeasible: InfeasibleRetractionPolicy::ReturnToOrigin,
    }
}

/**
 * Bind the common traversal budget and velocity limits.
 */
fn config(partial: bool) -> TimedTraversalConfig {
    TimedTraversalConfig {
        channel: 0,
        max_duration: Duration::from_millis(180),
        max_advance_velocity: 1.,
        max_retract_velocity: 0.75,
        return_velocity: 1.,
        periodic: Some(policy(partial)),
    }
}

/**
 * Find phase exchanges outside timing using the same preparation order as the worker.
 */
pub fn phases(partial: bool) -> ([usize; 7], usize) {
    let mut sample = initial();
    let mut status = TraversalStatus::default();
    let mut traversal = source(10, &axes(), &sample)
        .with_timed_traversal(config(partial), &mut status)
        .unwrap();
    let mut targets = [0; 7];
    let mut last_velocity: f64 = 0.;
    let mut resumes = 0;
    for tick in 1..=1000 {
        for (drive, point) in sample.feedback[..3].iter_mut().zip(&sample.command) {
            drive.position = point.position;
            drive.velocity = point.velocity;
        }
        signal(&mut sample.inputs, tick as u64, 1.);
        let before = traversal.traversal_status().phase;
        traversal.settle(&sample, 3, LIMITS.cycle.as_secs_f64());
        if tick == 1 {
            traversal.apply(Action::Start(()), &sample);
        }
        traversal.prepare(&mut sample, 3, LIMITS.cycle);
        let after = traversal.traversal_status();
        let [x, y, ..] = sample.command;
        let speed = x.velocity.hypot(y.velocity);
        if tick == 25 {
            assert_eq!(after.phase, TraversalPhase::Reactive);
            targets[0] = tick;
        }
        if before == TraversalPhase::Reactive
            && after.phase == TraversalPhase::PeriodicReturning
            && targets[1] == 0
        {
            targets[1] = tick;
            let retraction = after.retraction.expect("trigger diagnostic");
            assert_eq!(retraction.effective, retraction.nominal);
            assert!(!retraction.fallback);
            assert_eq!(retraction.effective > 0., partial, "{retraction:?}");
        }
        if after.phase == TraversalPhase::PeriodicReturning {
            if targets[2] == 0
                && x.velocity < -0.01
                && y.position == 0.
                && x.velocity < last_velocity
            {
                targets[2] = tick;
            }
            // Both destinations lie on the first straight element.
            if targets[3] == 0
                && y.position == 0.
                && x.velocity < 0.
                && x.velocity > last_velocity
                && last_velocity < -0.01
            {
                targets[3] = tick;
            }
        }
        if before == TraversalPhase::Settling && targets[4] == 0 {
            targets[4] = tick;
        }
        if before == TraversalPhase::Dwell
            && after.phase == TraversalPhase::Dwell
            && targets[5] == 0
        {
            targets[5] = tick;
        }
        if before == TraversalPhase::Dwell && after.phase == TraversalPhase::Reactive {
            if targets[6] == 0 {
                targets[6] = tick;
            }
            resumes += 1;
            assert!(
                after
                    .retraction
                    .expect("retained diagnostic")
                    .dwell_complete
            );
        }
        last_velocity = if y.position == 0. { x.velocity } else { -speed };
        if after.phase == TraversalPhase::Completed {
            assert_eq!(after.outcome, Some(TraversalOutcome::TimedOut));
            assert_eq!(after.elapsed, config(partial).max_duration);
            assert!(resumes >= 2, "{resumes}");
            assert!(targets.iter().all(|&target| target >= 2), "{targets:?}");
            assert!(targets.windows(2).all(|p| p[0] < p[1]), "{targets:?}");
            return (targets, tick);
        }
    }
    panic!("retraction did not complete");
}

/**
 * Time the actual worker with the same fixture used to select phase exchanges.
 */
pub fn trial(
    partial: bool,
    end: usize,
    scheduler: impl CycleScheduler,
    observe: impl FnMut(CycleTiming),
) {
    let mut status = TraversalStatus::default();
    let traversal = source(10, &axes(), &initial())
        .with_timed_traversal(config(partial), &mut status)
        .unwrap();
    run::<true, _>(
        traversal,
        (),
        LIMITS.cycle,
        end + 2,
        |_| 1.,
        scheduler,
        observe,
    );
    assert_eq!(status.phase, TraversalPhase::Completed);
    assert_eq!(status.outcome, Some(TraversalOutcome::TimedOut));
}

/**
 * A prepared geometric tracker for isolated bound operations.
 */
fn tracker() -> ReactiveGeometricPath {
    let (parts, limits) = geometry(10);
    ReactiveGeometricPath::new(parts, &limits).unwrap()
}

/**
 * Advance a prepared scalar tracker outside the measured operation.
 */
fn advance(path: &mut ReactiveGeometricPath, velocity: f64, ticks: usize) {
    for _ in 0..ticks {
        path.tick(velocity, LIMITS.cycle).unwrap();
    }
}

/**
 * Prepare independent trackers outside the measured operation.
 */
pub struct BoundFixture {
    path: ReactiveGeometricPath,
    target: f64,
    reverse_ticks: usize,
}

impl BoundFixture {
    /**
     * Prepare a feasible bound, a rejected bound, or a braking tick.
     */
    pub fn new(operation: &str) -> Self {
        let mut path = tracker();
        advance(
            &mut path,
            1.,
            if operation == "infeasible" { 100 } else { 60 },
        );
        let target = policy(true).target(path.state().position).unwrap();
        match operation {
            "infeasible" => {
                advance(&mut path, -1., 40);
                let state = path.state();
                assert!(state.velocity < 0.);
                Self {
                    path,
                    target: state.position,
                    reverse_ticks: 40,
                }
            }
            "braking" => {
                path.try_set_lower_bound(target).unwrap();
                for reverse_ticks in 0..1000 {
                    let state = path.state();
                    if path.active_element() < 8
                        && state.velocity < -0.01
                        && state.acceleration > 0.
                    {
                        return Self {
                            path,
                            target,
                            reverse_ticks,
                        };
                    }
                    path.tick(-1., LIMITS.cycle).unwrap();
                }
                panic!("no internal braking tick");
            }
            "remove" | "resume" => {
                path.try_set_lower_bound(target).unwrap();
                for reverse_ticks in 1..=1000 {
                    path.tick(-1., LIMITS.cycle).unwrap();
                    if path.at_lower_bound() {
                        return Self {
                            path,
                            target,
                            reverse_ticks,
                        };
                    }
                }
                panic!("bound not reached");
            }
            _ => Self {
                path,
                target,
                reverse_ticks: 0,
            },
        }
    }

    /**
     * Describe the actual prepared scalar state for comparison metadata.
     */
    pub fn parameters(&self) -> (usize, f64, f64, f64, f64) {
        let state = self.path.state();
        (
            self.reverse_ticks,
            state.position,
            state.velocity,
            state.acceleration,
            self.target,
        )
    }

    /**
     * Apply the real bound API or advance one prepared tracker tick.
     */
    pub fn operate(&mut self, operation: &str) {
        use std::hint::black_box;
        match operation {
            "destination" => {
                black_box(
                    policy(true)
                        .target(black_box(self.path.state().position))
                        .unwrap(),
                );
            }
            "apply" => {
                black_box(&mut self.path)
                    .try_set_lower_bound(black_box(self.target))
                    .unwrap();
            }
            "infeasible" => {
                assert!(matches!(
                    black_box(self.path.try_set_lower_bound(black_box(self.target))),
                    Err(ReactivePathError::InfeasibleLowerBound)
                ));
            }
            "braking" => {
                black_box(self.path.tick(-1., LIMITS.cycle).unwrap());
            }
            "remove" => self.path.clear_lower_bound(),
            "resume" => {
                self.path.clear_lower_bound();
                black_box(self.path.tick(-1., LIMITS.cycle).unwrap());
            }
            _ => unreachable!(),
        }
    }
}

/**
 * Force a short partial request while the scalar velocity is negative.
 * The CNC must choose the configured origin fallback.
 */
fn fallback_config() -> TimedTraversalConfig {
    let mut config = config(true);
    let periodic = config.periodic.as_mut().unwrap();
    periodic.destination = RetractionDestination::Distance(0.000001);
    config
}

/**
 * Reverse external demand before the first periodic deadline.
 */
fn fallback_signal(exchange: u64) -> f64 {
    if exchange < 25 { 1. } else { -1. }
}

/**
 * Find the worker exchange that accepts the fallback.
 */
pub fn fallback_phase() -> usize {
    let mut sample = initial();
    let mut status = TraversalStatus::default();
    let mut traversal = source(10, &axes(), &sample)
        .with_timed_traversal(fallback_config(), &mut status)
        .unwrap();
    for tick in 1..=100 {
        for (drive, point) in sample.feedback[..3].iter_mut().zip(&sample.command) {
            drive.position = point.position;
            drive.velocity = point.velocity;
        }
        signal(
            &mut sample.inputs,
            tick as u64,
            fallback_signal(tick as u64),
        );
        traversal.settle(&sample, 3, LIMITS.cycle.as_secs_f64());
        if tick == 1 {
            traversal.apply(Action::Start(()), &sample);
        }
        traversal.prepare(&mut sample, 3, LIMITS.cycle);
        if let Some(retraction) = traversal.traversal_status().retraction {
            assert!(retraction.fallback && retraction.effective == 0.);
            assert!(retraction.nominal > 0. && retraction.nominal < retraction.trigger);
            return tick;
        }
    }
    panic!("expected an infeasible partial retraction");
}

/**
 * Drive the actual worker through the fallback transition.
 */
pub fn fallback_trial(
    end: usize,
    scheduler: impl CycleScheduler,
    observe: impl FnMut(CycleTiming),
) {
    let mut status = TraversalStatus::default();
    let traversal = source(10, &axes(), &initial())
        .with_timed_traversal(fallback_config(), &mut status)
        .unwrap();
    run::<true, _>(
        traversal,
        (),
        LIMITS.cycle,
        end + 2,
        fallback_signal,
        scheduler,
        observe,
    );
    assert!(
        status
            .retraction
            .is_some_and(|retraction| retraction.fallback)
    );
}
