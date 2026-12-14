//! Differential tests on the mutable part of a moving window.

use std::{collections::VecDeque, time::Duration};

use boundless_sdk::prelude::*;
use boundless_standard::{
    AdaptiveWindow, ExactStopLookAhead, FixedWindow, ForwardBackwardLookAhead, SCurveMotionLaw,
    TrapezoidalProfileGenerator,
};

struct Fixture {
    axes: AxisSpace,
    limits: AxisKinematicLimits,
    planner: MotionPlanner,
}

/**
 * Reserve enough space to cross several boundaries with a single tick.
 */
fn config(capacity: usize) -> StreamingConfig {
    StreamingConfig {
        capacity,
        certification: true,
        execution: ExecutionCapacities {
            events: 17,
            proposals: 1,
            retirements: 8,
            transitions: 8,
            velocity: true,
        },
    }
}

impl Fixture {
    /**
     * Use unequal slopes and optionally finite jerk on both axes.
     */
    fn new(jerk: bool) -> Self {
        let axes = AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .build()
            .unwrap();
        let mut limit = AxisKinematicLimit::default()
            .with_velocity(90.0)
            .unwrap()
            .with_acceleration(350.0)
            .unwrap()
            .with_deceleration(135.0)
            .unwrap();
        if jerk {
            limit = limit.with_jerk(8000.0).unwrap();
        }
        let limits = AxisKinematicLimits::builder(axes.clone())
            .axis("X", limit)
            .axis("Y", limit)
            .build()
            .unwrap();
        Self {
            axes,
            limits,
            planner: MotionPlanner::new(),
        }
    }

    /**
     * Build an independent session from rest.
     */
    fn stream<'a>(
        &'a self,
        law: &'a dyn MotionLaw,
        strategy: &'a dyn LookAheadStrategy,
        policy: &'a dyn StreamingPolicy,
        capacity: usize,
    ) -> StreamingPlanner<'a> {
        StreamingPlanner::new(
            MotionExecutor::new(self.axes.position([0.0, 0.0]).unwrap()).unwrap(),
            &self.planner,
            &self.limits,
            law,
            strategy,
            policy,
            config(capacity),
        )
        .unwrap()
    }

    /**
     * Vary direction every eleven segments and feed every five.
     */
    fn block(&self, index: usize) -> MotionBlock {
        let point = |i: usize| {
            self.axes
                .position([i as Scalar / 8.0, (i / 11) as Scalar])
                .unwrap()
        };
        let line = LinearPath::new(point(index), point(index + 1)).unwrap();
        let block = MotionBlock::new(
            line,
            FeedRate::millimeters_per_second(if index % 5 == 3 { 2.0 } else { 40.0 }).unwrap(),
        );
        if index % 23 == 7 {
            block.stop_after()
        } else {
            block
        }
    }
}

/**
 * Compare against a newly planned open fragment after every retirement,
 * retaining the exact physical pin without converting through axis speeds.
 */
#[test]
fn wrapped_window_matches_fresh_selection_and_quantized_fits() {
    for jerk in [false, true] {
        let f = Fixture::new(jerk);
        let law: &dyn MotionLaw = if jerk {
            &SCurveMotionLaw
        } else {
            &TrapezoidalProfileGenerator
        };
        let mut stream = f.stream(
            law,
            &ForwardBackwardLookAhead,
            &FixedWindow { blocks: 1 },
            7,
        );
        let mut window = VecDeque::new();
        let mut initial = 0.0;
        for head in 0..200 {
            while stream.remaining_capacity() > 0 {
                let index = head + window.len();
                let block = f.block(index);
                assert_eq!(stream.push(block.clone()).unwrap(), index as u64);
                window.push_back(block);
            }
            assert!(matches!(
                stream.push(f.block(head + 7)),
                Err(StreamingError::Full)
            ));
            let batch = f
                .planner
                .plan_sequence_with_boundaries(
                    window.make_contiguous(),
                    &f.limits,
                    law,
                    &ForwardBackwardLookAhead,
                    MotionBoundary::velocity(initial),
                    MotionBoundary::default(),
                )
                .unwrap();
            assert!(stream.service().unwrap());
            assert!(
                stream.velocities().iter().eq(batch.boundary_velocities()),
                "head {head}"
            );
            let mut end = Duration::ZERO;
            for (index, expected) in batch.end_times().iter().enumerate() {
                end += stream.movement(index).unwrap().duration();
                assert_eq!(end, *expected);
                assert_eq!(stream.source_id(index), Some((head + index) as u64));
            }
            initial = batch.boundary_velocities()[1];
            let step = stream.tick_prepared(batch.end_times()[0]).unwrap();
            assert_eq!(
                step.commanded_position(),
                window[0].geometry().endpoints().1
            );
            assert_eq!(stream.reclaim(), 1);
            window.pop_front();
        }
        assert_eq!(stream.stats().prepared_segments, 206);
    }
}

/**
 * A deferred update may increase speeds that subsequently have to fall
 * when execution reaches an older, more conservative published boundary.
 */
#[test]
fn activation_replaces_a_speculative_head_and_propagates_decreases() {
    let f = Fixture::new(false);
    let mut stream = f.stream(
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
        &FixedWindow { blocks: 1 },
        8,
    );
    stream.push(f.block(0)).unwrap();
    stream.service().unwrap();
    for index in 1..5 {
        stream.push(f.block(index)).unwrap();
    }
    stream.update().unwrap();
    assert!(stream.velocities()[1] > 0.0);
    stream.tick_prepared(Duration::from_nanos(1)).unwrap();
    stream.update().unwrap();
    assert_eq!(stream.velocities()[0], 0.0);
    let reference = f
        .planner
        .plan_sequence(
            &(1..5).map(|i| f.block(i)).collect::<Vec<_>>(),
            &f.limits,
            &TrapezoidalProfileGenerator,
            &ForwardBackwardLookAhead,
        )
        .unwrap();
    assert!(
        stream
            .velocities()
            .iter()
            .eq(reference.boundary_velocities())
    );
    assert!(stream.service().unwrap());
}

struct FiniteStops;
impl LookAheadStrategy for FiniteStops {
    /**
     * Use only the original batch extension contract.
     */
    fn plan(
        &self,
        segments: &[PlanningSegment],
        caps: &[Scalar],
        law: &dyn MotionLaw,
    ) -> Result<Vec<Scalar>, PlanningError> {
        ExactStopLookAhead.plan(segments, caps, law)
    }
}

/**
 * Retain deterministic complete fits while appending to a wrapped ring.
 * An ordinary strategy and the incremental exact-stop implementation agree
 * on speeds but only the latter supplies a proof.
 */
#[test]
fn finite_strategy_fallback_and_exact_stops_reuse_only_identical_inputs() {
    let f = Fixture::new(true);
    for (strategy, proof) in [
        (&FiniteStops as &dyn LookAheadStrategy, 0),
        (&ExactStopLookAhead, 3),
    ] {
        let mut stream = f.stream(&SCurveMotionLaw, strategy, &FixedWindow { blocks: 1 }, 4);
        for i in 0..3 {
            stream.push(f.block(i)).unwrap();
        }
        assert_eq!(stream.update().unwrap(), proof);
        assert!(stream.velocities().iter().all(|v| *v == 0.0));
        assert_eq!(stream.stats().generated_profiles, 0);
        stream.service().unwrap();
        let ids = [0, 1, 2].map(|i| stream.primitive_id(i));
        stream.push(f.block(3)).unwrap();
        stream.service().unwrap();
        assert_eq!(ids, [0, 1, 2].map(|i| stream.primitive_id(i)));
        assert_eq!(stream.stats().generated_profiles, 4);
        assert_eq!(stream.stats().reused_profiles, 3);
    }
}

/**
 * A sufficiently long published continuation permits velocity-only work.
 * A barrier forces a complete fit and consumes the generation exactly once.
 */
#[test]
fn adaptive_service_defers_fits_until_requested_and_rejects_stale_input() {
    let f = Fixture::new(false);
    let policy = AdaptiveWindow {
        target_horizon: Duration::from_millis(1),
        commit_horizon: Duration::ZERO,
    };
    let mut stream = f.stream(
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
        &policy,
        12,
    );
    stream.push(f.block(0)).unwrap();
    assert!(stream.service().unwrap());
    stream.push(f.block(1)).unwrap();
    assert!(!stream.service().unwrap());
    assert_eq!(stream.stats().generated_profiles, 1);
    stream.starve().unwrap();
    assert!(stream.stage().unwrap());
    stream.push(f.block(2)).unwrap();
    assert!(matches!(stream.publish(), Err(StreamingError::Stale)));
    assert_eq!(stream.published(), 1);
    stream.finish().unwrap();
    assert!(stream.service().unwrap());
    assert!(matches!(stream.publish(), Err(StreamingError::Stale)));
    assert_eq!(stream.published(), 3);
}

/**
 * A fixed workspace must allow the last movement to activate and finish.
 * Disconnected input must leave the next source slot untouched.
 */
#[test]
fn rejects_unusable_reservations_and_disconnected_input() {
    let f = Fixture::new(false);
    let policy = FixedWindow { blocks: 1 };
    for index in 0..6 {
        let mut cfg = config(2);
        match index {
            0 => cfg.capacity = 0,
            1 => cfg.capacity = usize::MAX,
            2 => cfg.execution.events = 2,
            3 => cfg.execution.transitions = 0,
            4 => cfg.execution.retirements = 0,
            _ => cfg.execution.proposals = 0,
        }
        assert!(matches!(
            StreamingPlanner::new(
                MotionExecutor::new(f.axes.position([0.0, 0.0]).unwrap()).unwrap(),
                &f.planner,
                &f.limits,
                &TrapezoidalProfileGenerator,
                &ForwardBackwardLookAhead,
                &policy,
                cfg,
            ),
            Err(StreamingError::Capacity)
        ));
    }
    let mut stream = f.stream(
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
        &policy,
        2,
    );
    for i in 0..2 {
        assert!(matches!(stream.push(f.block(i + 1)),
            Err(StreamingError::Planning(PlanningError::Disconnected{index})) if index == i));
        assert_eq!(stream.push(f.block(i)).unwrap(), i as u64);
    }
}

/**
 * Require exact agreement on a represented subnormal velocity component.
 */
#[test]
fn batch_and_stream_apply_the_same_vector_check_at_underflow() {
    let f = Fixture::new(false);
    let blocks = [0.0, 1.0].map(|x| {
        let at = |i| f.axes.position([i, i * 1e-305]).unwrap();
        MotionBlock::new(
            LinearPath::new(at(x), at(x + 1.0)).unwrap(),
            FeedRate::millimeters_per_second(1e-4).unwrap(),
        )
    });
    let plan = f
        .planner
        .plan_sequence(
            &blocks,
            &f.limits,
            &TrapezoidalProfileGenerator,
            &ForwardBackwardLookAhead,
        )
        .unwrap();
    let mut stream = f.stream(
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
        &FixedWindow { blocks: 1 },
        2,
    );
    for block in blocks {
        stream.push(block).unwrap();
    }
    assert!(stream.service().unwrap());
    assert!(stream.velocities().iter().eq(plan.boundary_velocities()));
    assert!((stream.velocities()[1] * 1e-305).is_subnormal());
}

/**
 * A speculative proof cannot certify an earlier published stop. Repeated
 * staging of an unchanged generation must keep its exact fitted profiles.
 */
#[test]
fn commitment_counts_only_the_accepted_certificate() {
    let f = Fixture::new(false);
    let mut stream = f.stream(
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
        &FixedWindow { blocks: 1 },
        5,
    );
    let block = |i| {
        MotionBlock::new(
            f.block(i).geometry().clone(),
            FeedRate::millimeters_per_second(1.0).unwrap(),
        )
    };
    stream.push(block(0)).unwrap();
    assert!(stream.stage().unwrap());
    assert!(stream.stage().unwrap());
    assert_eq!(stream.stats().generated_profiles, 1);
    stream.publish().unwrap();
    stream.push(block(1)).unwrap();
    assert_eq!(stream.update().unwrap(), 1);
    stream.tick_prepared(Duration::from_nanos(1)).unwrap();
    stream.update().unwrap();
    assert_eq!(stream.committed(), 1);
    assert_eq!(stream.stats().conservative_commitments, 1);
    assert_eq!(stream.velocities()[0], 0.0);
}

struct ExternalStops {
    incremental: bool,
}

impl LookAheadStrategy for ExternalStops {
    /**
     * Delegate the finite selection independently of incremental state.
     */
    fn plan(
        &self,
        segments: &[PlanningSegment],
        caps: &[Scalar],
        law: &dyn MotionLaw,
    ) -> Result<Vec<Scalar>, PlanningError> {
        ExactStopLookAhead.plan(segments, caps, law)
    }

    /**
     * Offer a proof for finite-only selection.
     */
    fn certified_prefix(
        &self,
        segments: &[PlanningSegment],
        _: &[Scalar],
        _: &[Scalar],
        _: &dyn MotionLaw,
    ) -> usize {
        segments.len()
    }

    /**
     * Exercise an external incremental strategy without any proof capability.
     */
    fn incremental(&self, _: &dyn MotionLaw) -> Option<Box<dyn IncrementalLookAhead + '_>> {
        self.incremental
            .then(|| Box::new(RetryStops(false)) as Box<dyn IncrementalLookAhead>)
    }
}

struct RetryStops(bool);

impl IncrementalLookAhead for RetryStops {
    /**
     * Write an invalid interior speed once to check the reset on retry.
     */
    fn update(
        &mut self,
        window: LookAheadWindow<'_>,
        _: &dyn MotionLaw,
        output: &mut BoundarySelection<'_>,
    ) -> Result<usize, PlanningError> {
        assert_eq!(window.retained, 0);
        output.set(0, 0.0)?;
        if !self.0 {
            self.0 = true;
            output.set(1, Scalar::NAN)?;
        }
        for i in 1..=window.segments.len() {
            output.set(i, 0.0)?;
        }
        Ok(0)
    }
}

/**
 * Finite certification and incremental selection can each stand alone.
 */
#[test]
fn checked_external_selection_resets_after_invalid_partial_writes() {
    let f = Fixture::new(false);
    for incremental in [true, false] {
        let strategy = ExternalStops { incremental };
        let mut stream = f.stream(
            &TrapezoidalProfileGenerator,
            &strategy,
            &FixedWindow { blocks: 1 },
            3,
        );
        for i in 0..3 {
            stream.push(f.block(i)).unwrap();
        }
        if incremental {
            assert!(matches!(
                stream.update(),
                Err(StreamingError::Planning(PlanningError::InvalidBoundary {
                    index: 1
                }))
            ));
            assert_eq!(stream.published(), 0);
        }
        assert_eq!(stream.update().unwrap(), if incremental { 0 } else { 3 });
        assert!(stream.service().unwrap());
        assert_eq!(stream.stats().generated_profiles, 3);
    }
}
