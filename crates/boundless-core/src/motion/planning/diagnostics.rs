use boundless_math::Scalar;

use super::{
    GeometricPlan, LookAheadStrategy, MotionBlock, MotionLaw, MotionPlan, MotionPlanner,
    PlanningError, PlanningSegment,
};
use crate::{AxisKinematicLimits, ProgressConstraints};

/// The decision made before reachability propagation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JunctionCondition {
    Endpoint,
    MandatoryStop,
    IncompatibleTangents,
    UnrepresentableTangent,
    Continuous,
}

/// A strict reduction observed during look-ahead. More than one may apply.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VelocityReduction {
    LawDomain,
    BackwardBraking,
    ForwardAcceleration,
}

/// Physical path speeds in the common distance unit per second.
/// Strategy-specific details are optional, including for external strategies.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoundaryDiagnostic {
    pub condition: JunctionCondition,
    pub cap: Scalar,
    pub selected: Scalar,
    pub law_domain_reduced: bool,
    pub backward_reduced: bool,
    pub forward_reduced: bool,
}

/// The effective feed and projected speed (both physical units per second)
/// alongside the normalized derivative caps actually passed to the law.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SegmentDiagnostic {
    pub requested_feed: Scalar,
    pub speed_cap: Scalar,
    pub constraints: ProgressConstraints,
}

/// Optional planning-time observations indexed like the corresponding plan.
/// Segment i is bounded by entries i and i+1. A blended corner can still
/// stop at either end. No observations are generated during execution.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PlanningDiagnostics {
    pub segments: Vec<SegmentDiagnostic>,
    pub boundaries: Vec<BoundaryDiagnostic>,
}

impl PlanningDiagnostics {
    /**
     * Record actual local decisions before the strategy changes any speeds.
     */
    pub(super) fn record_segment(
        &mut self,
        block: &MotionBlock,
        segment: &PlanningSegment,
        speed_cap: Scalar,
        condition: JunctionCondition,
    ) {
        self.segments.push(SegmentDiagnostic {
            requested_feed: block.feed().per_second(),
            speed_cap,
            constraints: *segment.constraints(),
        });
        self.push_boundary(condition);
    }

    /**
     * Allocate one record per boundary, independent of the number of passes.
     */
    fn push_boundary(&mut self, condition: JunctionCondition) {
        self.boundaries.push(BoundaryDiagnostic {
            condition,
            cap: 0.0,
            selected: 0.0,
            law_domain_reduced: false,
            backward_reduced: false,
            forward_reduced: false,
        });
    }

    /**
     * Receive only reductions reported directly by the selected strategy.
     * Always retain observed caps and selected values even for opaque policies.
     */
    pub(super) fn select(
        &mut self,
        strategy: &dyn LookAheadStrategy,
        segments: &[PlanningSegment],
        caps: &[Scalar],
        law: &dyn MotionLaw,
    ) -> Result<Vec<Scalar>, PlanningError> {
        self.push_boundary(JunctionCondition::Endpoint);
        let mut invalid = None;
        let speeds = strategy.plan_with_observer(segments, caps, law, &mut |index, reason| {
            let Some(boundary) = self.boundaries.get_mut(index) else {
                invalid = Some(index);
                return;
            };
            match reason {
                VelocityReduction::LawDomain => boundary.law_domain_reduced = true,
                VelocityReduction::BackwardBraking => boundary.backward_reduced = true,
                VelocityReduction::ForwardAcceleration => boundary.forward_reduced = true,
            }
        })?;
        if let Some(index) = invalid {
            return Err(PlanningError::InvalidBoundary { index });
        }
        for ((record, &cap), &selected) in self.boundaries.iter_mut().zip(caps).zip(&speeds) {
            record.cap = cap;
            record.selected = selected;
        }
        Ok(speeds)
    }
}

impl MotionPlanner {
    /**
     * Time an attributed batch from rest to rest and expose the local caps
     * and propagation decisions made in this same planning pass.
     */
    pub fn plan_geometry_with_diagnostics(
        &self,
        geometry: &GeometricPlan,
        limits: &AxisKinematicLimits,
        law: &dyn MotionLaw,
        strategy: &dyn LookAheadStrategy,
    ) -> Result<(MotionPlan, PlanningDiagnostics), PlanningError> {
        let (mut plan, diagnostics) =
            self.plan_sequence_with_diagnostics(geometry.segments(), limits, law, strategy)?;
        plan.set_sources(geometry.sources());
        Ok((plan, diagnostics))
    }
}
