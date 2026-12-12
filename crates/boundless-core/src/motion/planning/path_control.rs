use super::{MotionBlock, PlanningError};
use crate::Geometry;
use boundless_math::Scalar;

/// Local symmetric geometric deviation in the programmed distance unit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PathTolerance(Scalar);

impl PathTolerance {
    /**
     * Accept only explicit, finite, strictly positive deviation budgets.
     */
    pub fn new(value: Scalar) -> Result<Self, PlanningError> {
        if value.is_finite() && value > 0.0 {
            Ok(Self(value))
        } else {
            Err(PlanningError::InvalidTolerance(value))
        }
    }

    /**
     * Return the authorized distance.
     */
    pub fn value(self) -> Scalar {
        self.0
    }
}

/// Permission applies to both ends of a block. ExactStop also pins its exit speed.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum PathControl {
    #[default]
    ExactPath,
    ExactStop,
    Blend {
        tolerance: PathTolerance,
    },
}

/// Zero-based indices in the original programmed batch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SegmentSource {
    Block(usize),
    Transition { incoming: usize, outgoing: usize },
}

/// Reason an authorized junction retained its programmed geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BlendFallback {
    UnsupportedGeometry,
    DegenerateCorner,
    InsufficientPrecision,
    InsufficientLength,
}

/// A decision at the shared boundary after one programmed block.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CornerDiagnostic {
    Protected,
    Preserved,
    Stopped,
    Fallback(BlendFallback),
    Blended {
        radius: Option<Scalar>,
        deviation_bound: Scalar,
    },
}

/// A replacement certifies a symmetric Hausdorff upper bound against the
/// two trimmed arms, including endpoint rounding. This is a mathematical
/// obligation of the strategy. Core checks eligibility, bound, order and
/// attachment, but cannot prove a third party's certificate.
#[derive(Clone, Debug)]
pub enum CornerAction {
    Preserve,
    Stop,
    Fallback(BlendFallback),
    Replace {
        geometry: Geometry,
        deviation_bound: Scalar,
        radius: Option<Scalar>,
    },
}

/// A strategy can inspect the complete batch but propose only local changes.
pub trait PathStrategy {
    /**
     * Decide the junction between index and index + 1. Called only when
     * both blocks authorize blending and no protected boundary intervenes.
     */
    fn transition(
        &self,
        blocks: &[MotionBlock],
        index: usize,
        tolerance: PathTolerance,
    ) -> Result<CornerAction, PlanningError>;
}
