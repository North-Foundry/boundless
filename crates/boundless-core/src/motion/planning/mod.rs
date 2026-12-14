mod diagnostics;
pub use diagnostics::{
    BoundaryDiagnostic, JunctionCondition, PlanningDiagnostics, SegmentDiagnostic,
    VelocityReduction,
};
mod boundary;
pub(super) mod duration;
mod error;
mod junction;
mod look_ahead;
mod motion_block;
mod motion_plan;
mod motion_planner;
mod path_control;
mod path_planner;
mod sequence;
mod stages;

pub use boundary::MotionBoundary;
pub use error::PlanningError;
pub use look_ahead::{LookAheadStrategy, MotionLaw, PlanningSegment};
pub use motion_block::MotionBlock;
pub use motion_plan::{MotionFragment, MotionPlan};
pub use motion_planner::MotionPlanner;
pub use path_control::{
    BlendFallback, CornerAction, CornerDiagnostic, PathControl, PathStrategy, PathTolerance,
    SegmentSource,
};
pub use path_planner::{GeometricPlan, PathPlanner};

mod streaming;
pub use streaming::{
    BoundarySelection, IncrementalLookAhead, LookAheadWindow, StreamInput, StreamingConfig,
    StreamingError, StreamingPlanner, StreamingPolicy, StreamingStats, WindowStatus,
};
