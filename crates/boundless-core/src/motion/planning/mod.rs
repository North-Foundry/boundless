pub(super) mod duration;
mod error;
mod motion_planner;

pub use error::PlanningError;
pub use motion_planner::MotionPlanner;
mod look_ahead;
mod motion_block;
pub use look_ahead::{LookAheadStrategy, MotionLaw, PlanningSegment};
pub use motion_block::MotionBlock;

mod junction;
mod motion_plan;
pub use motion_plan::MotionPlan;
mod sequence;
