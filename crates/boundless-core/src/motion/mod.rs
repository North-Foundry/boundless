mod error;
mod linear_path;
mod path;
mod progress;
mod timed_movement;

pub use error::MotionError;
pub use linear_path::LinearPath;
pub use path::{Path, validate_path_sample};
pub use timed_movement::TimedMovement;

mod timing;

pub use timing::{FeedRate, FeedRateError, FeedUnit, MotionTiming};

mod metric;
pub use metric::{EuclideanMetric, MetricError, PathLength, PathMetric};

mod planning;
pub use planning::{MotionPlanner, PlanningError};
