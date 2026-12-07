mod error;
mod linear_path;
mod path;
mod timed_movement;

pub use error::MotionError;
pub use linear_path::LinearPath;
pub use path::{Path, validate_path_sample};
pub use timed_movement::TimedMovement;
