use super::{MotionProfile, ProfileError};
use crate::ProgressConstraints;

/// Constructs a temporal progression from normalized progress constraints.
///
/// Generators are supplied by applications. The kernel never enumerates or
/// matches concrete profile kinds, and it does not certify that an external
/// generator honors the constraints it receives.
pub trait MotionProfileGenerator {
    /**
     * Build a profile for a unit normalized movement.
     */
    fn generate(
        &self,
        constraints: &ProgressConstraints,
    ) -> Result<Box<dyn MotionProfile>, ProfileError>;
}
