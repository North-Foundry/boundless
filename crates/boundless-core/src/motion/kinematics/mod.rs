//! Per-axis kinematic limits and their normalized progress projection.

mod axis_kinematic_limit;
mod axis_kinematic_limits;
mod kinematic_error;
mod linear_constraint_projection;
mod nonlinear;
mod progress_constraints;

pub use axis_kinematic_limit::AxisKinematicLimit;
pub use axis_kinematic_limits::{AxisKinematicLimits, AxisKinematicLimitsBuilder};
pub use kinematic_error::KinematicError;
pub(crate) use linear_constraint_projection::conservative_quotient;
pub use linear_constraint_projection::project_linear_constraints;
pub(crate) use linear_constraint_projection::project_linear_displacements;
pub(super) use nonlinear::project_curve_endpoints;
pub use nonlinear::project_nonlinear_constraints;
pub use progress_constraints::ProgressConstraints;
