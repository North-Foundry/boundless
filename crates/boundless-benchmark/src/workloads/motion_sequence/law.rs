//! Standard motion laws and their benchmark inputs.

use boundless_sdk::{MotionLaw, ProfileError, ProgressConstraints, Scalar};
use boundless_standard::{SCurveMotionLaw, TrapezoidalProfileGenerator};

use crate::registry::{BenchmarkError, BenchmarkParameters, ParameterKind, ParameterSpec};

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Law {
    SCurve,
    Trapezoidal,
}

impl Law {
    /**
     * Declare the standard law selection parameter for paired workloads.
     */
    pub(super) fn parameter() -> ParameterSpec {
        ParameterSpec::required("law", ParameterKind::Text)
    }

    /**
     * Resolve a stable benchmark law name.
     */
    pub(super) fn from_parameters(
        parameters: &BenchmarkParameters,
    ) -> Result<Self, BenchmarkError> {
        match parameters.text("law") {
            Some("s_curve") => Ok(Self::SCurve),
            Some("trapezoidal") => Ok(Self::Trapezoidal),
            other => Err(BenchmarkError::new(format!(
                "unsupported motion law {other:?}"
            ))),
        }
    }

    /**
     * Resolve the public implementation before the measurement begins.
     */
    pub(super) fn implementation(self) -> &'static dyn MotionLaw {
        match self {
            Self::SCurve => &SCurveMotionLaw,
            Self::Trapezoidal => &TrapezoidalProfileGenerator,
        }
    }

    /**
     * Supply identical shared constraints to both laws and jerk to S-curve.
     */
    pub(super) fn constraints(
        self,
        velocity: Scalar,
        acceleration: Scalar,
        deceleration: Scalar,
        jerk: Scalar,
    ) -> Result<ProgressConstraints, BenchmarkError> {
        ProgressConstraints::new(
            Some(velocity),
            Some(acceleration),
            Some(deceleration),
            (self == Self::SCurve).then_some(jerk),
        )
        .map_err(|error| BenchmarkError::new(error.to_string()))
    }
}

/**
 * Preserve the production profile error as benchmark failure context.
 */
pub(super) fn profile_error(error: ProfileError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}
