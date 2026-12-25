//! Standard motion behaviors, machine models, validation rules, metrics, and
//! G-code instructions for Boundless.
#![forbid(unsafe_code)]

pub mod dialects;
pub mod edm;
pub mod gcode;
pub mod kinematics;
pub mod metrics;
pub mod path_strategy;
pub mod validation;

pub use boundless_primitives::{
    AdaptiveWindow, ConstantVelocityProfile, Dwell, ExactStopLookAhead, FixedWindow,
    ForwardBackwardLookAhead, LinearMovement, LinearMovementBuilder, SCurveMotionLaw,
    SCurveProfile, TimedMovementPrimitive, TrapezoidalProfileGenerator, TrapezoidalVelocityProfile,
    VirtualBus, look_ahead, primitives, profiles, streaming,
};
pub use metrics::EuclideanMetric;
pub use path_strategy::{CircularBlendingStrategy, ExactPathStrategy};
pub use validation::PositionLimitValidator;
