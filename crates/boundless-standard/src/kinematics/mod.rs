//! Standard machine models built with
//! [`KinematicGraphBuilder`](boundless_kinematics::graph::KinematicGraphBuilder).
//! Use [`MachineKinematics`](boundless_kinematics::MachineKinematics) to work
//! with any model through the same graph and frame interface.

mod bed_slinger;
mod cartesian_xyzc;

pub use bed_slinger::{
    BedSlinger, BedSlingerActuators, BedSlingerBuilder, BedSlingerFrames, BedSlingerJoints,
};
pub use cartesian_xyzc::{
    CartesianXYZCHead, CartesianXYZCHeadKind, CartesianXYZCTable, CartesianXYZCTableKind,
    RotaryActuators, RotaryBuilder, RotaryConfiguration, RotaryFrames, RotaryJoints, RotationSense,
};
