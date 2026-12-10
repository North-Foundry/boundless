use std::marker::PhantomData;

use boundless_math::{Transform3, Vector3};

use crate::KinematicsError;
use crate::joints::JointLimits;

use super::{CartesianXYZCHead, CartesianXYZCTable};

/// Mark a builder that constructs the rotary-head topology.
#[derive(Clone, Copy, Debug)]
pub struct CartesianXYZCHeadKind;

/// Mark a builder that constructs the rotary-table topology.
#[derive(Clone, Copy, Debug)]
pub struct CartesianXYZCTableKind;

/// Positive-C rotation direction in the machine's right-handed coordinate system.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RotationSense {
    /// A positive C command rotates clockwise when viewed from above.
    #[default]
    ClockwisePositive,
    /// A positive C command rotates counterclockwise when viewed from above.
    CounterclockwisePositive,
}

/**
 * Reusable XYZC configuration. Angular coordinates are radians;
 * translations use the machine's configured length unit.
 */
#[derive(Clone, Debug)]
pub struct RotaryConfiguration {
    pub x_direction: Vector3,
    pub y_direction: Vector3,
    pub z_direction: Vector3,
    pub x_placement: Transform3,
    pub y_placement: Transform3,
    pub z_placement: Transform3,
    pub c_placement: Transform3,
    pub rotation_sense: RotationSense,
    pub tool_placement: Transform3,
    pub workpiece_placement: Transform3,
    pub x_limits: JointLimits,
    pub y_limits: JointLimits,
    pub z_limits: JointLimits,
    pub c_limits: JointLimits,
}

impl RotaryConfiguration {
    /**
     * Create defaults with identity placements, XYZ unit directions, an
     * upward table axis, clockwise-positive C, and unbounded limits.
     */
    pub fn new() -> Self {
        Self {
            x_direction: Vector3::unit_x(),
            y_direction: Vector3::unit_y(),
            z_direction: Vector3::unit_z(),
            x_placement: Transform3::identity(),
            y_placement: Transform3::identity(),
            z_placement: Transform3::identity(),
            c_placement: Transform3::identity(),
            rotation_sense: RotationSense::default(),
            tool_placement: Transform3::identity(),
            workpiece_placement: Transform3::identity(),
            x_limits: JointLimits::unbounded(1),
            y_limits: JointLimits::unbounded(1),
            z_limits: JointLimits::unbounded(1),
            c_limits: JointLimits::unbounded(1),
        }
    }

    /**
     * Return the configured C joint axis. Clockwise-positive uses negative Z.
     */
    pub fn c_direction(&self) -> Vector3 {
        match self.rotation_sense {
            RotationSense::ClockwisePositive => Vector3::negative_unit_z(),
            RotationSense::CounterclockwisePositive => Vector3::unit_z(),
        }
    }

    /**
     * Require one-dimensional limits for every XYZC joint.
     */
    pub fn validate(&self) -> Result<(), KinematicsError> {
        for limits in [
            &self.x_limits,
            &self.y_limits,
            &self.z_limits,
            &self.c_limits,
        ] {
            if limits.dimension() != 1 {
                return Err(KinematicsError::DimensionMismatch {
                    expected: 1,
                    actual: limits.dimension(),
                });
            }
        }
        Ok(())
    }
}

impl Default for RotaryConfiguration {
    /**
     * Create the documented default XYZC configuration.
     */
    fn default() -> Self {
        Self::new()
    }
}

/// Typestate builder shared by the head-rotary and table-rotary XYZC models.
#[derive(Clone, Debug)]
pub struct RotaryBuilder<Kind> {
    configuration: RotaryConfiguration,
    marker: PhantomData<Kind>,
}

impl<Kind> RotaryBuilder<Kind> {
    /**
     * Create the shared default configuration for one topology kind.
     */
    pub fn new() -> Self {
        Self {
            configuration: RotaryConfiguration::new(),
            marker: PhantomData,
        }
    }

    /**
     * Borrow the configuration being assembled.
     */
    pub const fn configuration(&self) -> &RotaryConfiguration {
        &self.configuration
    }

    /**
     * Replace the three linear joint directions.
     */
    pub const fn with_axis_directions(mut self, x: Vector3, y: Vector3, z: Vector3) -> Self {
        self.configuration.x_direction = x;
        self.configuration.y_direction = y;
        self.configuration.z_direction = z;
        self
    }

    /**
     * Replace the three linear fixed joint placements.
     */
    pub const fn with_axis_placements(
        mut self,
        x: Transform3,
        y: Transform3,
        z: Transform3,
    ) -> Self {
        self.configuration.x_placement = x;
        self.configuration.y_placement = y;
        self.configuration.z_placement = z;
        self
    }

    /**
     * Replace the fixed C joint placement in its local parent link.
     */
    pub const fn with_c_placement(mut self, placement: Transform3) -> Self {
        self.configuration.c_placement = placement;
        self
    }

    /**
     * Replace the positive-C rotation sense.
     */
    pub const fn with_rotation_sense(mut self, sense: RotationSense) -> Self {
        self.configuration.rotation_sense = sense;
        self
    }

    /**
     * Configure clockwise-positive or counterclockwise-positive C behavior.
     */
    pub const fn with_clockwise_positive_c(mut self, clockwise: bool) -> Self {
        self.configuration.rotation_sense = if clockwise {
            RotationSense::ClockwisePositive
        } else {
            RotationSense::CounterclockwisePositive
        };
        self
    }

    /**
     * Replace the fixed tool-TCP placement on the tool head.
     */
    pub const fn with_tool_placement(mut self, placement: Transform3) -> Self {
        self.configuration.tool_placement = placement;
        self
    }

    /**
     * Replace the fixed workpiece placement on its supporting link.
     */
    pub const fn with_workpiece_placement(mut self, placement: Transform3) -> Self {
        self.configuration.workpiece_placement = placement;
        self
    }

    /**
     * Replace the three linear joint limits.
     */
    pub fn with_axis_limits(mut self, x: JointLimits, y: JointLimits, z: JointLimits) -> Self {
        self.configuration.x_limits = x;
        self.configuration.y_limits = y;
        self.configuration.z_limits = z;
        self
    }

    /**
     * Replace the unwrapped rotary C limits.
     */
    pub fn with_c_limits(mut self, limits: JointLimits) -> Self {
        self.configuration.c_limits = limits;
        self
    }
}

impl<Kind> Default for RotaryBuilder<Kind> {
    /**
     * Create the shared default configuration.
     */
    fn default() -> Self {
        Self::new()
    }
}

impl RotaryBuilder<CartesianXYZCHeadKind> {
    /**
     * Build the rotary-head reference topology.
     */
    pub fn build(self) -> Result<CartesianXYZCHead, KinematicsError> {
        self.configuration.validate()?;
        super::head::build(self.configuration)
    }
}

impl RotaryBuilder<CartesianXYZCTableKind> {
    /**
     * Build the rotary-table reference topology.
     */
    pub fn build(self) -> Result<CartesianXYZCTable, KinematicsError> {
        self.configuration.validate()?;
        super::table::build(self.configuration)
    }
}
