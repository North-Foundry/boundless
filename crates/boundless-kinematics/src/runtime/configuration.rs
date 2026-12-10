use boundless_math::Scalar;
use std::fmt;

use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::identity::{ActuatorId, JointId, ModelIdentity};

/// Mutable joint configuration associated with one compiled model.
pub struct KinematicConfiguration {
    kinematics: CompiledKinematics,
    coordinates: Vec<Scalar>,
    actuator_coordinates: Vec<Option<Vec<Scalar>>>,
}

impl Clone for KinematicConfiguration {
    /**
     * Clone the shared model, coordinates and recorded actuator commands.
     */
    fn clone(&self) -> Self {
        Self {
            kinematics: self.kinematics.clone(),
            coordinates: self.coordinates.clone(),
            actuator_coordinates: self.actuator_coordinates.clone(),
        }
    }

    /**
     * Reuse existing coordinate and actuator storage when cloning.
     */
    fn clone_from(&mut self, source: &Self) {
        self.kinematics.clone_from(&source.kinematics);
        self.coordinates.clone_from(&source.coordinates);
        self.actuator_coordinates
            .clone_from(&source.actuator_coordinates);
    }
}

impl KinematicConfiguration {
    /**
     * Construct the neutral configuration by concatenating every joint model's
     * neutral coordinates and validating limits.
     */
    pub(crate) fn neutral(kinematics: &CompiledKinematics) -> Result<Self, KinematicsError> {
        let mut coordinates = vec![0.0; kinematics.position_dimension()];
        for joint in kinematics.joints() {
            joint
                .model()
                .neutral(&mut coordinates[joint.position_range()])?;
        }
        let configuration = Self {
            kinematics: kinematics.clone(),
            coordinates,
            actuator_coordinates: vec![None; kinematics.actuators().len()],
        };
        configuration.validate()?;
        Ok(configuration)
    }

    /**
     * Construct a configuration from ordered global position coordinates.
     */
    pub fn from_coordinates(
        kinematics: &CompiledKinematics,
        coordinates: Vec<Scalar>,
    ) -> Result<Self, KinematicsError> {
        let configuration = Self {
            kinematics: kinematics.clone(),
            coordinates,
            actuator_coordinates: vec![None; kinematics.actuators().len()],
        };
        configuration.validate()?;
        Ok(configuration)
    }

    /**
     * Return the compiled model identity.
     */
    pub fn model_identity(&self) -> ModelIdentity {
        self.kinematics.model_identity()
    }

    /**
     * Borrow the compiled model used for coordinate addressing.
     */
    pub const fn kinematics(&self) -> &CompiledKinematics {
        &self.kinematics
    }

    /**
     * Borrow all ordered global position coordinates.
     */
    pub fn coordinates(&self) -> &[Scalar] {
        &self.coordinates
    }

    /**
     * Return the total position dimension.
     */
    pub fn dimension(&self) -> usize {
        self.coordinates.len()
    }

    /**
     * Validate model identity, every joint model invariant, and every joint limit.
     */
    pub fn validate(&self) -> Result<(), KinematicsError> {
        if self.coordinates.len() != self.kinematics.position_dimension() {
            return Err(KinematicsError::DimensionMismatch {
                expected: self.kinematics.position_dimension(),
                actual: self.coordinates.len(),
            });
        }
        for joint in self.kinematics.joints() {
            let coordinates = &self.coordinates[joint.position_range()];
            joint.model().validate(coordinates)?;
            joint.limits().validate(joint.id(), coordinates)?;
        }
        Ok(())
    }

    /**
     * Read one joint's position coordinates through its typed identity.
     */
    pub fn joint_coordinates(&self, joint: JointId) -> Result<&[Scalar], KinematicsError> {
        let joint = self.kinematics.joint(joint)?;
        Ok(&self.coordinates[joint.position_range()])
    }

    /**
     * Replace one joint's position coordinates after model and limit validation.
     * Manual joint writes invalidate recorded actuator commands.
     */
    pub fn set_joint(
        &mut self,
        joint: JointId,
        coordinates: &[Scalar],
    ) -> Result<(), KinematicsError> {
        let compiled = self.kinematics.joint(joint)?;
        let range = compiled.position_range();
        if range.len() != coordinates.len() {
            return Err(KinematicsError::DimensionMismatch {
                expected: range.len(),
                actual: coordinates.len(),
            });
        }
        compiled.model().validate(coordinates)?;
        compiled.limits().validate(joint, coordinates)?;
        self.coordinates[range].copy_from_slice(coordinates);
        self.actuator_coordinates.fill(None);
        Ok(())
    }

    /**
     * Integrate global tangent increments into preallocated output storage.
     * The output is unspecified when an error is returned and must be discarded.
     */
    pub fn integrate_into(
        &self,
        increments: &[Scalar],
        output: &mut Self,
    ) -> Result<(), KinematicsError> {
        self.require_same_model(output)?;
        if increments.len() != self.kinematics.tangent_dimension() {
            return Err(KinematicsError::DimensionMismatch {
                expected: self.kinematics.tangent_dimension(),
                actual: increments.len(),
            });
        }
        if increments.iter().any(|value| !value.is_finite()) {
            return Err(KinematicsError::InvalidConfiguration {
                reason: "tangent increments must be finite".to_owned(),
            });
        }
        for joint in self.kinematics.joints() {
            joint.model().integrate(
                &self.coordinates[joint.position_range()],
                &increments[joint.tangent_range()],
                &mut output.coordinates[joint.position_range()],
            )?;
        }
        output.actuator_coordinates.fill(None);
        output.validate()
    }

    /**
     * Integrate global tangent increments into a new configuration.
     */
    pub fn integrated(&self, increments: &[Scalar]) -> Result<Self, KinematicsError> {
        let mut output = self.clone();
        self.integrate_into(increments, &mut output)?;
        Ok(output)
    }

    /**
     * Compute the tangent increment that integrates `self` into `other`.
     */
    pub fn difference(&self, other: &Self, output: &mut [Scalar]) -> Result<(), KinematicsError> {
        self.require_same_model(other)?;
        if output.len() != self.kinematics.tangent_dimension() {
            return Err(KinematicsError::DimensionMismatch {
                expected: self.kinematics.tangent_dimension(),
                actual: output.len(),
            });
        }
        for joint in self.kinematics.joints() {
            joint.model().difference(
                &self.coordinates[joint.position_range()],
                &other.coordinates[joint.position_range()],
                &mut output[joint.tangent_range()],
            )?;
        }
        if output.iter().any(|value| !value.is_finite()) {
            return Err(KinematicsError::NumericalFailure {
                reason: "configuration difference produced non-finite values".to_owned(),
            });
        }
        Ok(())
    }

    /**
     * Copy only joint coordinates for an evaluation candidate. Actuator-input
     * records are cleared without cloning their storage, keeping repeated
     * Jacobian and backtracking candidates allocation-free.
     */
    pub(crate) fn prepare_evaluation_copy(&mut self, other: &Self) -> Result<(), KinematicsError> {
        self.require_same_model(other)?;
        if self.coordinates.len() != other.coordinates.len() {
            return Err(KinematicsError::DimensionMismatch {
                expected: other.coordinates.len(),
                actual: self.coordinates.len(),
            });
        }
        self.coordinates.clone_from(&other.coordinates);
        self.actuator_coordinates.fill(None);
        Ok(())
    }

    /**
     * Apply all transmissions owned by one actuator into a transactional
     * candidate configuration, then commit only after model and limit validation.
     */
    pub fn set_actuator_coordinates(
        &mut self,
        actuator: ActuatorId,
        values: &[Scalar],
    ) -> Result<(), KinematicsError> {
        let descriptor = self.kinematics.actuator(actuator)?;
        if values.len() != descriptor.dimension() {
            return Err(KinematicsError::DimensionMismatch {
                expected: descriptor.dimension(),
                actual: values.len(),
            });
        }
        if values.iter().any(|value| !value.is_finite()) {
            return Err(KinematicsError::InvalidConfiguration {
                reason: "actuator coordinates must be finite".to_owned(),
            });
        }
        let mounts = self
            .kinematics
            .transmissions()
            .iter()
            .enumerate()
            .filter(|(_, mount)| mount.actuator_index() == actuator.index())
            .map(|(index, _)| index)
            .collect::<Vec<_>>();
        if mounts.is_empty() {
            return Err(KinematicsError::InvalidTransmission {
                reason: "actuator has no transmission".to_owned(),
            });
        }
        let mut candidate = self.coordinates.clone();
        for index in mounts {
            let mount = &self.kinematics.transmissions()[index];
            let mut produced = vec![0.0; mount.transmission().output_dimension()];
            mount.transmission().apply(values, &mut produced)?;
            for (&coordinate, &value) in mount.target_indices().iter().zip(&produced) {
                candidate[coordinate] = value;
            }
        }
        let mut next = self.clone();
        next.coordinates = candidate;
        next.validate()?;
        next.actuator_coordinates[actuator.index()] = Some(values.to_vec());
        *self = next;
        Ok(())
    }

    /**
     * Read the last actuator command recorded for one actuator, if any.
     */
    pub fn actuator_coordinates(
        &self,
        actuator: ActuatorId,
    ) -> Result<Option<&[Scalar]>, KinematicsError> {
        self.kinematics.actuator(actuator)?;
        Ok(self
            .actuator_coordinates
            .get(actuator.index())
            .and_then(|values| values.as_deref()))
    }

    /**
     * Reject a configuration compiled from a different mechanical model.
     */
    fn require_same_model(&self, other: &Self) -> Result<(), KinematicsError> {
        let expected = self.model_identity();
        let actual = other.model_identity();
        if expected == actual {
            Ok(())
        } else {
            Err(KinematicsError::InvalidModelIdentity { expected, actual })
        }
    }
}

impl fmt::Debug for KinematicConfiguration {
    /**
     * Render model identity and ordered coordinates without exposing compiled internals.
     */
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("KinematicConfiguration")
            .field("model", &self.model_identity())
            .field("coordinates", &self.coordinates)
            .finish()
    }
}
