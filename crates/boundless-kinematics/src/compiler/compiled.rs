use std::ops::Range;
use std::sync::Arc;

use boundless_math::Transform3;

use crate::KinematicsError;
use crate::actuators::Actuator;
use crate::constraints::KinematicConstraint;
use crate::graph::{Joint, JointControl};
use crate::identity::{
    ActuatorId, ConstraintId, FrameId, JointId, LinkId, ModelIdentity, TransmissionId,
};
use crate::joints::{JointLimits, JointModel, TangentKind};
use crate::transmissions::Transmission;

/// One joint compiled into indexed runtime ranges and immutable metadata.
#[derive(Clone)]
pub struct CompiledJoint {
    id: JointId,
    name: String,
    parent_link_index: usize,
    child_link_index: usize,
    position_range: Range<usize>,
    tangent_range: Range<usize>,
    placement: Transform3,
    model: Arc<dyn JointModel>,
    limits: JointLimits,
    control: JointControl,
}

impl CompiledJoint {
    /**
     * Return the joint identity.
     */
    pub const fn id(&self) -> JointId {
        self.id
    }

    /**
     * Return the human-readable joint name.
     */
    pub fn name(&self) -> &str {
        &self.name
    }

    /**
     * Return the parent link index in compiled link storage.
     */
    pub const fn parent_link_index(&self) -> usize {
        self.parent_link_index
    }

    /**
     * Return the child link index in compiled link storage.
     */
    pub const fn child_link_index(&self) -> usize {
        self.child_link_index
    }

    /**
     * Return the global position-coordinate range.
     */
    pub fn position_range(&self) -> Range<usize> {
        self.position_range.clone()
    }

    /**
     * Return the global tangent-coordinate range.
     */
    pub fn tangent_range(&self) -> Range<usize> {
        self.tangent_range.clone()
    }

    /**
     * Return the fixed parent-to-joint placement.
     */
    pub const fn placement(&self) -> Transform3 {
        self.placement
    }

    /**
     * Borrow the variable joint model.
     */
    pub fn model(&self) -> &dyn JointModel {
        self.model.as_ref()
    }

    /**
     * Borrow the shared joint model handle.
     */
    pub fn shared_model(&self) -> &Arc<dyn JointModel> {
        &self.model
    }

    /**
     * Borrow the configured joint limits.
     */
    pub const fn limits(&self) -> &JointLimits {
        &self.limits
    }

    /**
     * Return the joint control classification.
     */
    pub const fn control(&self) -> JointControl {
        self.control
    }

    /**
     * Construct a compiled joint from validated ranges and metadata.
     */
    pub(crate) fn from_joint(
        joint: &Joint,
        parent_link_index: usize,
        child_link_index: usize,
        position_range: Range<usize>,
        tangent_range: Range<usize>,
    ) -> Self {
        Self {
            id: joint.id(),
            name: joint.name().to_owned(),
            parent_link_index,
            child_link_index,
            position_range,
            tangent_range,
            placement: joint.placement(),
            model: joint.shared_model(),
            limits: joint.limits().clone(),
            control: joint.control(),
        }
    }
}

/// One frame compiled into its supporting link index and fixed placement.
#[derive(Clone, Debug)]
pub struct CompiledFrame {
    id: FrameId,
    name: String,
    link_index: usize,
    placement: Transform3,
}

impl CompiledFrame {
    /**
     * Return the frame identity.
     */
    pub const fn id(&self) -> FrameId {
        self.id
    }

    /**
     * Return the frame name.
     */
    pub fn name(&self) -> &str {
        &self.name
    }

    /**
     * Return the supporting link index.
     */
    pub const fn link_index(&self) -> usize {
        self.link_index
    }

    /**
     * Return the fixed frame placement relative to its link.
     */
    pub const fn placement(&self) -> Transform3 {
        self.placement
    }

    /**
     * Construct a compiled frame.
     */
    pub(crate) fn new(id: FrameId, name: String, link_index: usize, placement: Transform3) -> Self {
        Self {
            id,
            name,
            link_index,
            placement,
        }
    }
}

/// One transmission compiled into absolute joint-coordinate writers.
#[derive(Clone)]
pub struct CompiledTransmission {
    id: TransmissionId,
    actuator_index: usize,
    transmission: Arc<dyn Transmission>,
    target_indices: Vec<usize>,
}

impl CompiledTransmission {
    /**
     * Return the transmission identity.
     */
    pub const fn id(&self) -> TransmissionId {
        self.id
    }

    /**
     * Return the driving actuator index.
     */
    pub const fn actuator_index(&self) -> usize {
        self.actuator_index
    }

    /**
     * Borrow the coordinate mapping.
     */
    pub fn transmission(&self) -> &dyn Transmission {
        self.transmission.as_ref()
    }

    /**
     * Borrow the absolute joint-coordinate indices written by this mapping.
     */
    pub fn target_indices(&self) -> &[usize] {
        &self.target_indices
    }

    /**
     * Construct a compiled transmission.
     */
    pub(crate) fn new(
        id: TransmissionId,
        actuator_index: usize,
        transmission: Arc<dyn Transmission>,
        target_indices: Vec<usize>,
    ) -> Self {
        Self {
            id,
            actuator_index,
            transmission,
            target_indices,
        }
    }
}

/// One constraint compiled with its residual dimension.
#[derive(Clone)]
pub struct CompiledConstraint {
    id: ConstraintId,
    name: String,
    constraint: Arc<dyn KinematicConstraint>,
    dimension: usize,
}

impl CompiledConstraint {
    /**
     * Return the constraint identity.
     */
    pub const fn id(&self) -> ConstraintId {
        self.id
    }

    /**
     * Return the constraint name.
     */
    pub fn name(&self) -> &str {
        &self.name
    }

    /**
     * Borrow the constraint implementation.
     */
    pub fn constraint(&self) -> &dyn KinematicConstraint {
        self.constraint.as_ref()
    }

    /**
     * Return the residual dimension.
     */
    pub const fn dimension(&self) -> usize {
        self.dimension
    }

    /**
     * Construct a compiled constraint.
     */
    pub(crate) fn new(
        id: ConstraintId,
        name: String,
        constraint: Arc<dyn KinematicConstraint>,
        dimension: usize,
    ) -> Self {
        Self {
            id,
            name,
            constraint,
            dimension,
        }
    }
}

/** Immutable state shared by every compiled-model clone and runtime. */
pub(crate) struct CompiledInner {
    pub(crate) model: ModelIdentity,
    pub(crate) root: LinkId,
    pub(crate) links: Vec<LinkId>,
    pub(crate) link_names: Vec<String>,
    pub(crate) joints: Vec<CompiledJoint>,
    pub(crate) traversal: Vec<usize>,
    pub(crate) frames: Vec<CompiledFrame>,
    pub(crate) actuators: Vec<Actuator>,
    pub(crate) transmissions: Vec<CompiledTransmission>,
    pub(crate) constraints: Vec<CompiledConstraint>,
    pub(crate) position_dimension: usize,
    pub(crate) tangent_dimension: usize,
    pub(crate) tangent_kinds: Vec<TangentKind>,
    pub(crate) tangent_owners: Vec<usize>,
    pub(crate) constraint_dimension: usize,
}

/// Immutable compiled kinematics shared cheaply through reference counting.
#[derive(Clone)]
pub struct CompiledKinematics {
    pub(crate) inner: Arc<CompiledInner>,
}

impl CompiledKinematics {
    /**
     * Construct a compiled model from a fully validated inner snapshot.
     */
    pub(crate) fn from_inner(inner: Arc<CompiledInner>) -> Self {
        Self { inner }
    }

    /**
     * Return the owning model identity.
     */
    pub fn model_identity(&self) -> ModelIdentity {
        self.inner.model
    }

    /**
     * Return the designated root link identity.
     */
    pub fn root_link(&self) -> LinkId {
        self.inner.root
    }

    /**
     * Return the number of links.
     */
    pub fn link_count(&self) -> usize {
        self.inner.links.len()
    }

    /**
     * Return the number of joints.
     */
    pub fn joint_count(&self) -> usize {
        self.inner.joints.len()
    }

    /**
     * Return the number of frames.
     */
    pub fn frame_count(&self) -> usize {
        self.inner.frames.len()
    }

    /**
     * Return the total position-coordinate dimension.
     */
    pub fn position_dimension(&self) -> usize {
        self.inner.position_dimension
    }

    /**
     * Return the total tangent-coordinate dimension.
     */
    pub fn tangent_dimension(&self) -> usize {
        self.inner.tangent_dimension
    }

    /**
     * Return the concatenated constraint residual dimension.
     */
    pub fn constraint_dimension(&self) -> usize {
        self.inner.constraint_dimension
    }

    /**
     * Borrow links in deterministic insertion order.
     */
    pub fn links(&self) -> &[LinkId] {
        &self.inner.links
    }

    /**
     * Borrow joints in deterministic insertion order.
     */
    pub fn joints(&self) -> &[CompiledJoint] {
        &self.inner.joints
    }

    /**
     * Borrow frames in deterministic insertion order.
     */
    pub fn frames(&self) -> &[CompiledFrame] {
        &self.inner.frames
    }

    /**
     * Borrow actuators in deterministic insertion order.
     */
    pub fn actuators(&self) -> &[Actuator] {
        &self.inner.actuators
    }

    /**
     * Borrow transmissions in deterministic insertion order.
     */
    pub fn transmissions(&self) -> &[CompiledTransmission] {
        &self.inner.transmissions
    }

    /**
     * Borrow constraints in deterministic insertion order.
     */
    pub fn constraints(&self) -> &[CompiledConstraint] {
        &self.inner.constraints
    }

    /**
     * Return joint insertion indices in forward evaluation order.
     */
    pub fn traversal(&self) -> &[usize] {
        &self.inner.traversal
    }

    /**
     * Return the tangent classification for one global tangent coordinate.
     */
    pub fn tangent_kind(&self, tangent_index: usize) -> Option<TangentKind> {
        self.inner.tangent_kinds.get(tangent_index).copied()
    }

    /**
     * Return the joint insertion index owning one global tangent coordinate.
     */
    pub fn tangent_owner(&self, tangent_index: usize) -> Option<usize> {
        self.inner.tangent_owners.get(tangent_index).copied()
    }

    /**
     * Return every tangent coordinate belonging to actively controlled joints.
     */
    pub fn active_tangent_indices(&self) -> Vec<usize> {
        self.inner
            .joints
            .iter()
            .filter(|joint| joint.control() == JointControl::Active)
            .flat_map(|joint| joint.tangent_range())
            .collect()
    }

    /**
     * Return the human-readable link name by index.
     */
    pub fn link_name(&self, index: usize) -> Option<&str> {
        self.inner.link_names.get(index).map(String::as_str)
    }

    /**
     * Resolve a joint identity with model ownership validation.
     */
    pub fn joint(&self, id: JointId) -> Result<&CompiledJoint, KinematicsError> {
        require_model(self.inner.model, id.model())?;
        self.inner
            .joints
            .get(id.index())
            .ok_or(KinematicsError::InvalidJointReference { joint: id })
    }

    /**
     * Resolve a frame identity with model ownership validation.
     */
    pub fn frame(&self, id: FrameId) -> Result<&CompiledFrame, KinematicsError> {
        require_model(self.inner.model, id.model())?;
        self.inner
            .frames
            .get(id.index())
            .ok_or(KinematicsError::InvalidFrameReference)
    }

    /**
     * Resolve an actuator identity with model ownership validation.
     */
    pub fn actuator(&self, id: ActuatorId) -> Result<&Actuator, KinematicsError> {
        require_model(self.inner.model, id.model())?;
        self.inner
            .actuators
            .get(id.index())
            .ok_or(KinematicsError::InvalidActuatorReference)
    }

    /**
     * Build the neutral configuration for this compiled model.
     */
    pub fn neutral_configuration(
        &self,
    ) -> Result<crate::runtime::KinematicConfiguration, KinematicsError> {
        crate::runtime::KinematicConfiguration::neutral(self)
    }

    /**
     * Create one independent runtime workspace sharing this compiled model.
     */
    pub fn create_runtime(&self) -> Result<crate::runtime::KinematicRuntime, KinematicsError> {
        crate::runtime::KinematicRuntime::new(self.clone())
    }
}

/**
 * Reject identities owned by another model.
 */
pub(crate) fn require_model(
    expected: ModelIdentity,
    actual: ModelIdentity,
) -> Result<(), KinematicsError> {
    if expected == actual {
        Ok(())
    } else {
        Err(KinematicsError::InvalidModelIdentity { expected, actual })
    }
}
