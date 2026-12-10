use std::sync::Arc;

use boundless_math::Transform3;

use crate::identity::{JointId, LinkId};
use crate::joints::{JointLimits, JointModel};

/// Whether a joint is actively commanded or exists as a passive degree of freedom.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointControl {
    /// The joint coordinates may be independently commanded.
    Active,
    /// The joint coordinates are determined by other mechanics or constraints.
    Passive,
}

/// Role of a connection in the mechanical topology.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointTopology {
    /// A connection in the deterministic spanning tree.
    SpanningTree,
    /// An explicitly represented loop-closure connection.
    LoopClosure,
}

/// Construction inputs shared by the builder and composition paths.
pub(crate) struct JointSpec {
    pub(crate) parent: LinkId,
    pub(crate) child: LinkId,
    pub(crate) placement: Transform3,
    pub(crate) model: Arc<dyn JointModel>,
    pub(crate) limits: JointLimits,
    pub(crate) control: JointControl,
    pub(crate) topology: JointTopology,
}

/**
 * A mechanical connection between a parent and child link.
 *
 * The joint evaluation convention is
 * `T_world_child = T_world_parent * placement * model.transform(q)`.
 */
#[derive(Clone)]
pub struct Joint {
    id: JointId,
    name: String,
    parent: LinkId,
    child: LinkId,
    placement: Transform3,
    model: Arc<dyn JointModel>,
    limits: JointLimits,
    control: JointControl,
    topology: JointTopology,
}

impl Joint {
    /**
     * Create a joint from validated link references and one joint model.
     */
    pub(crate) fn new(id: JointId, name: String, spec: JointSpec) -> Self {
        Self {
            id,
            name,
            parent: spec.parent,
            child: spec.child,
            placement: spec.placement,
            model: spec.model,
            limits: spec.limits,
            control: spec.control,
            topology: spec.topology,
        }
    }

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
     * Return the parent link identity.
     */
    pub const fn parent(&self) -> LinkId {
        self.parent
    }

    /**
     * Return the child link identity.
     */
    pub const fn child(&self) -> LinkId {
        self.child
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
    pub(crate) fn shared_model(&self) -> Arc<dyn JointModel> {
        Arc::clone(&self.model)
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
     * Return the joint topology role.
     */
    pub const fn topology(&self) -> JointTopology {
        self.topology
    }
}
