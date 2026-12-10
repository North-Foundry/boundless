use crate::identity::JointId;

/// One scalar position coordinate selected from a joint configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct JointCoordinate {
    joint: JointId,
    index: usize,
}

impl JointCoordinate {
    /**
     * Select a zero-based position coordinate from a joint.
     */
    pub const fn new(joint: JointId, index: usize) -> Self {
        Self { joint, index }
    }

    /**
     * Return the selected joint identity.
     */
    pub const fn joint(self) -> JointId {
        self.joint
    }

    /**
     * Return the zero-based coordinate index.
     */
    pub const fn index(self) -> usize {
        self.index
    }
}
