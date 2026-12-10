use boundless_math::Transform3;

use crate::identity::{FrameId, LinkId};

/// A named coordinate frame rigidly attached to one link.
#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    id: FrameId,
    name: String,
    link: LinkId,
    placement: Transform3,
}

impl Frame {
    /**
     * Create a frame attached to a link through a fixed placement.
     */
    pub(crate) fn new(id: FrameId, name: String, link: LinkId, placement: Transform3) -> Self {
        Self {
            id,
            name,
            link,
            placement,
        }
    }

    /**
     * Return the frame identity.
     */
    pub const fn id(&self) -> FrameId {
        self.id
    }

    /**
     * Return the human-readable frame name.
     */
    pub fn name(&self) -> &str {
        &self.name
    }

    /**
     * Return the supporting link identity.
     */
    pub const fn link(&self) -> LinkId {
        self.link
    }

    /**
     * Return the fixed frame placement relative to its link.
     */
    pub const fn placement(&self) -> Transform3 {
        self.placement
    }
}
