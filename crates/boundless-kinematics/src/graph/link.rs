use crate::identity::LinkId;

/// A named rigid mechanical body.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Link {
    id: LinkId,
    name: String,
}

impl Link {
    /**
     * Create a link owned by one model identity.
     */
    pub(crate) fn new(id: LinkId, name: String) -> Self {
        Self { id, name }
    }

    /**
     * Return the link identity.
     */
    pub const fn id(&self) -> LinkId {
        self.id
    }

    /**
     * Return the human-readable link name.
     */
    pub fn name(&self) -> &str {
        &self.name
    }
}
