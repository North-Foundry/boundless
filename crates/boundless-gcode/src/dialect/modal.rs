use crate::{InstructionSelector, ModalGroupId, SchemaError};

/// Persistent modal selection state for one interpreter session.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ModalState {
    active: Vec<(ModalGroupId, InstructionSelector)>,
}

impl ModalState {
    /**
     * Borrow the active instruction for a modal group.
     */
    pub fn active(&self, group: &ModalGroupId) -> Option<&InstructionSelector> {
        self.active
            .iter()
            .find(|(id, _)| id == group)
            .map(|(_, selector)| selector)
    }

    /**
     * Borrow the active instruction by group identifier text.
     */
    pub fn active_by_name(&self, group: &str) -> Option<&InstructionSelector> {
        self.active
            .iter()
            .find(|(id, _)| id.as_str() == group)
            .map(|(_, selector)| selector)
    }

    /**
     * Iterate over active group selections in assignment order.
     */
    pub fn entries(&self) -> impl Iterator<Item = (&ModalGroupId, &InstructionSelector)> {
        self.active.iter().map(|(id, selector)| (id, selector))
    }

    /**
     * Replace or insert one active modal selection.
     */
    pub(super) fn set(&mut self, group: ModalGroupId, selector: InstructionSelector) {
        if let Some((_, active)) = self.active.iter_mut().find(|(id, _)| id == &group) {
            *active = selector;
        } else {
            self.active.push((group, selector));
        }
    }
}

/// Merged modal policy for one dialect group.
#[derive(Clone, Debug, PartialEq)]
pub struct ModalGroupInfo {
    pub(super) id: ModalGroupId,
    pub(super) implicit: bool,
    pub(super) initial: Option<InstructionSelector>,
}

impl ModalGroupInfo {
    /**
     * Borrow the group identifier.
     */
    pub fn id(&self) -> &ModalGroupId {
        &self.id
    }

    /**
     * Report whether the active instruction may be invoked implicitly.
     */
    pub fn implicit(&self) -> bool {
        self.implicit
    }

    /**
     * Borrow the configured initial selector.
     */
    pub fn initial(&self) -> Option<&InstructionSelector> {
        self.initial.as_ref()
    }
}

/// Explicit modal-group declaration used while composing a dialect.
#[derive(Clone, Debug)]
pub struct ModalGroup {
    pub(super) id: Result<ModalGroupId, SchemaError>,
    pub(super) implicit: Option<bool>,
}

impl ModalGroup {
    /**
     * Declare a modal group by identifier.
     */
    pub fn new(id: impl AsRef<str>) -> Self {
        Self {
            id: ModalGroupId::new(id.as_ref()),
            implicit: None,
        }
    }

    /**
     * Set whether the active instruction in this group can be invoked implicitly.
     */
    pub fn implicit(mut self, implicit: bool) -> Self {
        self.implicit = Some(implicit);
        self
    }

    /**
     * Enable implicit invocation for this group.
     */
    pub fn implicit_invocation(self) -> Self {
        self.implicit(true)
    }
}
