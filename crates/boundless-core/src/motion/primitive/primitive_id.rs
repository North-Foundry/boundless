/// A deterministic, executor-local identity assigned in enqueue order.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct PrimitiveId(u64);

impl PrimitiveId {
    /**
     * Construct an identity assigned by an executor's queue.
     */
    pub(crate) fn new(value: u64) -> Self {
        Self(value)
    }

    /**
     * Return the integer identity for correlation with application records.
     */
    pub fn value(self) -> u64 {
        self.0
    }
}
