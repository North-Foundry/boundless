/// Stable zero-based index of an axis within its axis space.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct AxisId(usize);

impl AxisId {
    /**
     * Return this axis's stable zero-based position in its axis space.
     */
    pub fn index(self) -> usize {
        self.0
    }

    /**
     * Create an identifier for the axis at the supplied index.
     */
    pub(crate) fn new(index: usize) -> Self {
        Self(index)
    }
}
