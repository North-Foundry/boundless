use boundless_math::Scalar;

/// A commanded position and its location in the virtual execution sequence.
#[derive(Clone, Debug, PartialEq)]
pub struct TraceSample {
    index: usize,
    time_ns: u64,
    movement_index: Option<usize>,
    coordinates: Box<[Scalar]>,
}

impl TraceSample {
    /**
     * Copy the sample buffer in configured axis order.
     */
    pub(crate) fn new(
        index: usize,
        time_ns: u64,
        movement_index: Option<usize>,
        coordinates: &[Scalar],
    ) -> Self {
        Self {
            index,
            time_ns,
            movement_index,
            coordinates: coordinates.into(),
        }
    }

    /**
     * Return the zero-based sample index.
     */
    pub fn index(&self) -> usize {
        self.index
    }

    /**
     * Return the absolute virtual timestamp in integer nanoseconds.
     */
    pub fn time_ns(&self) -> u64 {
        self.time_ns
    }

    /**
     * Return the zero-based movement index, absent at initial time zero.
     * An endpoint belongs to the movement that just completed.
     */
    pub fn movement_index(&self) -> Option<usize> {
        self.movement_index
    }

    /**
     * Borrow the commanded coordinates in axis-definition order.
     */
    pub fn coordinates(&self) -> &[Scalar] {
        &self.coordinates
    }
}
