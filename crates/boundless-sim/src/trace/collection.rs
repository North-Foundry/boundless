use super::{TraceMetadata, TraceSample};

/// An immutable sequence of samples and its versioned interpretation metadata.
#[derive(Clone, Debug, PartialEq)]
pub struct Trace {
    metadata: TraceMetadata,
    samples: Vec<TraceSample>,
}

impl Trace {
    /**
     * Assemble the trace from a completed simulation.
     */
    pub(crate) fn new(metadata: TraceMetadata, samples: Vec<TraceSample>) -> Self {
        Self { metadata, samples }
    }

    /**
     * Borrow the ordered axis definitions and trace-level facts.
     */
    pub fn metadata(&self) -> &TraceMetadata {
        &self.metadata
    }

    /**
     * Borrow all samples in strictly increasing timestamp order.
     */
    pub fn samples(&self) -> &[TraceSample] {
        &self.samples
    }
}
