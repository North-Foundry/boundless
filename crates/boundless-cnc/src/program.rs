//! Immutable compilations installed in AUTO and MDI buffers.

use crate::Diagnostic;
use boundless_runtime::Program;
use sha2::{Digest, Sha256};
use std::sync::Arc;

/**
 * Immutable program snapshot tied to the axis names and order used for compilation.
 *
 * Install it with [`Controller::download_auto`](crate::Controller::download_auto)
 * or [`Controller::download_mdi`](crate::Controller::download_mdi).
 */
pub struct Prepared {
    pub(crate) program: Arc<Program>,
    axes: Arc<Vec<String>>,
    pub(crate) source: String,
    pub(crate) hash: String,
}

impl Prepared {
    /**
     * Compile source for the ordered axes and record its SHA-256 for publication.
     */
    pub(crate) fn compile(axes: Arc<Vec<String>>, source: String) -> Result<Self, Diagnostic> {
        let program = Arc::new(boundless_runtime::compile(&axes, &source)?);
        let hash = Sha256::digest(source.as_bytes())
            .iter()
            .map(|byte| format!("{byte:02x}"))
            .collect();
        Ok(Self {
            program,
            source,
            hash,
            axes,
        })
    }

    /**
     * Number of compact coordinates emitted by the linked program.
     */
    pub(crate) fn axis_count(&self) -> usize {
        self.axes.len()
    }

    /**
     * Check both the names and the order used to link coordinate addresses.
     */
    pub(crate) fn matches_axes(&self, axes: &[String]) -> bool {
        self.axes.as_slice() == axes
    }
}
