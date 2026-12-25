//! Immutable compilations installed in AUTO and MDI buffers.

use crate::Diagnostic;
use boundless_runtime::{Program, Runtime};
use sha2::{Digest, Sha256};
use std::sync::Arc;

/**
 * Immutable program snapshot tied to the controller runtime that compiled it.
 *
 * Install it with [`Controller::download_auto`](crate::Controller::download_auto)
 * or [`Controller::download_mdi`](crate::Controller::download_mdi).
 */
pub struct Prepared {
    pub(crate) program: Arc<Program>,
    runtime: Arc<Runtime>,
    pub(crate) source: String,
    pub(crate) hash: String,
}

impl Prepared {
    /**
     * Compile source against the runtime and record its SHA-256 for publication.
     */
    pub(crate) fn compile(runtime: Arc<Runtime>, source: String) -> Result<Self, Diagnostic> {
        let program = Arc::new(runtime.compile(&source)?);
        let hash = Sha256::digest(source.as_bytes())
            .iter()
            .map(|byte| format!("{byte:02x}"))
            .collect();
        Ok(Self {
            program,
            source,
            hash,
            runtime,
        })
    }

    /**
     * Number of compact coordinates emitted by the linked program.
     */
    pub(crate) fn axis_count(&self) -> usize {
        self.runtime.axis_names().len()
    }

    /**
     * Admit only snapshots compiled by this exact controller runtime.
     */
    pub(crate) fn matches_runtime(&self, runtime: &Arc<Runtime>) -> bool {
        Arc::ptr_eq(&self.runtime, runtime)
    }
}
