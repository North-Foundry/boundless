//! Actor-side snapshots, authorization and publication. Never called by the worker.
use super::{Frame, ProcessStatus, ProcessValue};
use crate::Execution;
use boundless_hal::Sample;
use boundless_state::{
    AuthorizedTransaction, Bindings, Error, ReadHandle, ReadWriteHandle, WriteHandle,
};
use crossbeam_channel::Sender;
use std::sync::Mutex;

pub(super) enum Writer {
    Digital(WriteHandle<bool>),
    Integer(WriteHandle<i64>),
    Numeric(WriteHandle<f64>),
}

pub(super) enum Reader {
    Digital(ReadHandle<bool>),
    Integer(ReadHandle<i64>),
    Numeric(ReadHandle<f64>),
}

pub(super) struct Observation {
    pub(super) status: ProcessStatus,
    // Both version arrays follow the fixed output slot order, including fanout.
    pub(super) acquired: Vec<u64>,
    pub(super) transmitted: Vec<u64>,
}

pub(crate) struct Publisher {
    pub(super) bindings: Bindings,
    pub(super) writers: Vec<Writer>,
    pub(super) readers: Vec<Reader>,
    pub(super) code: Option<ReadWriteHandle<i64>>,
    pub(super) recycle: Sender<Box<Frame>>,
    pub(super) status: Mutex<Observation>,
}

impl Writer {
    /**
     * A rejected measurement makes this leaf unavailable without preventing
     * unrelated valid inputs in the same transaction from being published.
     */
    fn stage(
        &self,
        tx: &mut AuthorizedTransaction,
        sample: &mut Sample<ProcessValue>,
    ) -> Result<(), Error> {
        macro_rules! stage {
            ($writer:ident, $kind:ident) => {{
                if let Sample::Value(ProcessValue::$kind(value)) = *sample {
                    if $writer.validate(&value).is_ok() {
                        return tx.set($writer, value);
                    }
                    *sample = Sample::Invalid;
                }
                tx.clear($writer)
            }};
        }
        match self {
            Self::Digital(h) => stage!(h, Digital),
            Self::Integer(h) => stage!(h, Integer),
            Self::Numeric(h) => stage!(h, Numeric),
        }
    }
}

impl Publisher {
    /** A configuration leaf may feed HAL only if no planning handler can write it. */
    pub(crate) fn validate_planning(
        &self,
        runtime: &boundless_runtime::Runtime,
    ) -> Result<(), crate::Error> {
        if self.bindings.belongs_to(&runtime.registry())
            && self
                .status
                .lock()
                .map_err(|_| crate::Error::Configuration)?
                .status
                .acquired
                .iter()
                .any(|(path, _)| runtime.prepares_write(path))
        {
            return Err(crate::Error::Configuration);
        }
        Ok(())
    }

    /**
     * Project the same state published to the HMI. A fault after link loss
     * can update the registry but cannot generate a successful transmission.
     */
    pub(crate) fn lifecycle(&self, state: Execution) -> Result<(), Error> {
        if let Some(code) = &self.code
            && code.read()? != state.code()
        {
            code.write(state.code())?;
        }
        Ok(())
    }

    /**
     * Capture every requested output from one generation, then release the
     * entire batch in one step. The worker may already have shut down.
     */
    pub(super) fn refresh(&self, mut frame: Box<Frame>) -> Result<(), Error> {
        frame.outputs.clear();
        frame.versions.clear();
        if !self.readers.is_empty() {
            let view = self.bindings.snapshot()?;
            for reader in &self.readers {
                macro_rules! capture {
                    ($handle:ident, $kind:ident) => {{
                        let (value, version) = view.read_versioned($handle)?;
                        frame.outputs.push(ProcessValue::$kind(value));
                        frame.versions.push(version);
                    }};
                }
                match reader {
                    Reader::Digital(handle) => capture!(handle, Digital),
                    Reader::Integer(handle) => capture!(handle, Integer),
                    Reader::Numeric(handle) => capture!(handle, Numeric),
                }
            }
        }
        let _ = self.recycle.try_send(frame);
        Ok(())
    }

    /**
     * Transfer availability and validated measurements in one generation.
     */
    pub(crate) fn observe(&self, mut frame: Box<Frame>) -> Result<(), Error> {
        let mut transaction = self.bindings.transaction();
        for (writer, value) in self.writers.iter().zip(&mut frame.inputs) {
            writer.stage(&mut transaction, value)?;
        }
        transaction.commit()?;
        {
            let mut observation = self.status.lock().map_err(|_| Error::Poisoned)?;
            let Observation {
                status: view,
                acquired,
                transmitted,
            } = &mut *observation;
            for ((_, value), sample) in view.inputs.iter_mut().zip(&frame.inputs) {
                *value = *sample;
            }
            acquired.copy_from_slice(&frame.versions);
            view.acquired_for = Some(frame.acquired_for);
            for ((_, value), sent) in view.acquired.iter_mut().zip(&frame.outputs) {
                *value = *sent;
            }
            if frame.transmitted_at.is_some() {
                view.transmitted_at = frame.transmitted_at;
                view.transmitted.clone_from(&view.acquired);
                transmitted.copy_from_slice(&frame.versions);
            }
        }
        self.refresh(frame)
    }

    /**
     * End availability after a terminal fault or shutdown. Keep the last
     * successfully transmitted outputs as historical observations only.
     */
    pub(crate) fn invalidate(&self) -> Result<(), Error> {
        let mut transaction = self.bindings.transaction();
        for writer in &self.writers {
            writer.stage(&mut transaction, &mut Sample::Missing)?;
        }
        transaction.commit()?;
        let mut observation = self.status.lock().map_err(|_| Error::Poisoned)?;
        let view = &mut observation.status;
        for (_, sample) in &mut view.inputs {
            *sample = Sample::Missing;
        }
        Ok(())
    }

    /**
     * Match only a successful HAL report for this exact write. A newer
     * acquisition proves a skipped request can no longer be sent.
     */
    pub(crate) fn transmitted(&self, path: &str, version: u64) -> Result<bool, &'static str> {
        let view = self
            .status
            .lock()
            .map_err(|_| "process status unavailable")?;
        let index = view
            .status
            .acquired
            .iter()
            .position(|(name, _)| name == path)
            .ok_or("unmapped process output")?;
        if version == 0 {
            return Err("invalid process update");
        }
        if view.transmitted[index] == version {
            return Ok(true);
        }
        if view.acquired[index] > version {
            return Err("process output superseded");
        }
        Ok(false)
    }

    /**
     * Enforce reported quality only for mapped feedback dependencies.
     */
    pub(crate) fn check_input(&self, path: &str) -> Result<(), &'static str> {
        let view = self
            .status
            .lock()
            .map_err(|_| "process status unavailable")?;
        match view.status.inputs.iter().find(|(name, _)| name == path) {
            Some((_, Sample::Missing)) => Err("missing process input"),
            Some((_, Sample::Stale)) => Err("stale process input"),
            Some((_, Sample::Invalid)) => Err("invalid process input"),
            _ => Ok(()),
        }
    }

    /**
     * No acquired values exist until at least one batch has been reported.
     */
    pub(crate) fn status(&self) -> Option<ProcessStatus> {
        let status = self.status.lock().ok()?;
        status.status.acquired_for.map(|_| status.status.clone())
    }
}
