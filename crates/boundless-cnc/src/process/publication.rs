//! Off-cycle snapshots, authorization and publication. Never called by the worker.
use super::{Frame, ProcessStatus, ProcessValue};
use crate::Execution;
use boundless_hal::Sample;
use boundless_state::{
    AuthorizedTransaction, Bindings, Error, OutputReceipt, ReadWriteHandle, WriteHandle,
};
use crossbeam_channel::Sender;
use std::sync::{Mutex, OnceLock};

pub(super) enum Writer {
    Digital(WriteHandle<bool>),
    Integer(WriteHandle<i64>),
    Numeric(WriteHandle<f64>),
}

pub(crate) struct Publisher {
    pub(super) bindings: Bindings,
    pub(super) writers: Vec<Writer>,
    pub(super) receipt: OutputReceipt,
    pub(super) paths: Vec<String>,
    pub(super) deferred: Mutex<Option<Execution>>,
    pub(crate) wake: OnceLock<Sender<()>>,
    pub(super) code: Option<ReadWriteHandle<i64>>,
    pub(super) status: Mutex<ProcessStatus>,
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
            && self.paths.iter().any(|path| runtime.prepares_write(path))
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
        if self.code.is_some() {
            let mut deferred = self.deferred.lock().map_err(|_| Error::Poisoned)?;
            *deferred = Some(state);
            self.project(&mut deferred)?;
        }
        Ok(())
    }

    /** Retry the latest requested lifecycle after a busy slot becomes free. */
    fn project(&self, deferred: &mut Option<Execution>) -> Result<(), Error> {
        if let (Some(code), Some(state)) = (&self.code, *deferred)
            && code.read()? != state.code()
        {
            match code.write(state.code()) {
                Err(Error::OutputBusy) => return Ok(()),
                Err(Error::OutputClosed) => {
                    self.receipt.write_closed(code.writer(), state.code())?
                }
                result => result?,
            }
        }
        *deferred = None;
        Ok(())
    }

    /**
     * Transfer availability and validated measurements in one generation.
     */
    pub(crate) fn observe(&self, frame: &mut Frame) -> Result<(), Error> {
        let mut view = self.status.lock().map_err(|_| Error::Poisoned)?;
        let mut transaction = self.bindings.transaction();
        for (writer, value) in self.writers.iter().zip(&mut frame.inputs) {
            writer.stage(&mut transaction, value)?;
        }
        #[cfg(feature = "process-timing")]
        let at = transaction.commit_timed()?;
        #[cfg(not(feature = "process-timing"))]
        transaction.commit()?;
        #[cfg(feature = "process-timing")]
        crate::process_timing::record(crate::process_timing::Event::InputAvailable {
            exchange: frame.acquired_for,
            at,
        });
        for ((_, value), sample) in view.inputs.iter_mut().zip(&frame.inputs) {
            *value = *sample;
        }
        view.acquired_for = Some(frame.acquired_for);
        for ((_, value), sent) in view.acquired.iter_mut().zip(&frame.outputs) {
            *value = *sent;
        }
        if frame.transmitted_at.is_some() {
            view.transmitted_at = frame.transmitted_at;
            let ProcessStatus {
                transmitted,
                acquired,
                ..
            } = &mut *view;
            transmitted.clone_from(acquired);
        }
        drop(view);
        if !self.writers.is_empty()
            && let Some(wake) = self.wake.get()
        {
            let _ = wake.try_send(());
        }
        if self.code.is_some() {
            let mut deferred = self.deferred.lock().map_err(|_| Error::Poisoned)?;
            self.project(&mut deferred)?;
        }
        Ok(())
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
        let mut view = self.status.lock().map_err(|_| Error::Poisoned)?;
        for (_, sample) in &mut view.inputs {
            *sample = Sample::Missing;
        }
        Ok(())
    }

    /** Every destination of a fan-out participates in the same cutoff and
     * successful exchange, so one slot suffices for the source receipt. */
    pub(crate) fn transmitted(&self, path: &str, version: u64) -> Result<bool, &'static str> {
        let index = self
            .paths
            .iter()
            .position(|name| name == path)
            .ok_or("unmapped process output")?;
        if version == 0 {
            return Err("invalid process update");
        }
        // Observe closure before the final acknowledgement read. No more
        // confirmations can be published after the reader closes.
        let closed = self.receipt.closed();
        if self.receipt.transmitted(index, version) {
            return Ok(true);
        }
        if closed {
            return Err("process output closed");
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
        match view.inputs.iter().find(|(name, _)| name == path) {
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
        status.acquired_for.map(|_| status.clone())
    }
}
