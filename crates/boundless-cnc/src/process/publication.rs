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

pub(crate) struct Publisher {
    pub(super) bindings: Bindings,
    pub(super) writers: Vec<Writer>,
    pub(super) readers: Vec<Reader>,
    pub(super) code: Option<ReadWriteHandle<i64>>,
    pub(super) recycle: Sender<Box<Frame>>,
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
        if !self.readers.is_empty() {
            let view = self.bindings.snapshot()?;
            for reader in &self.readers {
                frame.outputs.push(match reader {
                    Reader::Digital(h) => ProcessValue::Digital(view.read(h)?),
                    Reader::Integer(h) => ProcessValue::Integer(view.read(h)?),
                    Reader::Numeric(h) => ProcessValue::Numeric(view.read(h)?),
                });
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
            let mut view = self.status.lock().map_err(|_| Error::Poisoned)?;
            for ((_, value), sample) in view.inputs.iter_mut().zip(&frame.inputs) {
                *value = *sample;
            }
            view.acquired_for = Some(frame.acquired_for);
            for ((_, value), sent) in view.acquired.iter_mut().zip(&frame.outputs) {
                *value = *sent;
            }
            if frame.transmitted_at.is_some() {
                view.transmitted_at = frame.transmitted_at;
                view.transmitted = view.acquired.clone();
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
        let mut view = self.status.lock().map_err(|_| Error::Poisoned)?;
        for (_, sample) in &mut view.inputs {
            *sample = Sample::Missing;
        }
        Ok(())
    }

    /**
     * No acquired values exist until at least one batch has been reported.
     */
    pub(crate) fn status(&self) -> Option<ProcessStatus> {
        let status = self.status.lock().ok()?;
        status.acquired_for.map(|_| status.clone())
    }
}
