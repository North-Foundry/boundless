//! Serialize command admission and reconcile it with cyclic acknowledgements.

use crate::{
    AxisOwnership, Error, Execution, Limits, Mode, Prepared,
    cycle::{Action, Report, Sample},
    producer::{Producer, Stream},
    publication::Publication,
};
use crossbeam_channel::{Receiver, Sender, select};

/**
 * Commands serialized by the actor.
 */
pub(crate) enum Request {
    Auto(String, Prepared),
    Mdi(Prepared),
    Mode(Mode),
    Play,
    Pause,
    Stop,
    Shutdown,
}
/**
 * Single response channel for a submitted controller command.
 */
pub(crate) type Reply = Sender<Result<(), Error>>;

/**
 * Own the command state and wait for cyclic acknowledgements through reports.
 */
pub(crate) struct Actor {
    pub mode: Mode,
    pub execution: Execution,
    pub auto: Option<(String, Prepared)>,
    pub mdi: Option<Prepared>,
    pub fault: Option<&'static str>,
    pub sample: Sample,
    actions: Sender<Action<Stream>>,
    limits: Limits,
    ownership: AxisOwnership,
    sequence: u64,
    pending: Option<(Execution, Reply)>,
    producer: Option<Producer>,
}

impl Actor {
    /**
     * Start in Manual mode with empty buffers and the initial drive feedback.
     */
    pub(crate) fn new(
        actions: Sender<Action<Stream>>,
        limits: Limits,
        ownership: AxisOwnership,
        sample: Sample,
    ) -> Self {
        Self {
            mode: Mode::Manual,
            execution: Execution::Empty,
            auto: None,
            mdi: None,
            fault: None,
            sample,
            actions,
            limits,
            ownership,
            sequence: 0,
            pending: None,
            producer: None,
        }
    }

    /**
     * Resolve the selected buffer without changing the other one.
     */
    fn selected(&self) -> Option<&Prepared> {
        match self.mode {
            Mode::Manual => None,
            Mode::Auto => self.auto.as_ref().map(|(_, program)| program),
            Mode::Mdi => self.mdi.as_ref(),
        }
    }

    /**
     * Report availability in publication order: Play, Pause, Stop, Download,
     * then the three mode selections. Admission uses the same flags.
     */
    pub fn availability(&self) -> [bool; 7] {
        let idle = !self.execution.active() && self.fault.is_none() && self.pending.is_none();
        let running = self.execution == Execution::Running && self.pending.is_none();
        let held = self.execution == Execution::Paused && self.pending.is_none();
        [
            held || idle && self.selected().is_some(),
            running,
            running || held || self.execution == Execution::Pausing,
            idle,
            idle,
            idle,
            idle,
        ]
    }

    /**
     * Apply commands and publish cyclic reports on a single worker. Defer
     * motion replies until a report confirms the requested transition.
     */
    pub(crate) fn serve(
        mut self,
        requests: Receiver<(Request, Reply)>,
        reports: Receiver<Report>,
        publication: Publication,
    ) {
        loop {
            select! {
                recv(requests) -> request => {
                    let Ok((request, reply)) = request else {
                        return;
                    };
                    if matches!(request, Request::Shutdown) {
                        return;
                    }
                    match self.accept(request) {
                        Ok(Some(target)) => {
                            if let Some((_, superseded)) = self.pending.replace((target, reply)) {
                                let _ = superseded.send(Err(Error::Inhibited));
                            }
                            if publication.publish(&self, false).is_err() {
                                return;
                            }
                        }
                        Ok(None) => {
                            let _ = reply.send(publication.publish(&self, true).map_err(Error::from));
                        }
                        Err(error) => {
                            let _ = reply.send(Err(error));
                        }
                    }
                }
                recv(reports) -> report => {
                    let Ok(report) = report else {
                        return;
                    };
                    if self.receive(report, &publication).is_err() {
                        return;
                    }
                }
            }
        }
    }

    /**
     * Ignore samples predating a command, except terminal faults. Commit
     * the matching feedback and availability before releasing its caller.
     */
    fn receive(&mut self, report: Report, publication: &Publication) -> Result<(), Error> {
        if report.sample.sequence < self.sequence && report.fault.is_none() {
            return Ok(());
        }
        self.sample = report.sample;
        self.fault = report.fault;
        if self.execution.active() || self.pending.is_some() || self.fault.is_some() {
            if self.execution != report.state {
                tracing::info!(mode=?self.mode,execution=?report.state,fault=?self.fault,"execution transition");
            }
            self.execution = report.state;
        }
        if !self.execution.active() {
            self.producer = None;
        } else if self.execution == Execution::Paused
            && self.pending.is_some()
            && let Some(control) = &self.producer
        {
            control.hold(true);
        }
        let finished = self
            .pending
            .as_ref()
            .is_some_and(|(target, _)| *target == self.execution || !self.execution.active());
        let reply = if finished { self.pending.take() } else { None };
        publication.publish(self, false)?;
        if let Some((target, reply)) = reply {
            let result = if self.fault.is_some() {
                Err(Error::Fault)
            } else if target == self.execution
                || target == Execution::Running && self.execution == Execution::Completed
            {
                Ok(())
            } else {
                Err(Error::Inhibited)
            };
            let _ = reply.send(result);
        }
        Ok(())
    }

    /**
     * Admit a command using the current state. Stop can supersede a pause
     * before the cyclic worker confirms that the drives have settled.
     */
    fn accept(&mut self, request: Request) -> Result<Option<Execution>, Error> {
        let [play, pause, stop, download, mode, ..] = self.availability();
        let (action, target) = match request {
            Request::Mode(value) if mode => {
                self.mode = value;
                return Ok(self.ready());
            }
            Request::Auto(path, program) if download => {
                tracing::info!(buffer = "auto", "program loaded");
                self.auto = Some((path, program));
                return Ok(self.ready());
            }
            Request::Mdi(program) if download => {
                tracing::info!(buffer = "mdi", "program loaded");
                self.mdi = Some(program);
                return Ok(self.ready());
            }
            Request::Play if play && self.execution == Execution::Paused => {
                if let Some(control) = &self.producer {
                    control.hold(false);
                }
                (Action::Resume, Execution::Running)
            }
            Request::Play if play => (self.start()?, Execution::Running),
            Request::Play if self.mode != Mode::Manual && self.selected().is_none() => {
                return Err(Error::Empty);
            }
            Request::Pause if pause => {
                self.execution = Execution::Pausing;
                (Action::Pause, Execution::Paused)
            }
            Request::Stop if stop => {
                self.execution = Execution::Stopping;
                (Action::Stop, Execution::Stopped)
            }
            _ => return Err(Error::Inhibited),
        };
        self.actions
            .try_send(action)
            .map_err(|_| Error::Unavailable)?;
        self.sequence += 1;
        Ok(Some(target))
    }

    /**
     * Recompute idle selection after a mode or buffer change.
     */
    fn ready(&mut self) -> Option<Execution> {
        self.execution = if self.selected().is_some() {
            Execution::Ready
        } else {
            Execution::Empty
        };
        None
    }

    /**
     * Run a bounded producer. A full ring blocks only this worker, and
     * dropping the receiver cancels any blocked operation.
     */
    fn start(&mut self) -> Result<Action<Stream>, Error> {
        let program = self.selected().ok_or(Error::Empty)?;
        let initial = self
            .ownership
            .indices()
            .map(|axis| self.sample.feedback[axis].position)
            .collect();
        let (producer, stream) = Producer::start(program, initial, self.limits, self.ownership)?;
        self.producer = Some(producer);
        Ok(Action::Start(stream))
    }
}
