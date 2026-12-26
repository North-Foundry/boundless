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
    Start(Option<f64>),
    Resume,
    UpdateVelocity(f64),
    // Compatibility operations whose meaning depends on actor state.
    Velocity(f64),
    Play(Option<f64>),
    Pause,
    Stop,
    #[cfg(test)]
    StallPlanner,
    Shutdown,
}
/**
 * Single response channel for a submitted controller command.
 */
pub(crate) type Reply = Sender<Result<(), Error>>;

/** Inputs prepared on the actor before transfer to a typed worker. */
enum Input {
    Program(Stream, Option<f64>),
    Velocity(f64),
    Traversal,
}

/** A short path may finish before the actor receives the running report. */
struct Pending {
    target: Execution,
    reply: Reply,
    accepts_completion: bool,
}

type PairInput = (Option<Stream>, Option<f64>);

/** The selected worker owns the only receiver of its typed actions. */
pub(crate) enum Actions {
    Planned {
        tx: Sender<Action<Stream>>,
        retired: Receiver<Stream>,
    },
    Reactive(Sender<Action<f64>>),
    Traversals {
        tx: Sender<Action<()>>,
        reader: crate::cycle::reactive::observation::Reader,
    },
    Composite {
        tx: Sender<Action<PairInput>>,
        planned: AxisOwnership,
        retired: Receiver<Stream>,
    },
}

impl Actions {
    /** Convert the payload once on the actor. Controls need no payload. */
    fn send(&self, action: Action<Input>) -> Result<(), Error> {
        fn dispatch<T>(
            tx: &Sender<Action<T>>,
            action: Action<Input>,
            convert: impl FnOnce(Input) -> Result<T, Error>,
        ) -> Result<(), Error> {
            let action = match action {
                Action::Start(input) => Action::Start(convert(input)?),
                Action::Pause => Action::Pause,
                Action::Resume => Action::Resume,
                Action::Stop => Action::Stop,
            };
            tx.try_send(action).map_err(|_| Error::Unavailable)
        }
        match self {
            Self::Planned { tx, .. } => dispatch(tx, action, |input| match input {
                Input::Program(stream, None) => Ok(stream),
                _ => Err(Error::Inhibited),
            }),
            Self::Reactive(tx) => dispatch(tx, action, |input| match input {
                Input::Velocity(value) => Ok(value),
                _ => Err(Error::Inhibited),
            }),
            Self::Traversals { tx, .. } => dispatch(tx, action, |input| match input {
                Input::Traversal => Ok(()),
                _ => Err(Error::Inhibited),
            }),
            Self::Composite { tx, .. } => dispatch(tx, action, |input| {
                Ok(match input {
                    Input::Program(stream, target) => (Some(stream), Some(target.unwrap_or(0.))),
                    Input::Velocity(value) => (None, Some(value)),
                    Input::Traversal => return Err(Error::Inhibited),
                })
            }),
        }
    }
}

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
    actions: Actions,
    limits: Limits,
    ownership: AxisOwnership,
    sequence: u64,
    pending: Option<Pending>,
    producer: Option<Producer>,
}

impl Actor {
    /**
     * Start in Manual mode with empty buffers and the initial drive feedback.
     */
    pub(crate) fn new(
        actions: Actions,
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
        let traversals = matches!(self.actions, Actions::Traversals { .. });
        let can_load = !matches!(
            self.actions,
            Actions::Reactive(_) | Actions::Traversals { .. }
        );
        let idle =
            can_load && !self.execution.active() && self.fault.is_none() && self.pending.is_none();
        let running = self.execution == Execution::Running && self.pending.is_none();
        let held = self.execution == Execution::Paused && self.pending.is_none();
        [
            held || idle && self.selected().is_some()
                || traversals
                    && self.execution == Execution::Empty
                    && self.fault.is_none()
                    && self.pending.is_none(),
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
        self.run(requests, reports, publication);
        // Disconnect actions, reports and the return slot before joining.
        // The worker can now brake and release any retained or queued stream.
        let producer = self.producer.take();
        drop(self);
        if let Some(producer) = producer {
            let _ = producer.cancel_and_join();
        }
    }

    fn run(
        &mut self,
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
                    let accepts_completion = matches!(
                        request,
                        Request::Play(_) | Request::Start(_) | Request::Resume
                            | Request::Velocity(0.) | Request::UpdateVelocity(0.)
                    );
                    match self.accept(request) {
                        Ok(Some(target)) => {
                            if let Some(superseded) = self.pending.replace(Pending { target, reply, accepts_completion }) {
                                let _ = superseded.reply.send(Err(Error::Inhibited));
                            }
                            if publication.publish(self, false).is_err() {
                                return;
                            }
                        }
                        Ok(None) => {
                            let _ = reply.send(publication.publish(self, true).map_err(Error::from));
                        }
                        Err(error) => {
                            let _ = reply.send(Err(error));
                        }
                    }
                }
                recv(reports) -> report => {
                    let Ok(mut report) = report else {
                        return;
                    };
                    let frame = report.process.take();
                    let fault = report.fault.is_some();
                    if self.receive(report, &publication).is_err() {
                        return;
                    }
                    if let Some(process) = &publication.process {
                        if let Some(mut frame) = frame && process.observe(&mut frame).is_err() {
                            return;
                        }
                        if fault && process.invalidate().is_err() {
                            return;
                        }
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
        if let Actions::Traversals { reader, .. } = &self.actions
            && let Some(changes) = report.traversals
        {
            reader.publish(changes, report.fault);
        }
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
            if let Some(producer) = self.producer.take() {
                if let Actions::Composite { retired, .. } | Actions::Planned { retired, .. } =
                    &self.actions
                {
                    // A fault can overtake a successful retirement report.
                    // Always drain the slot before joining a blocked sender.
                    if retired.try_recv().is_err() && self.fault.is_none() {
                        return Err(Error::Unavailable);
                    }
                }
                producer.cancel_and_join()?;
            }
        } else if self.execution == Execution::Paused
            && self.pending.is_some()
            && let Some(control) = &self.producer
        {
            control.hold(true);
        }
        let finished = self
            .pending
            .as_ref()
            .is_some_and(|pending| pending.target == self.execution || !self.execution.active());
        let reply = if finished { self.pending.take() } else { None };
        publication.publish(self, false)?;
        if let Some(Pending {
            target,
            reply,
            accepts_completion,
        }) = reply
        {
            let result = if self.fault.is_some() {
                Err(Error::Fault)
            } else if target == self.execution
                || accepts_completion && self.execution == Execution::Completed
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
        let reactive_idle = matches!(self.actions, Actions::Reactive(_))
            && matches!(self.execution, Execution::Empty | Execution::Stopped)
            && self.pending.is_none()
            && self.fault.is_none();
        let (action, target) = match request {
            #[cfg(test)]
            Request::StallPlanner => {
                self.producer.as_ref().ok_or(Error::Inhibited)?.hold(true);
                return Ok(None);
            }
            // The legacy setter also starts standalone motion and forwards
            // nonfinite input to the existing braking fault policy.
            Request::Velocity(value) if reactive_idle => {
                (Action::Start(Input::Velocity(value)), Execution::Running)
            }
            Request::UpdateVelocity(value) | Request::Velocity(value)
                if self.execution == Execution::Running
                    && !matches!(self.actions, Actions::Traversals { .. })
                    && self.pending.is_none()
                    && self.fault.is_none() =>
            {
                (Action::Start(Input::Velocity(value)), Execution::Running)
            }
            Request::Start(target) if reactive_idle => {
                let value = target.unwrap_or(0.);
                if !value.is_finite() {
                    return Err(Error::Configuration);
                }
                (Action::Start(Input::Velocity(value)), Execution::Running)
            }
            Request::Start(None) | Request::Play(None)
                if matches!(self.actions, Actions::Traversals { .. })
                    && self.execution == Execution::Empty
                    && play =>
            {
                (Action::Start(Input::Traversal), Execution::Running)
            }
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
            Request::Resume | Request::Play(None)
                if play && self.execution == Execution::Paused =>
            {
                if let Some(control) = &self.producer {
                    control.hold(false);
                }
                (Action::Resume, Execution::Running)
            }
            Request::Start(target) | Request::Play(target)
                if play && self.execution != Execution::Paused =>
            {
                if let Some(value) = target {
                    if !matches!(self.actions, Actions::Composite { .. }) {
                        return Err(Error::Inhibited);
                    }
                    if !value.is_finite() {
                        return Err(Error::Configuration);
                    }
                }
                (self.start(target)?, Execution::Running)
            }
            Request::Start(None) | Request::Play(None)
                if self.mode != Mode::Manual && self.selected().is_none() =>
            {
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
        let starting = matches!(action, Action::Start(Input::Program(..)));
        if let Err(error) = self.actions.send(action) {
            if starting && let Some(producer) = self.producer.take() {
                producer.cancel_and_join()?;
            }
            return Err(error);
        }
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
    fn start(&mut self, target: Option<f64>) -> Result<Action<Input>, Error> {
        let program = self.selected().ok_or(Error::Empty)?;
        let initial = self
            .ownership
            .indices()
            .map(|axis| match self.actions {
                // Both children start at the last confirmed reference. Do
                // not accumulate measurement noise across relative moves.
                Actions::Composite { .. } => self.sample.command[axis].position,
                _ => self.sample.feedback[axis].position,
            })
            .collect();
        let (producer, stream) = Producer::start(program, initial, self.limits, self.ownership)?;
        self.producer = Some(producer);
        Ok(Action::Start(Input::Program(stream, target)))
    }
}
