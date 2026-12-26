//! Public CNC handle and coordination of worker startup and shutdown.

mod builder;
mod commands;
#[cfg(test)]
mod composite_tests;
mod startup;
pub(crate) mod traversals;

pub use builder::{ControllerBuilder, MotionConfig};
pub use commands::{ReactiveCommands, StartInputs};

use crate::{
    Diagnostic, Error, Mode, Prepared, SchedulingStatus, ShutdownError,
    actor::{Reply, Request},
    cycle::SCHEDULER_FAULT,
    publication::Publication,
};
use boundless_runtime::Runtime;
use boundless_state::Registry;
use crossbeam_channel::{Receiver, Sender, bounded, select};
use std::{
    sync::{Arc, Mutex},
    thread,
};

/**
 * Shared handle to a single CNC and its observable state.
 *
 * Clones send commands to the same actor. Commands are synchronous and can
 * block until the cyclic worker acknowledges a transition. Call
 * [`Controller::try_shutdown`] to stop the workers and close the bus.
 * The worker prepares each setpoint after the previous exchange. Commands
 * arriving after preparation are considered for the following setpoint.
 */
#[derive(Clone)]
pub struct Controller {
    registry: Registry,
    runtime: Option<Arc<Runtime>>,
    sender: Sender<(Request, Reply)>,
    actor_exit: Receiver<()>,
    shutdown: Arc<Mutex<Shutdown>>,
    publication: Publication,
    scheduling: SchedulingStatus,
    traversals: Option<crate::cycle::reactive::observation::Snapshot>,
    velocity: Option<Arc<crate::velocity_stream::Mailbox>>,
}

/**
 * Join handles or the cached result of the terminal shutdown attempt.
 */
enum Shutdown {
    Running {
        actor: thread::JoinHandle<()>,
        motion: thread::JoinHandle<Result<(), ShutdownError>>,
    },
    Finished(Result<(), ShutdownError>),
}

impl Controller {
    /**
     * Stop the controller and wait for its workers to exit.
     *
     * Logs a terminal failure. Use [`Self::try_shutdown`] to handle it directly.
     */
    pub fn shutdown(&self) {
        if let Err(error) = self.try_shutdown() {
            tracing::error!(%error, "CNC shutdown failed");
        }
    }

    /**
     * Stop the controller and wait for the bus to shut down.
     *
     * A normal shutdown closes command admission and brakes active motion.
     * After joining the workers, the controller publishes the terminal state
     * with commands disabled. Publication failures are logged. Concurrent
     * and subsequent callers receive the same shutdown result.
     *
     * # Errors
     *
     * - [`ShutdownError::Worker`] if a worker panics.
     * - [`ShutdownError::Motion`] if motion or the drive bus faults.
     * - [`ShutdownError::Scheduling`] if the cyclic worker fails to wait for its
     *   next deadline. In this case the worker disables the bus and reports
     *   `SCHEDULER_FAULT`.
     */
    pub fn try_shutdown(&self) -> Result<(), ShutdownError> {
        let mut guard = self
            .shutdown
            .lock()
            .unwrap_or_else(|error| error.into_inner());
        match std::mem::replace(&mut *guard, Shutdown::Finished(Ok(()))) {
            Shutdown::Running { actor, motion } => {
                // A disconnected request channel means the actor has already exited.
                let _ = self.sender.send((Request::Shutdown, bounded(1).0));
                let actor_result = actor.join().map_err(|_| ShutdownError::Worker("cnc"));
                let motion_result = motion
                    .join()
                    .unwrap_or(Err(ShutdownError::Worker("motion")));
                let fault = match motion_result {
                    Err(ShutdownError::Motion(code)) => Some(code),
                    Err(ShutdownError::Scheduling(_)) => Some(SCHEDULER_FAULT),
                    _ => None,
                };
                if let Err(error) = self.publication.finish(fault) {
                    tracing::error!(%error, "CNC shutdown publication failed");
                }
                let result = actor_result.and(motion_result);
                *guard = Shutdown::Finished(result);
                result
            }
            Shutdown::Finished(result) => {
                *guard = Shutdown::Finished(result);
                result
            }
        }
    }

    /**
     * Copy the latest started traversal in a mixed program, the configured
     * sequence in standalone traversal mode, or return `None` for other
     * modes. Reports follow lifecycle changes and the normal reporting cadence.
     * Intermediate phases can be skipped. This read allocates on the caller
     * and shares no lock with the cyclic worker. The last status remains
     * available after a fault. Consult the registry for the machine lifecycle.
     */
    pub fn traversal_status(&self) -> Option<boundless_sdk::TraversalSequenceStatus> {
        self.traversals.as_ref().and_then(|status| {
            status
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .traversal
                .clone()
        })
    }

    /**
     * Copy the latest reported operation and lifecycle together. Only mixed
     * programs have an operation status. Reports may skip brief transitions.
     */
    pub fn operation_status(&self) -> Option<crate::OperationStatus> {
        self.traversals
            .as_ref()?
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .operation
    }

    /**
     * Copy the latest reported process batch off the cyclic worker. A missing
     * mapping or a pending first report returns None. Read requested values
     * from the registry and device feedback from the input associations.
     */
    pub fn process_status(&self) -> Option<crate::ProcessStatus> {
        self.publication.process.as_ref()?.status()
    }

    /**
     * Access observable machine state and register extension subtrees.
     */
    pub fn registry(&self) -> Registry {
        self.registry.clone()
    }

    /**
     * Return the policy installed on the cyclic worker at startup.
     */
    pub fn scheduling(&self) -> SchedulingStatus {
        self.scheduling
    }

    /**
     * Compile source using the configured runtime and its planned axes.
     *
     * The returned snapshot can be installed into a program buffer separately.
     *
     * # Errors
     *
     * Returns a source or configuration diagnostic if compilation fails.
     */
    pub fn compile(&self, source: String) -> Result<Prepared, Diagnostic> {
        let Some(runtime) = &self.runtime else {
            return Err(Diagnostic {
                code: "cnc.program_execution_unavailable",
                line: 0,
                column: 0,
            });
        };
        Prepared::compile(Arc::clone(runtime), source)
    }

    /**
     * Install an AUTO snapshot and publish its machine-relative path.
     *
     * # Errors
     *
     * Returns [`Error::Configuration`] for a snapshot compiled by a different
     * controller runtime, or [`Error::Inhibited`] when downloads are unavailable.
     * Command submission and state publication can also fail.
     */
    pub fn download_auto(&self, path: String, program: Prepared) -> Result<(), Error> {
        let runtime = self.runtime.as_ref().ok_or(Error::Inhibited)?;
        if !program.matches_runtime(runtime) {
            return Err(Error::Configuration);
        }
        self.request(Request::Auto(path, program))
    }

    /**
     * Install an MDI snapshot while retaining the AUTO buffer.
     *
     * The runtime compatibility, admission, and error rules match
     * [`Self::download_auto`].
     */
    pub fn download_mdi(&self, program: Prepared) -> Result<(), Error> {
        let runtime = self.runtime.as_ref().ok_or(Error::Inhibited)?;
        if !program.matches_runtime(runtime) {
            return Err(Error::Configuration);
        }
        self.request(Request::Mdi(program))
    }

    /**
     * Change the operating mode and select its corresponding program buffer.
     *
     * # Errors
     *
     * Returns [`Error::Inhibited`] while the machine is active or faulted, or
     * while a transition is pending. Command submission and state publication
     * can also fail.
     */
    pub fn mode(&self, mode: Mode) -> Result<(), Error> {
        self.request(Request::Mode(mode))
    }

    /**
     * Start, restart or retarget reactive motion in signed mm/s.
     *
     * This compatibility command can start standalone reactive motion.
     * Use [`Self::reactive`] for updates that must never start a run.
     *
     * A composite accepts updates only while running.
     * Finite targets saturate at the configured velocity limit. Zero keeps
     * standalone reactive execution running and allows a finished composite
     * path to settle and complete. Success acknowledges the first exchange after
     * acceptance, before the reference necessarily reaches the target.
     *
     * # Errors
     *
     * Returns [`Error::Inhibited`] outside reactive execution or during
     * holds and transitions. Non-finite targets cause controlled braking
     * and [`Error::Fault`]. Submission or worker failure can also prevent
     * acknowledgement.
     */
    pub fn set_velocity(&self, target: f64) -> Result<(), Error> {
        self.request(Request::Velocity(target))
    }

    /**
     * Compatibility form of [`Self::start_with`] for composite motion only.
     * Activate an idle composite with the selected program and a signed
     * target in mm/s in one worker action. The reactive axis can move while
     * the clock buffers its first samples. Program completion holds its
     * endpoint while a nonzero reactive target continues. A zero target at
     * generated rest allows completion once both groups settle.
     *
     * # Errors
     *
     * Returns [`Error::Configuration`] for a nonfinite initial target or
     * [`Error::Inhibited`] unless an idle composite is ready. Producer and
     * acknowledgement failures are reported as for [`Self::play`].
     */
    pub fn play_with_velocity(&self, target: f64) -> Result<(), Error> {
        self.request(Request::Play(Some(target)))
    }

    /**
     * Start the selected program or resume a held path or reactive target.
     * Use [`Self::start`] and [`Self::resume`] to require a specific transition.
     * A new composite run starts with zero software velocity. Resume restores
     * a synchronous target. A process-controlled axis reads the current exchange.
     * Traversal sequences also accept play from idle and resume from a
     * settled hold. Stop or completion consumes a traversal sequence.
     *
     * Success means the cyclic worker acknowledged running or the program
     * already completed. Feedback and command availability are published
     * before the call returns successfully.
     *
     * # Errors
     *
     * Returns [`Error::Empty`] when AUTO or MDI has no loaded program,
     * [`Error::Inhibited`] when play is unavailable, or [`Error::Fault`] if
     * execution faults while the command is pending. Worker and submission
     * failures can also prevent acknowledgement.
     */
    pub fn play(&self) -> Result<(), Error> {
        self.request(Request::Play(None))
    }

    /**
     * Request a feed hold and wait for confirmed stationary feedback.
     *
     * A successful pause preserves the active path and target for [`Self::resume`].
     *
     * # Errors
     *
     * Returns [`Error::Inhibited`] if pause is unavailable or interrupted,
     * [`Error::Fault`] if execution faults while the command is pending, or
     * [`Error::Unavailable`] if the request cannot be sent or acknowledged.
     */
    pub fn pause(&self) -> Result<(), Error> {
        self.request(Request::Pause)
    }

    /**
     * Stop the active path and wait for confirmed stationary feedback.
     *
     * The producer is retired before a successful reply.
     *
     * # Errors
     *
     * Returns [`Error::Inhibited`] if stop is unavailable or interrupted,
     * [`Error::Fault`] if execution faults while the command is pending, or
     * [`Error::Unavailable`] if the request cannot be sent or acknowledged.
     */
    pub fn stop(&self) -> Result<(), Error> {
        self.request(Request::Stop)
    }

    /**
     * Bound admission and wait for an actual controller result.
     */
    fn request(&self, request: Request) -> Result<(), Error> {
        // Only a software-controlled reactive axis has a mailbox. Reject
        // conflicting initial inputs before any program can be activated.
        if self.velocity.is_none()
            && matches!(
                request,
                Request::Start(Some(_))
                    | Request::Play(Some(_))
                    | Request::Velocity(_)
                    | Request::UpdateVelocity(_)
            )
        {
            return Err(Error::Inhibited);
        }
        let (reply, receiver) = bounded(1);
        self.sender
            .try_send((request, reply))
            .map_err(|_| Error::Unavailable)?;
        wait_for_reply(receiver, &self.actor_exit)
    }
}

/**
 * A request queued just before actor exit retains its reply sender while
 * controller handles still own the bounded queue. Wake all such callers on
 * exit, preserving any acknowledgement the actor sent before it returned.
 */
fn wait_for_reply(
    receiver: Receiver<Result<(), Error>>,
    actor_exit: &Receiver<()>,
) -> Result<(), Error> {
    select! {
        recv(receiver) -> result => result.map_err(|_| Error::Unavailable)?,
        recv(actor_exit) -> _ => receiver.try_recv().map_err(|_| Error::Unavailable)?,
    }
}
