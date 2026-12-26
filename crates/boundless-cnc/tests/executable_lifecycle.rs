//! Public execution capabilities, lifecycle and acknowledgement isolation.

use boundless_sdk::{
    MotionOperation,
    executable::*,
    state::{Component, Registry, StateDefinition, StateLifetime, StateSchema},
};
use std::{
    future::Future,
    pin::Pin,
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering},
    },
    task::{Context, Poll, Waker},
    time::Duration,
};

#[derive(Default)]
struct Host {
    lifecycle: AtomicU8,
    millis: AtomicU64,
    input: AtomicU8,
    transmitted: AtomicBool,
    motion_started: AtomicBool,
}

impl ExecutionHost for Host {
    fn lifecycle(&self) -> InstructionLifecycle {
        match self.lifecycle.load(Ordering::Acquire) {
            0 => InstructionLifecycle::Active,
            1 => InstructionLifecycle::Paused,
            _ => InstructionLifecycle::Cancelled,
        }
    }

    fn active_time(&self) -> Duration {
        Duration::from_millis(self.millis.load(Ordering::Acquire))
    }

    fn check_input(&self, _: &str) -> Result<(), ExecutionError> {
        match self.input.load(Ordering::Acquire) {
            0 => Ok(()),
            1 => Err(ExecutionError("Missing")),
            2 => Err(ExecutionError("Stale")),
            _ => Err(ExecutionError("Invalid")),
        }
    }

    fn transmitted(&self, _: &str, _: u64) -> Result<bool, ExecutionError> {
        Ok(self.transmitted.load(Ordering::Acquire))
    }

    fn motion(
        &self,
        _: MotionOperation,
    ) -> Pin<Box<dyn Future<Output = Result<(), ExecutionError>> + Send + '_>> {
        self.motion_started.store(true, Ordering::Release);
        Box::pin(std::future::pending())
    }
}

fn poll<F: Future>(future: Pin<&mut F>) -> Poll<F::Output> {
    future.poll(&mut Context::from_waker(Waker::noop()))
}

fn bindings() -> boundless_sdk::state::Bindings {
    let registry = Registry::new();
    let authority = registry.authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::new("/output", false)
            .lifetime(StateLifetime::Runtime)
            .allow_read(&authority)
            .allow_write(&authority),
    );
    component.require_read_write::<bool>("/output");
    component.declare(
        StateDefinition::<f64>::uninitialized("/input")
            .lifetime(StateLifetime::ProcessInput)
            .allow_read(&authority),
    );
    component.require_read::<f64>("/input");
    component.declare(
        StateDefinition::new("/geometry", 0_f64)
            .lifetime(StateLifetime::Configuration)
            .allow_read(&authority)
            .allow_write(&authority),
    );
    component.require_read_write::<f64>("/geometry");
    let mut schema = StateSchema::default();
    let id = schema.add(&authority, component);
    registry.link(schema).unwrap().bindings(id).unwrap().clone()
}

#[test]
fn active_time_pause_resume_and_cancel() {
    let host = Arc::new(Host::default());
    let (ctx, _) = ExecutionContext::new(bindings(), PlanningPolicy::Barrier, host.clone());
    let mut write = Box::pin(ctx.write("/output", true));
    assert!(matches!(poll(write.as_mut()), Poll::Ready(Ok(()))));
    drop(write);
    let mut sleep = Box::pin(ctx.sleep(Duration::from_millis(10)));
    assert!(poll(sleep.as_mut()).is_pending());
    host.millis.store(4, Ordering::Release);
    host.lifecycle.store(1, Ordering::Release);
    assert!(poll(sleep.as_mut()).is_pending());
    host.lifecycle.store(0, Ordering::Release);
    host.millis.store(9, Ordering::Release);
    assert!(poll(sleep.as_mut()).is_pending());
    host.millis.store(10, Ordering::Release);
    assert!(matches!(poll(sleep.as_mut()), Poll::Ready(Ok(()))));
    drop(sleep);
    assert!(ctx.read::<bool>("/output").unwrap());
    let mut waiting = Box::pin(ctx.wait_until::<bool>("/output", |_| false));
    assert!(poll(waiting.as_mut()).is_pending());
    host.lifecycle.store(2, Ordering::Release);
    assert!(matches!(
        poll(waiting.as_mut()),
        Poll::Ready(Err(ExecutionError("instruction cancelled")))
    ));
    drop(waiting);
    let mut write = Box::pin(ctx.write("/output", false));
    assert!(matches!(
        poll(write.as_mut()),
        Poll::Ready(Err(ExecutionError("instruction cancelled")))
    ));
    drop(write);
    assert!(ctx.complete().is_err());
}

#[test]
fn input_faults_permissions_and_foreign_completion() {
    let host = Arc::new(Host::default());
    let state = bindings();
    let (ctx, key) = ExecutionContext::new(state.clone(), PlanningPolicy::Continue, host.clone());
    for (status, error) in [(1, "Missing"), (2, "Stale"), (3, "Invalid")] {
        host.input.store(status, Ordering::Release);
        assert!(matches!(ctx.read::<f64>("/input"), Err(ExecutionError(e)) if e == error));
    }
    assert!(ctx.read::<bool>("/private").is_err());
    let mut denied = Box::pin(ctx.write("/missing", true));
    assert!(matches!(poll(denied.as_mut()), Poll::Ready(Err(_))));
    drop(denied);
    let mut geometry = Box::pin(ctx.write("/geometry", 1_f64));
    assert!(matches!(
        poll(geometry.as_mut()),
        Poll::Ready(Err(ExecutionError("Continue requires runtime state")))
    ));
    drop(geometry);
    let mut motion = Box::pin(ctx.motion(MotionOperation::Planned("G01 X1 F60".into())));
    assert!(matches!(
        poll(motion.as_mut()),
        Poll::Ready(Err(ExecutionError("Continue forbids motion")))
    ));
    drop(motion);
    assert!(!host.motion_started.load(Ordering::Acquire));
    let (foreign, foreign_key) = ExecutionContext::new(state, PlanningPolicy::Continue, host);
    assert!(key.accept(foreign.complete().unwrap(), || false).is_err());
    assert!(
        foreign_key
            .accept(ctx.complete().unwrap(), || false)
            .is_err()
    );
}

use boundless_cnc::{Axis, Configuration, Controller, Limits, MotionConfig};
use boundless_runtime::{InstructionContext, Runtime};
use boundless_sdk::{
    OperationStream,
    gcode::{Arguments, Instruction, InstructionDefinition, InstructionError, SchemaError},
};
use boundless_sim::VirtualBus;
use boundless_standard::dialects::standard;
use std::{sync::atomic::AtomicUsize, thread, time::Instant};

struct Handler {
    definition: InstructionDefinition,
    entered: Arc<AtomicUsize>,
    mode: u8,
}

impl Instruction<InstructionContext> for Handler {
    fn definition(&self) -> &InstructionDefinition {
        &self.definition
    }

    fn executable(&self) -> bool {
        true
    }

    fn execute(&self, _: &Arguments, ctx: &mut InstructionContext) -> Result<(), InstructionError> {
        ctx.defer(Task {
            entered: self.entered.clone(),
            mode: self.mode,
        })
    }
}

struct Task {
    entered: Arc<AtomicUsize>,
    mode: u8,
}

impl ExecutableInstruction for Task {
    fn timeout(&self) -> Option<Duration> {
        match self.mode {
            2 => Some(Duration::from_millis(50)),
            6 => Some(Duration::from_millis(200)),
            _ => None,
        }
    }

    async fn execute(self, ctx: ExecutionContext) -> Result<InstructionCompletion, ExecutionError> {
        self.entered.fetch_add(1, Ordering::Release);
        match self.mode {
            0 => ctx.sleep(Duration::from_millis(250)).await?,
            1 | 2 => ctx.sleep(Duration::from_secs(30)).await?,
            3 => return Err(ExecutionError("custom failure")),
            4 => panic!("custom panic"),
            5 => {
                ctx.motion(MotionOperation::Planned("G01 X10 F300".into()))
                    .await?
            }
            6 => ctx.sleep(Duration::from_millis(100)).await?,
            7 => {
                // Simulate proprietary work that does not yield to the executor.
                wait_for(|| self.entered.load(Ordering::Acquire) == 2);
                let result = ctx.complete();
                self.entered
                    .store(if result.is_err() { 3 } else { 4 }, Ordering::Release);
                return result;
            }
            _ => unreachable!(),
        }
        ctx.complete()
    }
}

fn controller(mode: u8, entered: Arc<AtomicUsize>, fault: bool) -> Controller {
    let motion = MotionConfig::stream(
        OperationStream::new(std::iter::once(MotionOperation::Planned("M42".into())), 0),
        |_| true,
    )
    .queue_capacity(1);
    let config = Configuration {
        id: "executable-lifecycle".into(),
        axes: vec![Axis {
            id: "X".into(),
            initial: 0.,
        }],
        limits: Limits {
            velocity: 10.,
            acceleration: 100.,
            jerk: 1000.,
            cycle: Duration::from_millis(1),
        },
    };
    let bus = if fault {
        VirtualBus::with_fault(100, 0)
    } else {
        VirtualBus::default()
    };
    Controller::builder(config, bus, motion)
        .dialect(move |names| {
            let runtime = Runtime::builder(names, |axes| -> Result<_, SchemaError> {
                let definition = InstructionDefinition::builder("M42").build()?;
                standard(axes)?
                    .into_builder()
                    .instruction(Handler {
                        definition,
                        entered,
                        mode,
                    })
                    .build()
            })?;
            runtime.link()
        })
        .build()
        .unwrap()
}

fn wait_for(mut condition: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(5);
    while !condition() {
        assert!(Instant::now() < deadline, "instruction lifecycle timed out");
        thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn controller_pause_resume_and_stop() {
    for mode in [0, 1, 5, 6] {
        let entered = Arc::new(AtomicUsize::new(0));
        let cnc = controller(mode, entered.clone(), false);
        cnc.start().unwrap();
        wait_for(|| entered.load(Ordering::Acquire) == 1);
        let registry = cnc.registry();
        if mode == 0 || mode == 6 {
            cnc.pause().unwrap();
            wait_for(|| registry.read("/cnc/execution").unwrap() == "paused");
            thread::sleep(Duration::from_millis(300));
            assert_ne!(registry.read("/cnc/execution").unwrap(), "completed");
            cnc.resume().unwrap();
            wait_for(|| registry.read("/cnc/execution").unwrap() == "completed");
        } else {
            if mode == 5 {
                wait_for(|| {
                    registry
                        .read("/motion/axes/X/actual")
                        .unwrap()
                        .as_f64()
                        .unwrap()
                        > 0.05
                });
            }
            cnc.stop().unwrap();
            if mode == 5 {
                let x = registry
                    .read("/motion/axes/X/actual")
                    .unwrap()
                    .as_f64()
                    .unwrap();
                assert!((0.05..10.).contains(&x));
            }
            wait_for(|| registry.read("/cnc/execution").unwrap() == "stopped");
        }
        assert_eq!(entered.load(Ordering::Acquire), 1);
        cnc.try_shutdown().unwrap();
        drop(cnc);
        wait_for(|| Arc::strong_count(&entered) == 1);
    }
}

#[test]
fn controller_faults_instructions_and_hardware() {
    for (mode, fault, code) in [
        (2, false, "INSTRUCTION_TIMEOUT"),
        (3, false, "custom failure"),
        (4, false, "INSTRUCTION_PANIC"),
        (1, true, "DRIVE_FAULT"),
    ] {
        let entered = Arc::new(AtomicUsize::new(0));
        let cnc = controller(mode, entered.clone(), fault);
        assert!(matches!(
            cnc.start(),
            Ok(()) | Err(boundless_cnc::Error::Fault)
        ));
        let registry = cnc.registry();
        wait_for(|| registry.read("/cnc/execution").unwrap() == "faulted");
        assert_eq!(registry.read("/cnc/fault").unwrap(), code);
        assert!(
            matches!(cnc.try_shutdown(),Err(boundless_cnc::ShutdownError::Motion(actual)) if actual==code)
        );
        drop(cnc);
        wait_for(|| Arc::strong_count(&entered) == 1);
    }
}

/** A stop wins over a late acknowledgement, including for an equal-value retry. */
#[test]
fn revoked_confirmation_cannot_complete_a_subsequent_instruction() {
    let state = bindings();
    let old = Arc::new(Host::default());
    let (ctx, _) = ExecutionContext::new(state.clone(), PlanningPolicy::Continue, old.clone());
    let mut previous = std::pin::pin!(ctx.write_transmitted("/output", true));
    assert!(poll(previous.as_mut()).is_pending());
    old.lifecycle.store(2, Ordering::Release);
    let next = Arc::new(Host::default());
    let (fresh, _) = ExecutionContext::new(state, PlanningPolicy::Continue, next.clone());
    let mut pending = std::pin::pin!(fresh.write_transmitted("/output", true));
    assert!(poll(pending.as_mut()).is_pending());
    old.transmitted.store(true, Ordering::Release);
    assert!(matches!(
        poll(previous.as_mut()),
        Poll::Ready(Err(ExecutionError("instruction cancelled")))
    ));
    assert!(poll(pending.as_mut()).is_pending());
    next.transmitted.store(true, Ordering::Release);
    assert!(matches!(poll(pending.as_mut()), Poll::Ready(Ok(()))));
}

#[test]
fn motion_cancellation_and_transmission_wait() {
    let host = Arc::new(Host::default());
    let state = bindings();
    let (ctx, key) = ExecutionContext::new(state.clone(), PlanningPolicy::Barrier, host.clone());
    let mut write = Box::pin(ctx.write_transmitted("/output", true));
    assert!(poll(write.as_mut()).is_pending());
    host.transmitted.store(true, Ordering::Release);
    assert!(matches!(poll(write.as_mut()), Poll::Ready(Ok(()))));
    drop(write);
    let mut motion = Box::pin(ctx.motion(MotionOperation::Planned("G01 X1 F60".into())));
    assert!(poll(motion.as_mut()).is_pending());
    assert!(host.motion_started.load(Ordering::Acquire));
    host.lifecycle.store(2, Ordering::Release);
    assert!(matches!(
        poll(motion.as_mut()),
        Poll::Ready(Err(ExecutionError("instruction cancelled")))
    ));
    drop(motion);
    assert!(ctx.complete().is_err());
    let other = Arc::new(Host::default());
    let (ctx, _) = ExecutionContext::new(state, PlanningPolicy::Barrier, other.clone());
    let token = ctx.complete().unwrap();
    other.lifecycle.store(2, Ordering::Release);
    assert!(key.accept(token, || false).is_err());
}

#[test]
fn stop_revokes_a_blocked_poll_without_waiting_for_it() {
    let entered = Arc::new(AtomicUsize::new(0));
    let cnc = controller(7, entered.clone(), false);
    cnc.start().unwrap();
    wait_for(|| entered.load(Ordering::Acquire) == 1);
    cnc.stop().unwrap();
    let registry = cnc.registry();
    wait_for(|| registry.read("/cnc/execution").unwrap() == "stopped");
    entered.store(2, Ordering::Release);
    wait_for(|| entered.load(Ordering::Acquire) >= 3);
    assert_eq!(entered.load(Ordering::Acquire), 3);
    assert_eq!(registry.read("/cnc/execution").unwrap(), "stopped");
    cnc.try_shutdown().unwrap();
    drop(cnc);
    wait_for(|| Arc::strong_count(&entered) == 1);
}

#[test]
fn cancellation_during_staging_does_not_publish() {
    let host = Arc::new(Host::default());
    let state = bindings();
    let (ctx, _) = ExecutionContext::new(state.clone(), PlanningPolicy::Barrier, host.clone());
    let mut write = std::pin::pin!(ctx.transaction(|batch| {
        batch.set("/output", true)?;
        host.lifecycle.store(2, Ordering::Release);
        Ok(())
    }));
    assert!(matches!(poll(write.as_mut()), Poll::Ready(Err(_))));
    assert!(!state.read::<bool>("/output").unwrap().read().unwrap());
}

#[test]
fn pause_at_terminal_poll_retains_the_original_token() {
    let host = Arc::new(Host::default());
    let (ctx, key) = ExecutionContext::new(bindings(), PlanningPolicy::Continue, host.clone());
    host.lifecycle.store(1, Ordering::Release);
    let token = ctx.complete().unwrap();
    let mut waits = 0;
    key.accept(token, || {
        waits += 1;
        host.lifecycle.store(0, Ordering::Release);
        true
    })
    .unwrap();
    assert_eq!(waits, 1);
    let (ctx, key) = ExecutionContext::new(bindings(), PlanningPolicy::Continue, host.clone());
    let token = ctx.complete().unwrap();
    host.lifecycle.store(2, Ordering::Release);
    assert_eq!(
        key.accept(token, || panic!("cancelled host")),
        Err(ExecutionError("INSTRUCTION_CANCELLED"))
    );
}
