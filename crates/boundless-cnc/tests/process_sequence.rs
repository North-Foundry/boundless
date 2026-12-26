//! Public process sequences, motion fences and lifecycle observations.

use boundless_cnc::{Axis, Configuration, Controller, Limits, MotionConfig};
use boundless_runtime::{InstructionContext, Runtime};
use boundless_sdk::{
    MotionOperation, OperationStream,
    executable::*,
    gcode::{Arguments, Instruction, InstructionDefinition, InstructionError},
    hal::{ProcessLayout, Sample},
    process::ProcessMapping,
    state::{Access, Component, StateDefinition, StateLifetime},
};
use boundless_sim::VirtualBus;
use boundless_standard::gcode::G01;
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicUsize, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

const BIT: &str = "/sequence/bit";
const INT: &str = "/sequence/int";
const REAL: &str = "/sequence/real";
const READY: &str = "/sequence/ready";
const GATE: &str = "/sequence/gate";

#[derive(Default)]
struct Probe {
    phase: AtomicUsize,
    prepared: AtomicUsize,
    exchanges: AtomicUsize,
    release: AtomicBool,
    bad: AtomicUsize,
    quality: AtomicUsize,
    result: AtomicUsize,
    fault: AtomicBool,
    fault_on_bit: AtomicBool,
    seen: [AtomicUsize; 12],
}

struct Line {
    inner: G01,
    probe: Arc<Probe>,
}
impl Instruction<InstructionContext> for Line {
    fn definition(&self) -> &InstructionDefinition {
        self.inner.definition()
    }
    fn execute(
        &self,
        args: &Arguments,
        ctx: &mut InstructionContext,
    ) -> Result<(), InstructionError> {
        self.probe.prepared.fetch_add(1, Ordering::Release);
        self.inner.execute(args, ctx)
    }
}

struct Macro {
    definition: InstructionDefinition,
    probe: Arc<Probe>,
    mode: usize,
}
impl Instruction<InstructionContext> for Macro {
    fn definition(&self) -> &InstructionDefinition {
        &self.definition
    }
    fn executable(&self) -> bool {
        true
    }
    fn declare_states(&self, c: &mut Component) {
        c.require_write::<bool>(BIT);
        c.require_write::<i64>(INT);
        c.require_write::<f64>(REAL);
        c.require_read::<bool>(READY);
        c.require_read::<bool>(GATE);
    }
    fn execute(&self, _: &Arguments, ctx: &mut InstructionContext) -> Result<(), InstructionError> {
        ctx.defer(Task {
            probe: self.probe.clone(),
            mode: self.mode,
        })
    }
}
struct Task {
    probe: Arc<Probe>,
    mode: usize,
}
impl ExecutableInstruction for Task {
    fn planning(&self) -> PlanningPolicy {
        PlanningPolicy::Continue
    }
    async fn execute(self, ctx: ExecutionContext) -> Result<InstructionCompletion, ExecutionError> {
        if self.mode == 2 {
            self.probe.phase.store(15, Ordering::Release);
            ctx.wait_until::<bool>(GATE, |v| v).await?;
            let result = match ctx.read::<bool>(READY) {
                Err(ExecutionError("missing process input")) => 1,
                Err(ExecutionError("stale process input")) => 2,
                Err(ExecutionError("invalid process input")) => 3,
                Ok(true) => 4,
                _ => 99,
            };
            self.probe.result.store(result, Ordering::Release);
            return ctx.complete();
        }
        if self.mode == 4 {
            self.probe.phase.store(17, Ordering::Release);
            ctx.write_transmitted(BIT, true).await?;
            self.probe.result.store(99, Ordering::Release);
            return ctx.complete();
        }
        if self.mode == 3 {
            let mut write = Box::pin(ctx.write_transmitted(BIT, true));
            let pending = std::future::poll_fn(|cx| {
                use std::future::Future;
                std::task::Poll::Ready(write.as_mut().poll(cx).is_pending())
            })
            .await;
            self.probe
                .result
                .store(if pending { 1 } else { 99 }, Ordering::Release);
            self.probe.phase.store(16, Ordering::Release);
            // Retain the pending confirmation future until stop or fault revokes it.
            ctx.wait_until::<bool>(GATE, |ready| ready).await?;
            write.await?;
            return ctx.complete();
        }
        if self.mode == 0 && self.probe.prepared.load(Ordering::Acquire) != 2 {
            return Err(ExecutionError("lookahead did not cross M42"));
        }
        if self.mode != 2 {
            for (i, value) in [true, false, true, false].into_iter().enumerate() {
                self.probe.phase.store(i + 1, Ordering::Release);
                ctx.write_transmitted(BIT, value).await?;
            }
            if self.mode == 1 {
                for (i, value) in [7_i64, 7, -3, -3].into_iter().enumerate() {
                    self.probe.phase.store(i + 5, Ordering::Release);
                    let before = self.probe.exchanges.load(Ordering::Acquire);
                    ctx.write_transmitted(INT, value).await?;
                    if self.probe.exchanges.load(Ordering::Acquire) <= before {
                        return Err(ExecutionError("integer acknowledged without exchange"));
                    }
                }
                for (i, value) in [1.5_f64, 1.5, -2.25, -2.25].into_iter().enumerate() {
                    self.probe.phase.store(i + 9, Ordering::Release);
                    let before = self.probe.exchanges.load(Ordering::Acquire);
                    ctx.write_transmitted(REAL, value).await?;
                    if self.probe.exchanges.load(Ordering::Acquire) <= before {
                        return Err(ExecutionError("numeric acknowledged without exchange"));
                    }
                }
            }
        }
        self.probe.phase.store(13, Ordering::Release);
        ctx.wait_until::<bool>(READY, |ready| ready).await?;
        ctx.complete()
    }
}

fn controller(source: &str, probe: Arc<Probe>, fault: bool) -> Controller {
    let mode = if source.contains("X10") { 0 } else { 1 };
    controller_mode(source, probe, fault, mode)
}

fn controller_mode(source: &str, probe: Arc<Probe>, fault: bool, mode: usize) -> Controller {
    let names = vec!["X".to_owned()];
    let counter = probe.clone();
    let mut setup = Runtime::builder(&names, move |axes| {
        let coords = boundless_standard::gcode::ProgrammableCoordinates::from_axis_space(axes)
            .map_err(|_| boundless_sdk::gcode::SchemaError::InvalidCoordinates)?;
        boundless_sdk::gcode::Dialect::builder("sequence")
            .instruction(boundless_standard::gcode::G90::new()?)
            .initial_instruction("G90")
            .instruction(Line {
                inner: G01::new(coords)?,
                probe: counter.clone(),
            })
            .instruction(Macro {
                definition: InstructionDefinition::builder("M42").build()?,
                probe: counter.clone(),
                mode,
            })
            .build()
    })
    .unwrap();
    setup.allow_write("M42", BIT).unwrap();
    setup.allow_write("M42", INT).unwrap();
    setup.allow_write("M42", REAL).unwrap();
    setup.allow_read("M42", READY).unwrap();
    setup.allow_read("M42", GATE).unwrap();
    let authority = setup.authority();
    let mut provider = Component::default();
    provider.declare(
        StateDefinition::new(BIT, false)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadOnly)
            .allow_read(&authority)
            .allow_write(&authority),
    );
    provider.declare(
        StateDefinition::new(INT, 0_i64)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadOnly)
            .allow_read(&authority)
            .allow_write(&authority),
    );
    provider.declare(
        StateDefinition::new(REAL, 0_f64)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadOnly)
            .allow_read(&authority)
            .allow_write(&authority),
    );
    provider.declare(
        StateDefinition::<bool>::uninitialized(READY)
            .lifetime(StateLifetime::ProcessInput)
            .external_access(Access::WriteOnly)
            .allow_read(&authority)
            .allow_write(&authority),
    );
    provider.declare(
        StateDefinition::<bool>::uninitialized(GATE)
            .lifetime(StateLifetime::ProcessInput)
            .external_access(Access::WriteOnly)
            .allow_read(&authority)
            .allow_write(&authority),
    );
    provider.require_read::<bool>(GATE);
    provider.require_write::<bool>(GATE);
    provider.require_read_write::<bool>(BIT);
    provider.require_read_write::<i64>(INT);
    provider.require_read_write::<f64>(REAL);
    provider.require_read::<bool>(READY);
    provider.require_write::<bool>(READY);
    let id = setup.add_component(&authority, provider);
    let runtime = setup.link().unwrap();
    let bindings = runtime.bindings(id).unwrap().clone();
    let mut channels = ProcessLayout::builder();
    let bit = channels.output::<bool>("bit").unwrap();
    let int = channels.output::<i64>("int").unwrap();
    let real = channels.output::<f64>("real").unwrap();
    let ready = channels.input::<bool>("ready").unwrap();
    let gate = channels.input::<bool>("gate").unwrap();
    let mapping = ProcessMapping::builder(runtime.registry(), bindings)
        .output(BIT, bit)
        .output(INT, int)
        .output(REAL, real)
        .input(READY, ready)
        .input(GATE, gate)
        .build()
        .unwrap();
    let device = probe.clone();
    let observer = probe.clone();
    let bus = if fault {
        VirtualBus::with_fault(100, 0)
    } else {
        VirtualBus::default()
    };
    let bus = bus
        .with_channels(channels.build().unwrap())
        .with_device(move |outputs, inputs| {
            if device.fault.load(Ordering::Acquire)
                || (device.fault_on_bit.load(Ordering::Acquire) && bit.get(outputs)?)
            {
                return Err(boundless_hal::DriveFault::Axis(0));
            }
            let cycle = device.exchanges.fetch_add(1, Ordering::AcqRel) + 1;
            let phase = device.phase.load(Ordering::Acquire);
            let matches = match phase {
                1..=4 => bit.get(outputs)? == (phase % 2 == 1),
                5..=8 => int.get(outputs)? == [7, 7, -3, -3][phase - 5],
                9..=12 => real.get(outputs)? == [1.5, 1.5, -2.25, -2.25][phase - 9],
                _ => false,
            };
            if matches {
                let _ = device.seen[phase - 1].compare_exchange(
                    0,
                    cycle,
                    Ordering::AcqRel,
                    Ordering::Acquire,
                );
            }
            let release = device.release.load(Ordering::Acquire);
            let sample = match device.quality.load(Ordering::Acquire) {
                1 => Sample::Missing,
                2 => Sample::Stale,
                3 => Sample::Invalid,
                4 => Sample::Value(true),
                _ => Sample::Value(release),
            };
            gate.set(inputs, Sample::Value(release))?;
            ready.set(inputs, sample)
        })
        .with_observer(move |_, commands, _| {
            if observer.phase.load(Ordering::Acquire) == 13 {
                let x = commands[0];
                if (x.position - 10.).abs() > 1e-8 || x.velocity.abs() > 1e-8 {
                    observer.bad.fetch_add(1, Ordering::Relaxed);
                }
            }
        });
    let config = Configuration {
        id: "process-sequence".into(),
        axes: vec![Axis {
            id: "X".into(),
            initial: 0.,
        }],
        limits: Limits {
            velocity: 100.,
            acceleration: 1000.,
            jerk: 10000.,
            cycle: Duration::from_millis(1),
        },
    };
    let stream = OperationStream::new(std::iter::once(MotionOperation::Planned(source.into())), 16);
    Controller::builder(
        config,
        bus,
        MotionConfig::stream(stream, |_| true).queue_capacity(1),
    )
    .dialect(move |_| Ok(runtime))
    .process_mapping(mapping)
    .build()
    .unwrap()
}

fn wait(mut predicate: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(30);
    while !predicate() {
        assert!(Instant::now() < deadline, "process sequence timed out");
        thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn ordered_typed_transmissions() {
    let probe = Arc::new(Probe::default());
    probe.release.store(true, Ordering::Release);
    let cnc = controller("M42", probe.clone(), false);
    cnc.start().unwrap();
    wait(|| cnc.registry().read("/cnc/execution").unwrap() == "completed");
    let cycles: Vec<_> = probe
        .seen
        .iter()
        .map(|v| v.load(Ordering::Acquire))
        .collect();
    assert!(
        cycles[0] > 0 && cycles.windows(2).all(|p| p[0] < p[1]),
        "{cycles:?}"
    );
    cnc.try_shutdown().unwrap();
}

#[test]
fn continue_fences_motion_and_pause_keeps_bus_alive() {
    let probe = Arc::new(Probe::default());
    let cnc = controller("G90\nG01 X10 F300\nM42\nG01 X20 F300", probe.clone(), false);
    cnc.start().unwrap();
    wait(|| probe.phase.load(Ordering::Acquire) == 13);
    assert_eq!(probe.prepared.load(Ordering::Acquire), 2);
    cnc.pause().unwrap();
    wait(|| cnc.registry().read("/cnc/execution").unwrap() == "paused");
    let before = probe.exchanges.load(Ordering::Acquire);
    probe.release.store(true, Ordering::Release);
    wait(|| probe.exchanges.load(Ordering::Acquire) > before + 5);
    assert_eq!(cnc.registry().read("/motion/axes/X/actual").unwrap(), 10.);
    assert_eq!(probe.bad.load(Ordering::Acquire), 0);
    probe.phase.store(14, Ordering::Release);
    cnc.resume().unwrap();
    wait(|| cnc.registry().read("/cnc/execution").unwrap() == "completed");
    assert_eq!(cnc.registry().read("/motion/axes/X/actual").unwrap(), 20.);
    cnc.try_shutdown().unwrap();
}

#[test]
fn stop_waiting_for_input_and_fault_during_motion() {
    for fault in [false, true] {
        let probe = Arc::new(Probe::default());
        let cnc = controller("G90 G01 X1 F300\nM42\nG01 X2 F300", probe.clone(), fault);
        assert!(matches!(
            cnc.start(),
            Ok(()) | Err(boundless_cnc::Error::Fault)
        ));
        if fault {
            wait(|| cnc.registry().read("/cnc/execution").unwrap() == "faulted");
            let _ = cnc.try_shutdown();
        } else {
            wait(|| probe.phase.load(Ordering::Acquire) == 13);
            cnc.stop().unwrap();
            wait(|| cnc.registry().read("/cnc/execution").unwrap() == "stopped");
            probe.release.store(true, Ordering::Release);
            assert_ne!(cnc.registry().read("/cnc/execution").unwrap(), "completed");
            cnc.try_shutdown().unwrap();
        }
    }
}

#[test]
fn input_quality_and_updates_during_pause() {
    use boundless_cnc::ProcessValue;
    use boundless_sdk::hal::Sample;

    for (quality, sample) in [
        (1, Sample::Missing),
        (2, Sample::Stale),
        (3, Sample::Invalid),
        (4, Sample::Value(ProcessValue::Digital(true))),
    ] {
        let probe = Arc::new(Probe::default());
        probe.quality.store(quality, Ordering::Release);
        let cnc = controller_mode("M42", probe.clone(), false, 2);
        cnc.start().unwrap();
        wait(|| probe.phase.load(Ordering::Acquire) == 15);
        cnc.pause().unwrap();
        wait(|| cnc.registry().read("/cnc/execution").unwrap() == "paused");
        wait(|| {
            cnc.process_status().is_some_and(|s| {
                s.inputs
                    .iter()
                    .any(|(path, value)| path == READY && *value == sample)
            })
        });
        probe.release.store(true, Ordering::Release);
        let before = probe.exchanges.load(Ordering::Acquire);
        wait(|| probe.exchanges.load(Ordering::Acquire) > before + 3);
        wait(|| {
            cnc.process_status().is_some_and(|s| {
                s.inputs.iter().any(|(path, value)| {
                    path == GATE && *value == Sample::Value(ProcessValue::Digital(true))
                })
            })
        });
        assert_eq!(probe.result.load(Ordering::Acquire), 0);
        assert_eq!(cnc.registry().read("/cnc/execution").unwrap(), "paused");
        cnc.resume().unwrap();
        wait(|| cnc.registry().read("/cnc/execution").unwrap() == "completed");
        assert_eq!(probe.result.load(Ordering::Acquire), quality);
        cnc.try_shutdown().unwrap();
    }
}

#[test]
fn stop_or_fault_revokes_pending_confirmation() {
    for fault in [false, true] {
        let probe = Arc::new(Probe::default());
        let cnc = controller_mode("M42\nG01 X2 F300", probe.clone(), false, 3);
        cnc.start().unwrap();
        wait(|| probe.phase.load(Ordering::Acquire) == 16);
        assert_eq!(
            probe.result.load(Ordering::Acquire),
            1,
            "confirmation must be pending"
        );
        if fault {
            probe.fault.store(true, Ordering::Release);
            wait(|| cnc.registry().read("/cnc/execution").unwrap() == "faulted");
            assert_eq!(cnc.registry().read("/motion/axes/X/actual").unwrap(), 0.);
            let _ = cnc.try_shutdown();
        } else {
            cnc.stop().unwrap();
            wait(|| cnc.registry().read("/cnc/execution").unwrap() == "stopped");
            probe.release.store(true, Ordering::Release);
            let before = probe.exchanges.load(Ordering::Acquire);
            wait(|| probe.exchanges.load(Ordering::Acquire) > before + 3);
            assert_eq!(cnc.registry().read("/motion/axes/X/actual").unwrap(), 0.);
            assert_ne!(cnc.registry().read("/cnc/execution").unwrap(), "completed");
            assert_eq!(cnc.registry().read("/cnc/execution").unwrap(), "stopped");
            cnc.try_shutdown().unwrap();
        }
    }
}

#[test]
fn failed_exchange_does_not_confirm_or_start_next_move() {
    let probe = Arc::new(Probe::default());
    probe.fault_on_bit.store(true, Ordering::Release);
    let cnc = controller_mode("M42\nG01 X2 F300", probe.clone(), false, 4);
    assert!(matches!(
        cnc.start(),
        Ok(()) | Err(boundless_cnc::Error::Fault)
    ));
    wait(|| cnc.registry().read("/cnc/execution").unwrap() == "faulted");
    assert_eq!(probe.phase.load(Ordering::Acquire), 17);
    assert_eq!(probe.result.load(Ordering::Acquire), 0);
    assert_eq!(cnc.registry().read("/motion/axes/X/actual").unwrap(), 0.);
    if let Some(status) = cnc.process_status() {
        assert!(!status.transmitted.iter().any(
            |(path, value)| path == BIT && *value == boundless_cnc::ProcessValue::Digital(true)
        ));
    }
    let _ = cnc.try_shutdown();
}
