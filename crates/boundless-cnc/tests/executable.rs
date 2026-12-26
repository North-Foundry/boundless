//! Public API examples for ordered executable instructions.

use boundless_cnc::{Axis, Configuration, Controller, Limits, MotionConfig};
use boundless_runtime::{InstructionContext, Runtime};
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, AxisTarget, FeedRate, LinearPath,
    MotionOperation, OperationStream, TraversalConfig, TraversalItem, TraversalPath,
    TraversalSequence,
    executable::*,
    gcode::{
        Arguments, Dialect, Instruction, InstructionDefinition, InstructionError, Parameter,
        SchemaError,
    },
    hal::{ProcessLayout, Sample},
    motion_context::MotionContext,
    process::ProcessMapping,
    state::{Access, Component, StateDefinition, StateLifetime},
};
use boundless_sim::VirtualBus;
use boundless_standard::gcode::{G01, G90, G91, ProgrammableCoordinates};
use std::{
    sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

const ENABLE: &str = "/pump/enable";
const PRESSURE: &str = "/pump/pressure";
const OFFSET: &str = "/geometry/offset";

/// A single-use task. Its capabilities are supplied by the linked selector.
struct Task {
    kind: Kind,
    prepared: Arc<AtomicUsize>,
}

enum Kind {
    Pump,
    Quality,
    Pressure(f64),
    Offset,
    Compound(Vec<MotionOperation>),
}

impl ExecutableInstruction for Task {
    fn planning(&self) -> PlanningPolicy {
        match self.kind {
            Kind::Pump | Kind::Pressure(_) => PlanningPolicy::Continue,
            _ => PlanningPolicy::Barrier,
        }
    }

    async fn execute(self, ctx: ExecutionContext) -> Result<InstructionCompletion, ExecutionError> {
        match self.kind {
            Kind::Quality => {
                ctx.write_transmitted(ENABLE, true).await?;
                let error = ctx.read::<f64>(PRESSURE).unwrap_err();
                self.prepared.store(
                    match error.0 {
                        "missing process input" => 10,
                        "stale process input" => 11,
                        "invalid process input" => 12,
                        _ => return Err(error),
                    },
                    Ordering::Release,
                );
            }
            Kind::Pump => ctx.write(ENABLE, true).await?,
            Kind::Pressure(target) => {
                // Both following G01 handlers must have prepared before this task runs.
                if self.prepared.load(Ordering::Acquire) < 3 {
                    self.prepared.fetch_add(1000, Ordering::Release);
                    return Err(ExecutionError("lookahead did not cross Continue"));
                }
                ctx.write_transmitted(ENABLE, true).await?;
                ctx.wait_until::<f64>(PRESSURE, |p| p >= target).await?;
            }
            Kind::Offset => {
                // Every invocation must see only the preceding prepared moves.
                let previous = self.prepared.fetch_add(100, Ordering::AcqRel);
                if previous != 0 && previous != 101 {
                    return Err(ExecutionError("preparation crossed a barrier"));
                }
                let offset = ctx.read::<f64>(OFFSET)?;
                ctx.write(OFFSET, offset + 2.).await?;
            }
            Kind::Compound(moves) => {
                let mut moves = moves.into_iter();
                ctx.motion(moves.next().ok_or(ExecutionError("missing planned move"))?)
                    .await?;
                ctx.write_transmitted(ENABLE, true).await?;
                ctx.wait_until::<f64>(PRESSURE, |p| p >= 5.).await?;
                for movement in moves {
                    ctx.motion(movement).await?;
                }
                ctx.write_transmitted(ENABLE, false).await?;
            }
        }
        ctx.complete()
    }
}

/// A selector which defers work without producing effects during preparation.
struct Deferred {
    definition: InstructionDefinition,
    kind: usize,
    prepared: Arc<AtomicUsize>,
    moves: Vec<MotionOperation>,
}

impl Instruction<InstructionContext> for Deferred {
    fn definition(&self) -> &InstructionDefinition {
        &self.definition
    }
    fn executable(&self) -> bool {
        true
    }
    fn declare_states(&self, component: &mut Component) {
        if self.kind == 2 {
            component.require_read_write::<f64>(OFFSET);
        } else {
            component.require_write::<bool>(ENABLE);
            if self.kind != 0 {
                component.require_read::<f64>(PRESSURE);
            }
        }
    }
    fn execute(
        &self,
        args: &Arguments,
        ctx: &mut InstructionContext,
    ) -> Result<(), InstructionError> {
        let kind = match self.kind {
            0 => Kind::Pump,
            1 => Kind::Pressure(
                args.decimal("P")
                    .map_err(|e| InstructionError::new("pump.pressure", e.to_string()))?,
            ),
            2 => Kind::Offset,
            4 => Kind::Quality,
            _ => Kind::Compound(self.moves.clone()),
        };
        ctx.defer(Task {
            kind,
            prepared: self.prepared.clone(),
        })
    }
}

/// Instrument actual prepared G01 invocations through the public handler API.
struct CountedLine {
    line: G01,
    prepared: Arc<AtomicUsize>,
}

impl Instruction<InstructionContext> for CountedLine {
    fn definition(&self) -> &InstructionDefinition {
        self.line.definition()
    }
    fn execute(
        &self,
        args: &Arguments,
        ctx: &mut InstructionContext,
    ) -> Result<(), InstructionError> {
        self.prepared.fetch_add(1, Ordering::AcqRel);
        <G01 as Instruction<InstructionContext>>::execute(&self.line, args, ctx)
    }
}

/// A prepared movement that consumes the program's current geometric reference.
struct ReferenceMove {
    definition: InstructionDefinition,
    prepared: Arc<AtomicUsize>,
}

impl Instruction<InstructionContext> for ReferenceMove {
    fn definition(&self) -> &InstructionDefinition {
        &self.definition
    }
    fn declare_states(&self, component: &mut Component) {
        component.require_read::<f64>(OFFSET);
    }
    fn execute(&self, _: &Arguments, ctx: &mut InstructionContext) -> Result<(), InstructionError> {
        let offset = ctx.read::<f64>(OFFSET)?;
        self.prepared.fetch_add(1, Ordering::AcqRel);
        let target = ctx
            .resolve_targets(&[AxisTarget::new("X", offset + 1.)])
            .map_err(|e| InstructionError::new("target", e.to_string()))?;
        let feed = FeedRate::new(300., ctx.feed_unit()).unwrap();
        ctx.submit_linear(target, feed)
            .map_err(|e| InstructionError::new("motion", e.to_string()))
    }
}

fn dialect(
    axes: &AxisSpace,
    prepared: Arc<AtomicUsize>,
    moves: Vec<MotionOperation>,
) -> Result<Dialect<InstructionContext>, SchemaError> {
    let coordinates = ProgrammableCoordinates::from_axis_space(axes)
        .map_err(|_| SchemaError::InvalidCoordinates)?;
    let mut builder = Dialect::builder("example")
        .instruction(CountedLine {
            line: G01::new(coordinates)?,
            prepared: prepared.clone(),
        })
        .instruction(G90::new()?)
        .instruction(G91::new()?)
        .initial_instruction("G90")
        .instruction(ReferenceMove {
            definition: InstructionDefinition::builder("G8").build()?,
            prepared: prepared.clone(),
        });
    for (selector, kind) in [("M40", 0), ("M42", 1), ("M43", 2), ("G9", 3), ("M44", 4)] {
        builder = builder.instruction(Deferred {
            definition: if selector == "M42" {
                InstructionDefinition::builder(selector)
                    .parameter(Parameter::decimal("P").required())
                    .build()?
            } else {
                InstructionDefinition::builder(selector).build()?
            },
            kind,
            prepared: prepared.clone(),
            moves: moves.clone(),
        });
    }
    builder.build()
}

fn run(source: &str, moves: Vec<MotionOperation>, expected: f64, expected_enable: bool) {
    fixture(source, moves, expected, expected_enable, None);
}

#[test]
fn rejects_unusable_device_feedback() {
    for (sample, code) in [
        (Sample::Missing, 10),
        (Sample::Stale, 11),
        (Sample::Invalid, 12),
    ] {
        fixture("M44", vec![], 0., true, Some((sample, code)));
    }
}

fn fixture(
    source: &str,
    moves: Vec<MotionOperation>,
    expected: f64,
    expected_enable: bool,
    quality: Option<(Sample<f64>, usize)>,
) {
    let prepared = Arc::new(AtomicUsize::new(0));
    let counter = prepared.clone();
    let names = if source.contains("Y30") {
        vec!["X".to_owned(), "Y".to_owned()]
    } else {
        vec!["X".to_owned()]
    };
    let mut setup = Runtime::builder(&names, move |axes| dialect(axes, counter, moves)).unwrap();
    for selector in ["M40", "M42", "G9", "M44"] {
        setup.allow_write(selector, ENABLE).unwrap();
        if selector != "M40" {
            setup.allow_read(selector, PRESSURE).unwrap();
        }
    }
    setup.allow_write("M43", OFFSET).unwrap();
    setup.allow_read("M43", OFFSET).unwrap();
    setup.allow_read("G8", OFFSET).unwrap();
    let authority = setup.authority();
    let mut provider = Component::default();
    provider.declare(
        StateDefinition::new(ENABLE, false)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadOnly)
            .allow_read(&authority)
            .allow_write(&authority),
    );
    provider.declare(
        StateDefinition::<f64>::uninitialized(PRESSURE)
            .lifetime(StateLifetime::ProcessInput)
            .external_access(Access::WriteOnly)
            .allow_read(&authority)
            .allow_write(&authority),
    );
    provider.declare(StateDefinition::new(OFFSET, 0_f64).lifetime(StateLifetime::Program));
    provider.require_read_write::<bool>(ENABLE);
    provider.require_read::<f64>(PRESSURE);
    provider.require_write::<f64>(PRESSURE);
    let id = setup.add_component(&authority, provider);
    let runtime = setup.link().unwrap();
    let bindings = runtime.bindings(id).unwrap().clone();
    let mut channels = ProcessLayout::builder();
    let enabled = channels.output::<bool>("enabled").unwrap();
    let pressure = channels.input::<f64>("pressure").unwrap();
    let demand = channels.input::<f64>("demand").unwrap();
    let mapping = ProcessMapping::builder(runtime.registry(), bindings.clone())
        .output(ENABLE, enabled)
        .input(PRESSURE, pressure)
        .build()
        .unwrap();
    let exchanges = Arc::new(AtomicUsize::new(0));
    let device_exchanges = exchanges.clone();
    let seen = Arc::new(AtomicUsize::new(0));
    let device_seen = seen.clone();
    let mut pressure_ticks = 0usize;
    let ticks = Arc::new(AtomicUsize::new(0));
    let device_ticks = ticks.clone();
    let ticks_for_status = ticks.clone();
    let violations = Arc::new(AtomicUsize::new(0));
    let observed_violations = violations.clone();
    let pressure_example = source.contains("M42");
    let bit_example = source.contains("M40");
    let mut first_enabled = true;
    let bus = VirtualBus::default()
        .with_channels(channels.build().unwrap())
        .with_device(move |outputs, inputs| {
            let on = enabled.get(outputs)?;
            if on {
                device_seen.store(1, Ordering::Release);
                pressure_ticks = (pressure_ticks + 1).min(8);
            } else {
                pressure_ticks = 0;
            }
            device_ticks.store(pressure_ticks, Ordering::Release);
            device_exchanges.fetch_add(1, Ordering::Release);
            demand.set(inputs, Sample::Value(1.))?;
            pressure.set(
                inputs,
                quality.map_or(Sample::Value(pressure_ticks as f64), |q| q.0),
            )
        })
        .with_observer(move |_, commands, _| {
            let tick = ticks.load(Ordering::Acquire);
            let x = commands[0];
            if pressure_example && tick == 0 && x.position > 10. + 1e-8 {
                observed_violations.fetch_add(1, Ordering::Relaxed);
            }
            if pressure_example
                && tick > 0
                && tick < 5
                && ((x.position - 10.).abs() > 1e-8
                    || x.velocity.abs() > 1e-8
                    || commands[1].position.abs() > 1e-8
                    || commands[1].velocity.abs() > 1e-8)
            {
                observed_violations.fetch_add(1, Ordering::Relaxed);
            }
            if bit_example && first_enabled && tick > 0 {
                first_enabled = false;
                // A registry-only write may first reach HAL during the next move.
                if x.position < 1. - 1e-8 {
                    observed_violations.fetch_add(1, Ordering::Relaxed);
                }
            }
        });
    let machine = Configuration {
        id: "executable-example".into(),
        axes: names
            .into_iter()
            .map(|id| Axis { id, initial: 0. })
            .collect(),
        limits: Limits {
            velocity: 100.,
            acceleration: 1000.,
            jerk: 10000.,
            cycle: Duration::from_millis(1),
        },
    };
    let stream = OperationStream::new(std::iter::once(MotionOperation::Planned(source.into())), 16);
    let cnc = Controller::builder(
        machine,
        bus,
        MotionConfig::stream(stream, |_| true).queue_capacity(1),
    )
    .dialect(move |_| Ok(runtime))
    .process_mapping(mapping)
    .build()
    .unwrap();
    assert!(!bindings.read::<bool>(ENABLE).unwrap().read().unwrap());
    cnc.start().unwrap();
    let deadline = Instant::now() + Duration::from_secs(40);
    loop {
        let state = cnc.registry().read("/cnc/execution").unwrap();
        if prepared.load(Ordering::Acquire) >= 1000 {
            cnc.try_shutdown().unwrap();
            panic!("Continue executed before subsequent G01 preparation");
        }
        if state == "completed" {
            break;
        }
        assert_ne!(state, "faulted", "instruction failed: {source}");
        if Instant::now() >= deadline {
            let position = cnc.registry().read("/motion/axes/X/actual");
            let y = cnc.registry().read("/motion/axes/Y/actual");
            let status = cnc.operation_status();
            let process = cnc.process_status();
            let count = prepared.load(Ordering::Acquire);
            let tick = ticks_for_status.load(Ordering::Acquire);
            cnc.try_shutdown().unwrap();
            panic!(
                "execution stalled: {state}, position {position:?}, Y {y:?}, status {status:?}, process {process:?}, prepared {count}, pressure ticks {tick}"
            );
        }
        thread::sleep(Duration::from_millis(1));
    }
    assert_eq!(
        cnc.registry().read("/motion/axes/X/actual").unwrap(),
        expected
    );
    if expected_enable {
        let deadline = Instant::now() + Duration::from_secs(2);
        while seen.load(Ordering::Acquire) == 0 {
            assert!(Instant::now() < deadline);
            thread::sleep(Duration::from_millis(1));
        }
    }
    if expected_enable {
        let status = cnc.process_status().unwrap();
        assert!(status.transmitted_at.is_some());
        assert_eq!(
            status.transmitted[0].1,
            boundless_cnc::ProcessValue::Digital(true)
        );
    }
    if pressure_example {
        assert_eq!(cnc.registry().read("/motion/axes/Y/actual").unwrap(), 30.);
        assert_eq!(prepared.load(Ordering::Acquire), 3);
    }
    if let Some((_, code)) = quality {
        assert_eq!(prepared.load(Ordering::Acquire), code);
    }
    if source.contains("M43") {
        assert_eq!(prepared.load(Ordering::Acquire), 204);
    }
    assert_eq!(violations.load(Ordering::Acquire), 0);
    assert!(exchanges.load(Ordering::Acquire) > 0);
    cnc.try_shutdown().unwrap();
}

/// A bit is published only when the program reaches M40.
#[test]
fn a_bit() {
    run("G90 G01 X1 F300\nM40\nG01 X2 F300", vec![], 2., true);
}

/// Continue prepares both later moves while the device raises pressure.
#[test]
fn b_pressure() {
    run(
        "G90\nG01 X10 F300\nM42 P5\nG01 X20 F300\nG01 Y30 F300",
        vec![],
        20.,
        true,
    );
}

/// Each barrier updates the reference consumed by the next prepared movement.
#[test]
fn c_reference() {
    run(
        "M43\nG8\nM43\nG8\nG01 X6 F300\nG01 X7 F300",
        vec![],
        7.,
        false,
    );
}

/// A proprietary G composes planned, reactive and traversal operations.
#[test]
fn d_compound() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let limit = AxisKinematicLimit::new(Some(10.), Some(100.), Some(100.), Some(1000.)).unwrap();
    let limits = AxisKinematicLimits::new(axes.clone(), [limit]).unwrap();
    let line = |a, b| {
        TraversalPath::Line(
            LinearPath::new(axes.position([a]).unwrap(), axes.position([b]).unwrap()).unwrap(),
        )
    };
    let config = TraversalConfig {
        periodic: None,
        channel: 1,
        max_duration: Duration::from_secs(2),
        max_advance_velocity: 2.,
        max_retract_velocity: 2.,
        return_velocity: 2.,
    };
    let moves = vec![
        MotionOperation::Planned("G90 G01 X1 F120".into()),
        MotionOperation::Reactive {
            path: line(1., 2.),
            limits: limits.clone(),
            channel: 1,
            max_advance_velocity: 2.,
            max_retract_velocity: 2.,
        },
        MotionOperation::Traversal {
            sequence: TraversalSequence {
                items: vec![TraversalItem {
                    path: line(2., 3.),
                    config,
                }],
            },
            limits,
        },
    ];
    run("G9\nG91 G01 X1 F300", moves, 3., false);
}
