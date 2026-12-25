//! Exercise explicit CNC dialects through the public controller and HAL APIs.

use boundless_cnc::{
    Axis, AxisOwnership, Configuration, Controller, Error, Limits, Mode, MotionConfig,
};
use boundless_primitives::VirtualBus;
use boundless_runtime::{InstructionContext, Runtime};
use boundless_sdk::{
    AxisSpace, AxisTarget, FeedRate, MotionOperation,
    gcode::{
        Arguments, Dialect, Instruction, InstructionDefinition, InstructionError, Parameter,
        SchemaError,
    },
    motion_context::MotionContext,
};
use boundless_standard::dialects::standard;
use std::{
    thread,
    time::{Duration, Instant},
};

/** An application-specific absolute linear move with its own address and feed. */
struct CustomMove(InstructionDefinition);

impl CustomMove {
    /** Build the instruction's schema. */
    fn new() -> Result<Self, SchemaError> {
        Ok(Self(
            InstructionDefinition::builder("G7")
                .parameter(Parameter::decimal("X").required())
                .build()?,
        ))
    }
}

impl Instruction<InstructionContext> for CustomMove {
    /** Return the custom selector and parameter definition. */
    fn definition(&self) -> &InstructionDefinition {
        &self.0
    }

    /** Plan a move to twice the provided coordinate at a fixed feed. */
    fn execute(
        &self,
        arguments: &Arguments,
        context: &mut InstructionContext,
    ) -> Result<(), InstructionError> {
        let x = arguments
            .decimal("X")
            .map_err(|error| InstructionError::new("custom.argument", error.to_string()))?;
        let target = context
            .resolve_targets(&[AxisTarget::new("X", 2. * x)])
            .map_err(|error| InstructionError::new("custom.target", error.to_string()))?;
        let feed = FeedRate::new(600., context.feed_unit())
            .map_err(|error| InstructionError::new("custom.feed", error.to_string()))?;
        context
            .submit_linear(target, feed)
            .map_err(|error| InstructionError::new("custom.motion", error.to_string()))
    }
}

/** Construct a dialect without any conventional instructions. */
fn custom(_: &AxisSpace) -> Result<Dialect<InstructionContext>, SchemaError> {
    Dialect::builder("custom")
        .instruction(CustomMove::new()?)
        .build()
}

/** A short, one-axis VirtualBus configuration. */
fn machine() -> Configuration {
    Configuration {
        id: "dialect-test".into(),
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
    }
}

/** Wait for the settled endpoint and fail on an execution fault. */
fn completed_at(cnc: &Controller, expected: f64) {
    let deadline = Instant::now() + Duration::from_secs(5);
    let registry = cnc.registry();
    loop {
        let state = registry.read("/cnc/execution").unwrap();
        if state == "completed" {
            break;
        }
        assert_ne!(state, "faulted");
        assert!(Instant::now() < deadline, "execution timed out: {state}");
        thread::sleep(Duration::from_millis(1));
    }
    assert_eq!(registry.read("/motion/axes/X/actual").unwrap(), expected);
}

/** Both conventional buffers execute with explicit standard dialect selection. */
#[test]
fn standard_auto_and_mdi() {
    let cnc = Controller::builder(machine(), VirtualBus::default(), MotionConfig::default())
        .dialect(|names| Runtime::new(names, standard))
        .build()
        .unwrap();
    let auto = cnc
        .compile("G90 G01 X1 F600\nG91 G01 X2\nG90 G01 X4".into())
        .unwrap();
    cnc.download_auto("user/standard.bl".into(), auto).unwrap();
    cnc.mode(Mode::Auto).unwrap();
    cnc.play().unwrap();
    completed_at(&cnc, 4.);
    let mdi = cnc.compile("G91 G01 X-1 F600".into()).unwrap();
    cnc.download_mdi(mdi).unwrap();
    cnc.mode(Mode::Mdi).unwrap();
    cnc.play().unwrap();
    completed_at(&cnc, 3.);
    cnc.try_shutdown().unwrap();
}

/** A proprietary dialect selects its own behavior and cannot accept a foreign snapshot. */
#[test]
fn custom_controller_and_foreign_snapshots() {
    let custom_cnc = Controller::builder(machine(), VirtualBus::default(), MotionConfig::default())
        .dialect(|names| Runtime::new(names, custom))
        .build()
        .unwrap();
    let standard_cnc =
        Controller::builder(machine(), VirtualBus::default(), MotionConfig::default())
            .dialect(|names| Runtime::new(names, standard))
            .build()
            .unwrap();
    assert_eq!(
        custom_cnc.compile("G90".into()).err().unwrap().code,
        "gcode.unknown_instruction"
    );
    assert_eq!(
        standard_cnc.compile("G7 X1".into()).err().unwrap().code,
        "gcode.unknown_instruction"
    );
    assert!(matches!(
        custom_cnc.download_auto(
            "user/foreign.bl".into(),
            standard_cnc.compile("G90 G01 X1 F600".into()).unwrap()
        ),
        Err(Error::Configuration)
    ));
    assert!(matches!(
        standard_cnc.download_mdi(custom_cnc.compile("G7 X1".into()).unwrap()),
        Err(Error::Configuration)
    ));

    let clone = custom_cnc.clone();
    let auto = custom_cnc.compile("G7 X2".into()).unwrap();
    clone.download_auto("user/custom.bl".into(), auto).unwrap();
    custom_cnc.mode(Mode::Auto).unwrap();
    custom_cnc.play().unwrap();
    completed_at(&custom_cnc, 4.);
    clone
        .download_mdi(custom_cnc.compile("G7 X1".into()).unwrap())
        .unwrap();
    custom_cnc.mode(Mode::Mdi).unwrap();
    custom_cnc.play().unwrap();
    completed_at(&custom_cnc, 2.);
    custom_cnc.try_shutdown().unwrap();
    standard_cnc.try_shutdown().unwrap();
}

/** Finite mixed preparation also uses the chosen custom dialect. */
#[test]
fn custom_planned_operations() {
    let motion = MotionConfig::operations(
        vec![
            MotionOperation::Planned("G7 X1".into()),
            MotionOperation::Planned("G7 X2".into()),
        ],
        |_| true,
    );
    let cnc = Controller::builder(machine(), VirtualBus::default(), motion)
        .dialect(|names| Runtime::new(names, custom))
        .build()
        .unwrap();
    cnc.start().unwrap();
    completed_at(&cnc, 4.);
    cnc.try_shutdown().unwrap();
}

/** Missing dialects are rejected before programmable motion can start. */
#[test]
fn planned_motion_requires_dialect() {
    let mut composite = machine();
    composite.axes.push(Axis {
        id: "Y".into(),
        initial: 0.,
    });
    assert!(matches!(
        Controller::builder(
            composite,
            VirtualBus::default(),
            MotionConfig::composite(AxisOwnership::new(2, &[0]).unwrap(), 1, |_, _| true)
        )
        .build(),
        Err(Error::Configuration)
    ));
    for motion in [
        MotionConfig::default(),
        MotionConfig::operations(vec![MotionOperation::Planned("G7 X1".into())], |_| true),
    ] {
        assert!(matches!(
            Controller::builder(machine(), VirtualBus::default(), motion).build(),
            Err(Error::Configuration)
        ));
    }
}

/** Validate the entire machine even when the programmable axes are a subset or absent. */
#[test]
fn validates_axes_and_runtime_configuration_at_startup() {
    for invalid in ["x", "", "bad1"] {
        let mut machine = machine();
        machine.axes.push(Axis {
            id: invalid.into(),
            initial: 0.,
        });
        assert!(matches!(
            Controller::builder(
                machine,
                VirtualBus::default(),
                MotionConfig::Reactive { axis: 0 }
            )
            .build(),
            Err(Error::Configuration)
        ));
    }
    assert!(matches!(
        Controller::builder(machine(), VirtualBus::default(), MotionConfig::default())
            .dialect(|_| Runtime::new(&["Y".into()], standard))
            .build(),
        Err(Error::Configuration)
    ));
    assert!(matches!(
        Controller::builder(machine(), VirtualBus::default(), MotionConfig::default())
            .dialect(|_| Runtime::new(&[], standard))
            .build(),
        Err(Error::Dialect(_))
    ));
}
