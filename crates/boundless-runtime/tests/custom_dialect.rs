use std::{sync::Arc, time::Duration};

use boundless_gcode::{
    Arguments, Dialect, Instruction, InstructionDefinition, InstructionError, Parameter,
    SchemaError,
};
use boundless_runtime::{InstructionContext, Limits, Runtime, run};
use boundless_sdk::state::{Access, Component, StateDefinition, StateLifetime};

const VALUE: &str = "/custom/value";
const SEEN: &str = "/other/seen";
const CONFIG: &str = "/custom/config";
const EXTRA: &str = "/custom/extra";

#[derive(Clone, Copy)]
enum Action {
    Set(i32),
    Observe,
    Increment,
    Undeclared,
    ReadOnlyWrite,
    AtomicInvalid,
    AtomicFailure,
    ReadStaged,
    CustomFeed,
    SetConfig,
    Missing,
    WrongType,
    Unauthorized,
    Dynamic(StateLifetime),
}

struct Handler {
    definition: InstructionDefinition,
    action: Action,
}

impl Handler {
    fn new(selector: &str, action: Action) -> Self {
        Self {
            definition: if matches!(action, Action::CustomFeed) {
                InstructionDefinition::builder(selector)
                    .parameter(Parameter::decimal("F").required())
                    .build()
                    .unwrap()
            } else {
                InstructionDefinition::builder(selector).build().unwrap()
            },
            action,
        }
    }
}

impl Instruction<InstructionContext> for Handler {
    fn definition(&self) -> &InstructionDefinition {
        &self.definition
    }

    fn declare_states(&self, component: &mut Component) {
        match self.action {
            Action::Set(_) => {
                component.declare(
                    StateDefinition::new(VALUE, 0_i32)
                        .shared()
                        .external_access(Access::ReadOnly),
                );
                component.declare(
                    StateDefinition::new(CONFIG, 7_i32)
                        .shared()
                        .lifetime(StateLifetime::Configuration)
                        .external_access(Access::ReadOnly),
                );
                component.declare(
                    StateDefinition::new(SEEN, 0_i32)
                        .shared()
                        .external_access(Access::ReadOnly),
                );
                component.declare(
                    StateDefinition::new(EXTRA, 0_i32)
                        .shared()
                        .range(0, 10)
                        .external_access(Access::ReadOnly),
                );
                component.require_write::<i32>(VALUE);
            }
            Action::Observe => {
                component.require_read::<i32>(VALUE);
                component.require_read::<i32>(CONFIG);
                component.require_write::<i32>(SEEN);
            }
            Action::Increment => {
                component.declare(
                    StateDefinition::new(VALUE, 0_i32)
                        .shared()
                        .external_access(Access::ReadOnly),
                );
                component.require_read_write::<i32>(VALUE);
            }
            Action::Undeclared => {}
            Action::ReadOnlyWrite => component.require_read::<i32>(VALUE),
            Action::AtomicInvalid | Action::AtomicFailure => {
                component.require_write::<i32>(VALUE);
                component.require_write::<i32>(EXTRA);
            }
            Action::ReadStaged => component.require_read_write::<i32>(VALUE),
            Action::CustomFeed => component.require_write::<i32>(SEEN),
            Action::SetConfig => component.require_write::<i32>(CONFIG),
            Action::Missing => component.require_read::<i32>("/absent/value"),
            Action::WrongType => component.require_read::<bool>(VALUE),
            Action::Unauthorized => component.require_write::<i32>(VALUE),
            Action::Dynamic(lifetime) => {
                if lifetime == StateLifetime::ProcessInput {
                    component
                        .declare(StateDefinition::<i32>::uninitialized(VALUE).lifetime(lifetime));
                } else {
                    component.declare(StateDefinition::new(VALUE, 0_i32).lifetime(lifetime));
                }
                component.require_read::<i32>(VALUE);
            }
        }
    }

    fn execute(
        &self,
        args: &Arguments,
        ctx: &mut InstructionContext,
    ) -> Result<(), InstructionError> {
        match self.action {
            Action::Set(value) => ctx.write(VALUE, value)?,
            Action::Observe => {
                let value = ctx.read::<i32>(VALUE)?;
                let config = ctx.read::<i32>(CONFIG)?;
                ctx.write(SEEN, value + config)?;
            }
            Action::Increment => {
                let value = ctx.read::<i32>(VALUE)?;
                ctx.write(VALUE, value + 1)?;
            }
            Action::Undeclared => {
                let _ = ctx.read::<i32>(VALUE);
            }
            Action::ReadOnlyWrite => {
                let _ = ctx.write(VALUE, 99_i32);
            }
            Action::AtomicInvalid => {
                ctx.write(VALUE, 42_i32)?;
                let _ = ctx.write(EXTRA, 11_i32);
            }
            Action::AtomicFailure => {
                ctx.write(VALUE, 42_i32)?;
                ctx.write(EXTRA, 5_i32)?;
                return Err(InstructionError::new(
                    "custom.failure",
                    "deliberate failure",
                ));
            }
            Action::SetConfig => ctx.write(CONFIG, 12_i32)?,
            Action::CustomFeed => {
                let feed = args
                    .decimal("F")
                    .map_err(|error| InstructionError::new("custom.argument", error.to_string()))?;
                ctx.write(SEEN, feed as i32)?;
            }
            Action::Missing | Action::WrongType | Action::Unauthorized | Action::Dynamic(_) => {
                unreachable!()
            }
            Action::ReadStaged => {
                let before = ctx.read::<i32>(VALUE)?;
                ctx.write(VALUE, before + 1)?;
                assert_eq!(ctx.read::<i32>(VALUE)?, before);
            }
        }
        Ok(())
    }
}

fn dialect() -> Result<Dialect<InstructionContext>, SchemaError> {
    Dialect::builder("proprietary")
        .instruction(Handler::new("M1", Action::Set(3)))
        .instruction(Handler::new("M2", Action::Observe))
        .instruction(Handler::new("G7", Action::Increment))
        .instruction(Handler::new("M3", Action::Undeclared))
        .instruction(Handler::new("M4", Action::ReadOnlyWrite))
        .instruction(Handler::new("M5", Action::AtomicInvalid))
        .instruction(Handler::new("M6", Action::AtomicFailure))
        .instruction(Handler::new("M7", Action::ReadStaged))
        .instruction(Handler::new("M8", Action::CustomFeed))
        .instruction(Handler::new("M9", Action::SetConfig))
        .build()
}

fn runtime() -> Runtime {
    let mut builder = Runtime::builder(&["X".to_owned()], |_| dialect()).unwrap();
    builder.allow_write("M1", VALUE).unwrap();
    builder.allow_read("M2", VALUE).unwrap();
    builder.allow_read("M2", CONFIG).unwrap();
    builder.allow_write("M2", SEEN).unwrap();
    builder.allow_read("G7", VALUE).unwrap();
    builder.allow_write("G7", VALUE).unwrap();
    builder.allow_read("M4", VALUE).unwrap();
    for selector in ["M5", "M6"] {
        builder.allow_write(selector, VALUE).unwrap();
        builder.allow_write(selector, EXTRA).unwrap();
    }
    builder.allow_write("M9", CONFIG).unwrap();
    builder.allow_write("M8", SEEN).unwrap();
    builder.allow_read("M7", VALUE).unwrap();
    builder.allow_write("M7", VALUE).unwrap();
    builder.link().unwrap()
}

fn limits() -> Limits {
    Limits {
        velocity: 10.0,
        acceleration: 20.0,
        jerk: 100.0,
        cycle: Duration::from_millis(1),
    }
}

fn execute(runtime: &Runtime, source: &str) -> Result<(), boundless_runtime::RuntimeError> {
    let program = Arc::new(runtime.compile(source).unwrap());
    run(program, &[0.0], limits(), |_| true)
}

#[test]
fn shared_state_and_independent_runs() {
    let runtime = runtime();
    let program = Arc::new(runtime.compile("M1\nG7\nM2\nM7\nM2").unwrap());
    for _ in 0..2 {
        run(Arc::clone(&program), &[0.0], limits(), |_| true).unwrap();
        assert_eq!(runtime.external().read(VALUE).unwrap(), 5);
        assert_eq!(runtime.external().read(SEEN).unwrap(), 12);
    }
    execute(&runtime, "M2").unwrap();
    assert_eq!(runtime.external().read(VALUE).unwrap(), 0);
    assert_eq!(runtime.external().read(SEEN).unwrap(), 7);
    execute(&runtime, "M9").unwrap();
    execute(&runtime, "M2").unwrap();
    assert_eq!(runtime.external().read(CONFIG).unwrap(), 12);
    assert_eq!(runtime.external().read(SEEN).unwrap(), 12);
}

#[test]
fn undeclared_and_read_only_access_poison_invocation() {
    for selector in ["M3", "M4"] {
        let runtime = runtime();
        assert!(execute(&runtime, selector).is_err());
        assert_eq!(runtime.external().read(VALUE).unwrap(), 0);
    }
}

#[test]
fn failed_invocations_do_not_publish_any_staged_write() {
    for selector in ["M5", "M6"] {
        let runtime = runtime();
        assert!(execute(&runtime, &format!("M1\n{selector}")).is_err());
        assert_eq!(runtime.external().read(VALUE).unwrap(), 3);
        assert_eq!(runtime.external().read(EXTRA).unwrap(), 0);
    }
}

#[test]
fn linking_checks_all_handlers_and_requires_explicit_grants() {
    assert!(Runtime::new(&["X".to_owned()], |_| dialect()).is_err());
    let mut builder = Runtime::builder(&["X".to_owned()], |_| {
        Dialect::builder("missing")
            .instruction(Handler::new("G7", Action::ReadStaged))
            .build()
    })
    .unwrap();
    builder.allow_read("G7", VALUE).unwrap();
    builder.allow_write("G7", VALUE).unwrap();
    assert!(builder.link().is_err());
}

#[test]
fn duplicate_registration_requires_explicit_replacement() {
    let duplicate = Dialect::builder("duplicate")
        .instruction(Handler::new("M1", Action::Set(1)))
        .instruction(Handler::new("M1", Action::Set(9)))
        .build();
    assert!(matches!(duplicate, Err(SchemaError::DuplicateSelector(_))));
    let mut builder = Runtime::builder(&["X".to_owned()], |_| {
        Dialect::builder("base")
            .instruction(Handler::new("M1", Action::Set(1)))
            .build()?
            .into_builder()
            .replace(Handler::new("M1", Action::Set(9)))
            .build()
    })
    .unwrap();
    builder.allow_write("M1", VALUE).unwrap();
    let runtime = builder.link().unwrap();
    execute(&runtime, "M1").unwrap();
    assert_eq!(runtime.external().read(VALUE).unwrap(), 9);
}

#[test]
fn proprietary_feed_can_be_negative() {
    let runtime = runtime();
    execute(&runtime, "M8 F-2").unwrap();
    assert_eq!(runtime.external().read(SEEN).unwrap(), -2);
}

#[test]
fn linking_rejects_missing_mistyped_and_ungranted_dependencies() {
    for action in [Action::Missing, Action::WrongType, Action::Unauthorized] {
        let mut builder = Runtime::builder(&["X".to_owned()], |_| {
            Dialect::builder("invalid")
                .instruction(Handler::new("M1", Action::Set(1)))
                .instruction(Handler::new("M2", action))
                .build()
        })
        .unwrap();
        builder.allow_write("M1", VALUE).unwrap();
        if matches!(action, Action::WrongType) {
            builder.allow_read("M2", VALUE).unwrap();
        }
        use boundless_runtime::SetupError::State;
        use boundless_sdk::state::Error;
        assert!(matches!(
            (action, builder.link()),
            (Action::Missing, Err(State(Error::MissingDependency(_))))
                | (Action::WrongType, Err(State(Error::TypeMismatch(_))))
                | (Action::Unauthorized, Err(State(Error::AccessDenied(_))))
        ));
    }
}

#[test]
fn controlled_execution_preserves_state_at_a_gate() {
    let runtime = runtime();
    let source = format!("M1\n{}", "G7\n".repeat(300));
    let program = Arc::new(runtime.compile(&source).unwrap());
    let view = runtime.external();
    let mut held = false;
    boundless_runtime::run_controlled(
        program,
        &[0.0],
        limits(),
        || {
            let value = view.read(VALUE).unwrap().as_i64().unwrap();
            if value > 0 && value < 303 && !held {
                // A feed hold keeps the producer inside this gate until resumed.
                assert_eq!(view.read(VALUE).unwrap(), value);
                held = true;
            }
            true
        },
        |_| true,
    )
    .unwrap();
    assert!(held);
    assert_eq!(view.read(VALUE).unwrap(), 303);
}

#[test]
fn preparation_rejects_dynamic_state_dependencies() {
    for lifetime in [StateLifetime::Runtime, StateLifetime::ProcessInput] {
        let mut builder = Runtime::builder(&["X".to_owned()], |_| {
            Dialect::builder("dynamic")
                .instruction(Handler::new("M1", Action::Dynamic(lifetime)))
                .build()
        })
        .unwrap();
        builder.allow_read("M1", VALUE).unwrap();
        assert!(matches!(
            builder.link(),
            Err(boundless_runtime::SetupError::DynamicState(_))
        ));
    }
}

/**
 * A provider's identity and shared defaults are checked before any run.
 */
#[test]
fn application_providers_must_agree_and_belong_to_this_machine() {
    use boundless_runtime::SetupError::State;
    use boundless_sdk::state::Error;
    let build = || {
        Runtime::builder(&["X".to_owned()], |_| {
            Dialect::builder("owner")
                .instruction(Handler::new("M1", Action::Set(2)))
                .build()
        })
        .unwrap()
    };
    let mut setup = build();
    let mut provider = Component::default();
    provider.declare(
        StateDefinition::new(VALUE, 1_i32)
            .shared()
            .external_access(Access::ReadOnly),
    );
    setup.add_component(&setup.authority(), provider);
    setup.allow_write("M1", VALUE).unwrap();
    assert!(matches!(
        setup.link(),
        Err(State(Error::ConflictingDeclaration(_)))
    ));
    let mut setup = build();
    setup.add_component(&build().authority(), Component::default());
    setup.allow_write("M1", VALUE).unwrap();
    assert!(matches!(setup.link(), Err(State(Error::ForeignHandle))));
}

/**
 * Program values survive chunk and settlement boundaries and reset for
 * the next independent producer after release.
 */
#[test]
fn session_owns_program_state_across_drains() {
    let runtime = runtime();
    let mut session = boundless_runtime::PlanningSession::new();
    for chunks in [vec!["M1", "G7"], vec!["M2"]] {
        session
            .run(
                &runtime,
                chunks.into_iter().map(String::from),
                &[0.0],
                limits(),
                || true,
                |_| true,
            )
            .unwrap();
    }
    assert_eq!(runtime.external().read(SEEN).unwrap(), 11);
    assert!(matches!(
        execute(&runtime, "M2"),
        Err(boundless_runtime::RuntimeError::Busy)
    ));
    drop(session);
    execute(&runtime, "M2").unwrap();
    assert_eq!(runtime.external().read(SEEN).unwrap(), 7);
}
