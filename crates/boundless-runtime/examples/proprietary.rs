//! A complete proprietary dialect using only the public SDK and runtime.

use std::{sync::Arc, time::Duration};

use boundless_runtime::{InstructionContext, Limits, Runtime, run};
use boundless_sdk::{
    gcode::{Arguments, Dialect, Instruction, InstructionDefinition, InstructionError, Parameter},
    state::{Access, Component, StateDefinition},
};

const LEVEL: &str = "/recipe/level";

struct SetLevel(InstructionDefinition);

impl Instruction<InstructionContext> for SetLevel {
    /** Supply the parameter schema used by the resolver. */
    fn definition(&self) -> &InstructionDefinition {
        &self.0
    }

    /** Contribute a program value and request only its writer. */
    fn declare_states(&self, component: &mut Component) {
        component.declare(
            StateDefinition::new(LEVEL, 0.0_f64)
                .range(0.0, 100.0)
                .external_access(Access::ReadOnly),
        );
        component.require_write::<f64>(LEVEL);
    }

    /** Stage a recipe change without producing a physical output. */
    fn execute(
        &self,
        args: &Arguments,
        context: &mut InstructionContext,
    ) -> Result<(), InstructionError> {
        let level = args
            .decimal("P")
            .map_err(|error| InstructionError::new("recipe.level", error.to_string()))?;
        context.write(LEVEL, level)
    }
}

/** Select and authorize the dialect before compiling any source. */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut setup = Runtime::builder(&["X".into()], |_| {
        let definition = InstructionDefinition::builder("M42")
            .parameter(Parameter::decimal("P").required())
            .build()?;
        Dialect::builder("recipe")
            .instruction(SetLevel(definition))
            .build()
    })?;
    setup.allow_write("M42", LEVEL)?;
    let runtime = setup.link()?;
    let program = Arc::new(runtime.compile("M42 P12.5")?);
    let limits = Limits {
        velocity: 10.0,
        acceleration: 100.0,
        jerk: 1000.0,
        cycle: Duration::from_millis(1),
    };
    run(program, &[0.0], limits, |_| panic!("unexpected movement"))?;
    assert_eq!(runtime.external().read(LEVEL)?, 12.5);
    Ok(())
}
