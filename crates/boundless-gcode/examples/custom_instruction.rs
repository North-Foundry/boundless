use boundless_gcode::{
    Arguments, Dialect, Instruction, InstructionDefinition, InstructionError, Interpreter,
    Parameter, Parser,
};

#[derive(Default)]
struct Machine {
    events: Vec<String>,
}

struct M36 {
    definition: InstructionDefinition,
}

impl Instruction<Machine> for M36 {
    /**
     * Borrow the declarative instruction metadata.
     */
    fn definition(&self) -> &InstructionDefinition {
        &self.definition
    }

    /**
     * Execute the instruction against the supplied context.
     */
    fn execute(
        &self,
        arguments: &Arguments,
        _context: &mut Machine,
    ) -> Result<(), InstructionError> {
        let event = arguments.integer("E").map_err(|error| {
            InstructionError::new("custom.invalid_e", "invalid E argument").with_source(error)
        })?;
        println!("M36 selected event {event}");
        Ok(())
    }
}

struct SA {
    definition: InstructionDefinition,
}

impl Instruction<Machine> for SA {
    /**
     * Borrow the declarative instruction metadata.
     */
    fn definition(&self) -> &InstructionDefinition {
        &self.definition
    }

    /**
     * Execute the instruction against the supplied context.
     */
    fn execute(
        &self,
        arguments: &Arguments,
        context: &mut Machine,
    ) -> Result<(), InstructionError> {
        let index = arguments.inline_integer().map_err(|error| {
            InstructionError::new("custom.invalid_sa", "invalid SA argument").with_source(error)
        })?;
        context.events.push(format!("SA{index}"));
        Ok(())
    }
}

/**
 * Run the custom instruction example.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let dialect = Dialect::<Machine>::builder("custom-edm")
        .instruction(M36 {
            definition: InstructionDefinition::builder("M36")
                .description("select a generator event")
                .parameter(Parameter::integer("E").required())
                .build()?,
        })
        .instruction(SA {
            definition: InstructionDefinition::address("SA")
                .description("select an address argument")
                .inline_integer()
                .build()?,
        })
        .build()?;
    let program = Parser::new().parse("M36 E101\nSA12")?;
    let mut interpreter = Interpreter::new(&dialect);
    let mut machine = Machine::default();
    let report = interpreter.execute(&program, &mut machine)?;
    println!(
        "executed {} blocks and {} instructions; events: {:?}",
        report.blocks_executed(),
        report.instructions_executed(),
        machine.events
    );
    Ok(())
}
