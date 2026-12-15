use boundless_gcode::{
    Arguments, Dialect, Instruction, InstructionDefinition, InstructionError, Interpreter, Parser,
};
use boundless_sdk::prelude::*;
use boundless_standard::gcode::{G01, ProgrammableCoordinates};

#[derive(Default)]
struct Recorder {
    moves: Vec<Vec<f64>>,
}

struct ProprietaryG01 {
    definition: InstructionDefinition,
}

impl Instruction<Recorder> for ProprietaryG01 {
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
        context: &mut Recorder,
    ) -> Result<(), InstructionError> {
        let x = arguments.optional_decimal("X").map_err(|error| {
            InstructionError::new("example.argument", "invalid X").with_source(error)
        })?;
        let y = arguments.optional_decimal("Y").map_err(|error| {
            InstructionError::new("example.argument", "invalid Y").with_source(error)
        })?;
        context.moves.push(vec![x.unwrap_or(0.0), y.unwrap_or(0.0)]);
        Ok(())
    }
}

/**
 * Run the reused g01 definition example.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").linear("Y").build()?;
    let coordinates = ProgrammableCoordinates::from_axis_space(&axes)?;
    let standard = G01::new(coordinates)?;
    let definition = standard.definition().clone();

    let dialect = Dialect::<Recorder>::builder("proprietary")
        .instruction(ProprietaryG01 { definition })
        .build()?;
    let program = Parser::new().parse("G01 X10 Y20 F100")?;
    let mut recorder = Recorder::default();
    let mut interpreter = Interpreter::new(&dialect);
    interpreter.execute(&program, &mut recorder)?;
    println!("proprietary handler saw moves: {:?}", recorder.moves);
    Ok(())
}
