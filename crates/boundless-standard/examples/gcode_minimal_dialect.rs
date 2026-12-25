use boundless_sdk::prelude::*;
use boundless_standard::{dialects::standard, gcode::ProgrammedMotion};

/**
 * Run the minimal dialect example.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()?;
    let dialect = standard::<ProgrammedMotion<'static>>(&axes)?;

    println!("dialect: {}", dialect.name());
    for definition in dialect.definitions() {
        println!(
            "{} ({} parameters)",
            definition.selector(),
            definition.parameters().len()
        );
    }
    println!(
        "initial distance mode: {:?}",
        dialect.initial_state().active_by_name("distance")
    );
    Ok(())
}
