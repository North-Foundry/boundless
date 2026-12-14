use boundless_gcode::Parser;

/**
 * Run the parse program example.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let source = r#"; Parse without selecting a dialect
G0001 X10.50 Y-.5 (rapid-looking word)
ABC123 SA12 ; unknown instructions are still syntax
G38.20 Z-10
"#;
    let program = Parser::new().parse(source)?;
    for (index, block) in program.blocks().iter().enumerate() {
        println!("block {index} at line {}", block.span().line());
        for word in block.words() {
            println!(
                "  {} {} (normalized {})",
                word.address(),
                word.value().raw(),
                word.value().canonical()
            );
        }
    }

    match Parser::new().parse("G01 X10 (unterminated") {
        Ok(_) => println!("unexpected success"),
        Err(error) => println!("recoverable parse error at {}: {}", error.span(), error),
    }
    Ok(())
}
