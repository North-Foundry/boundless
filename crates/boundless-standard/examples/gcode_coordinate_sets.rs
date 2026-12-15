use boundless_sdk::prelude::*;
use boundless_standard::gcode::{G01, ProgrammableCoordinates};

/**
 * Print G01 parameter addresses for one configuration.
 */
fn show(name: &str, axes: AxisSpace) -> Result<(), Box<dyn std::error::Error>> {
    let coordinates = ProgrammableCoordinates::from_axis_space(&axes)?;
    let g01 = G01::new(coordinates)?;
    let addresses: Vec<&str> = g01
        .definition()
        .parameters()
        .iter()
        .map(|parameter| parameter.address().as_str())
        .collect();
    println!("{name}: {addresses:?}");
    Ok(())
}

/**
 * Run the coordinate sets example.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    show(
        "XYZ",
        AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .linear("Z")
            .build()?,
    )?;
    show(
        "XYZC",
        AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .linear("Z")
            .rotary("C")
            .build()?,
    )?;
    show(
        "XYZAC",
        AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .linear("Z")
            .rotary("A")
            .rotary("C")
            .build()?,
    )?;
    show(
        "XYUV",
        AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .linear("U")
            .linear("V")
            .build()?,
    )?;
    show(
        "custom",
        AxisSpace::builder()
            .linear("AXISX")
            .linear("AXISY")
            .rotary("ROTARY")
            .build()?,
    )?;
    Ok(())
}
