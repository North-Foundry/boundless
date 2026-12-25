use boundless_gcode::{Parser, ResolveErrorKind, SchemaError};
use boundless_sdk::prelude::*;
use boundless_standard::{
    dialects::{standard, standard_with_coordinates},
    gcode::{CoordinateError, G01, ProgrammableCoordinates, ProgrammedMotion},
};

type Dialect = boundless_gcode::Dialect<ProgrammedMotion<'static>>;

/**
 * Build the XYZ axis space.
 */
fn xyz() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap()
}

/**
 * Build the XYZC axis space.
 */
fn xyzc() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .rotary("C")
        .build()
        .unwrap()
}

/**
 * Build the XYZAC axis space.
 */
fn xyzac() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .rotary("A")
        .rotary("C")
        .build()
        .unwrap()
}

/**
 * Build the XYUV axis space.
 */
fn xyuv() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("U")
        .linear("V")
        .build()
        .unwrap()
}

/**
 * Build the multi-letter custom axis space.
 */
fn custom() -> AxisSpace {
    AxisSpace::builder()
        .linear("AXISX")
        .linear("AXISY")
        .rotary("ROTARY")
        .build()
        .unwrap()
}

/**
 * Build a standard dialect over the supplied axis space.
 */
fn dialect_for(space: &AxisSpace) -> Dialect {
    standard(space).unwrap()
}

/**
 * Collect G01 parameter addresses in declaration order.
 */
fn parameter_addresses(dialect: &Dialect) -> Vec<String> {
    dialect
        .definition_for_code("G01")
        .unwrap()
        .parameters()
        .iter()
        .map(|parameter| parameter.address().as_str().to_owned())
        .collect()
}

/**
 * Verifies G01 schema tracks each machine configuration.
 */
#[test]
fn g01_schema_tracks_each_machine_configuration() {
    assert_eq!(
        parameter_addresses(&dialect_for(&xyz())),
        ["X", "Y", "Z", "F"]
    );
    assert_eq!(
        parameter_addresses(&dialect_for(&xyzc())),
        ["X", "Y", "Z", "C", "F"]
    );
    assert_eq!(
        parameter_addresses(&dialect_for(&xyzac())),
        ["X", "Y", "Z", "A", "C", "F"]
    );
    assert_eq!(
        parameter_addresses(&dialect_for(&xyuv())),
        ["X", "Y", "U", "V", "F"]
    );
    assert_eq!(
        parameter_addresses(&dialect_for(&custom())),
        ["AXISX", "AXISY", "ROTARY", "F"]
    );
    let xyzc_dialect = dialect_for(&xyzc());
    let group = xyzc_dialect
        .definition_for_code("G01")
        .unwrap()
        .parameter_groups()
        .first()
        .unwrap();
    assert_eq!(group.id().as_str(), "coordinates");
    assert_eq!(group.addresses().len(), 4);
}

/**
 * Verifies custom multi-letter coordinates resolve through one G01 implementation.
 */
#[test]
fn custom_multi_letter_coordinates_resolve_through_one_g01_implementation() {
    let dialect = dialect_for(&custom());
    let program = Parser::new()
        .parse("G01 AXISX10 AXISY5 ROTARY90 F100")
        .unwrap();
    let resolved = dialect
        .resolve_block(&program.blocks()[0], dialect.initial_state())
        .unwrap();
    let arguments = resolved.instructions()[0].arguments();
    assert_eq!(arguments.decimal("AXISX").unwrap(), 10.0);
    assert_eq!(arguments.decimal("AXISY").unwrap(), 5.0);
    assert_eq!(arguments.decimal("ROTARY").unwrap(), 90.0);
    assert_eq!(arguments.decimal("F").unwrap(), 100.0);
}

/**
 * Verifies unknown coordinates are rejected by resolution.
 */
#[test]
fn unknown_coordinates_are_rejected_by_resolution() {
    let dialect = dialect_for(&xyz());
    let program = Parser::new().parse("G01 X10 W5").unwrap();
    let error = dialect
        .resolve_block(&program.blocks()[0], dialect.initial_state())
        .unwrap_err();
    assert!(matches!(
        error.kind(),
        ResolveErrorKind::UnknownParameter { .. }
    ));
}

/**
 * Verifies conflicting coordinate addresses are rejected.
 */
#[test]
fn conflicting_coordinate_addresses_are_rejected() {
    let space = xyz();
    let error = ProgrammableCoordinates::builder(space.clone())
        .coordinate_with_address("X", "X")
        .coordinate_with_address("Y", "X")
        .build()
        .unwrap_err();
    assert!(matches!(error, CoordinateError::DuplicateAddress(_)));

    let error = ProgrammableCoordinates::builder(space.clone())
        .coordinate_with_address("Y", "F")
        .build()
        .unwrap();
    let error = G01::new(error).unwrap_err();
    assert!(matches!(error, SchemaError::DuplicateParameter { .. }));

    let error = ProgrammableCoordinates::builder(space)
        .coordinate_with_address("Y", "G")
        .build()
        .unwrap();
    let error = G01::new(error).unwrap_err();
    assert!(matches!(
        error,
        SchemaError::ParameterConflictsWithSelector { .. }
    ));
}

/**
 * Verifies coordinate builder rejects unknown and duplicate axes.
 */
#[test]
fn coordinate_builder_rejects_unknown_and_duplicate_axes() {
    let space = xyz();
    let error = ProgrammableCoordinates::builder(space.clone())
        .coordinate("Q")
        .build()
        .unwrap_err();
    assert!(matches!(error, CoordinateError::UnknownAxis(_)));

    let error = ProgrammableCoordinates::builder(space)
        .coordinate("X")
        .coordinate_with_address("X", "A")
        .build()
        .unwrap_err();
    assert!(matches!(error, CoordinateError::DuplicateAxis(_)));
}

/**
 * Verifies same G01 type accepts every configuration.
 */
#[test]
fn same_g01_type_accepts_every_configuration() {
    for space in [xyz(), xyzc(), xyzac(), xyuv(), custom()] {
        let coordinates = ProgrammableCoordinates::from_axis_space(&space).unwrap();
        let instruction = G01::new(coordinates).unwrap();
        assert_eq!(
            instruction.definition().parameters().len(),
            space.dimension() + 1
        );
    }
}

/**
 * Reject machine axes whose names cannot define unique G-code addresses.
 */
#[test]
fn standard_rejects_colliding_axis_addresses() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("x")
        .build()
        .unwrap();
    assert!(matches!(
        standard::<ProgrammedMotion<'static>>(&axes),
        Err(SchemaError::InvalidCoordinates)
    ));
}

/**
 * An explicit mapping can expose a subset of axes using custom addresses.
 */
#[test]
fn standard_with_coordinates_uses_the_supplied_mapping() {
    let coordinates = ProgrammableCoordinates::builder(xyz())
        .coordinate_with_address("X", "SLIDE")
        .coordinate("Z")
        .build()
        .unwrap();
    let dialect = standard_with_coordinates(coordinates).unwrap();
    assert_eq!(parameter_addresses(&dialect), ["SLIDE", "Z", "F"]);
}
