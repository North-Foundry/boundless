use boundless_core::{AxisConfig, AxisError, AxisKind, AxisSpace, AxisUnit};

/**
 * Build axis spaces of common and arbitrary runtime dimensions.
 */
#[test]
fn supports_one_two_three_and_more_dimensions() {
    for names in [
        vec!["A"],
        vec!["X", "Y"],
        vec!["X", "Y", "Z"],
        vec!["X", "Y", "Z", "C", "Q"],
    ] {
        let space = names
            .into_iter()
            .fold(AxisSpace::builder(), |builder, name| builder.linear(name))
            .build()
            .unwrap();
        assert_eq!(space.dimension(), space.axes().len());
    }
}

/**
 * Retain mixed declarations, default units, custom units, and ordering.
 */
#[test]
fn retains_mixed_kinds_units_and_order() {
    let space = AxisSpace::builder()
        .linear("X")
        .rotary("C")
        .generic("pressure", "kPa")
        .build()
        .unwrap();
    assert_eq!(space.axes()[0].kind(), AxisKind::Linear);
    assert_eq!(space.axes()[0].unit(), &AxisUnit::Millimeters);
    assert_eq!(space.axes()[1].kind(), AxisKind::Rotary);
    assert_eq!(space.axes()[1].unit(), &AxisUnit::Degrees);
    assert_eq!(space.axes()[2].kind(), AxisKind::Generic);
    assert_eq!(space.axes()[2].unit(), &AxisUnit::Custom("kPa".into()));
    assert_eq!(
        format!("{} {}", AxisKind::Rotary, AxisUnit::Degrees),
        "rotary deg"
    );
}

/**
 * Reject invalid names and duplicates while accepting CSV-escapable
 * punctuation in human-readable names.
 */
#[test]
fn validates_names_and_allows_punctuation() {
    assert_eq!(
        AxisSpace::builder().linear("X").linear("X").build(),
        Err(AxisError::DuplicateAxisName("X".into()))
    );
    assert_eq!(
        AxisSpace::builder().linear("").build(),
        Err(AxisError::InvalidAxisName)
    );
    assert_eq!(
        AxisSpace::builder().linear(" X").build(),
        Err(AxisError::InvalidAxisName)
    );
    assert_eq!(
        AxisSpace::builder().linear("X\nY").build(),
        Err(AxisError::InvalidAxisName)
    );
    let space = AxisSpace::builder()
        .linear("axis, \"one\"")
        .build()
        .unwrap();
    assert_eq!(space.axes()[0].name(), "axis, \"one\"");
}

/**
 * Resolve exact case-sensitive names to deterministic identifiers and
 * declarations.
 */
#[test]
fn resolves_names_and_ids() {
    let space = AxisSpace::builder()
        .linear("X")
        .rotary("C")
        .build()
        .unwrap();
    let id = space.axis_id("C").unwrap();
    assert_eq!(id.index(), 1);
    assert_eq!(space.axis(id).unwrap().name(), "C");
    assert_eq!(space.axis_id("c"), Err(AxisError::UnknownAxis("c".into())));
    assert_eq!(space.axis_id("Q"), Err(AxisError::UnknownAxis("Q".into())));
}

/**
 * Compare the complete ordered declarations, including exact names, kinds,
 * and units.
 */
#[test]
fn compatibility_checks_structure() {
    let xy = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let same = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let reversed = AxisSpace::builder()
        .linear("Y")
        .linear("X")
        .build()
        .unwrap();
    let case = AxisSpace::builder()
        .linear("x")
        .linear("Y")
        .build()
        .unwrap();
    let kind = AxisSpace::builder()
        .linear("X")
        .rotary("Y")
        .build()
        .unwrap();
    let unit = AxisSpace::builder()
        .axis(AxisConfig::new(
            "X",
            AxisKind::Linear,
            AxisUnit::Custom("cm".into()),
        ))
        .linear("Y")
        .build()
        .unwrap();
    assert!(xy.is_compatible(&same));
    assert!(!xy.is_compatible(&reversed));
    assert!(!xy.is_compatible(&case));
    assert!(!xy.is_compatible(&kind));
    assert!(!xy.is_compatible(&unit));
}

/**
 * Reject empty spaces and invalid custom unit symbols while allowing
 * punctuation in a unit symbol.
 */
#[test]
fn validates_empty_spaces_and_custom_units() {
    assert_eq!(AxisSpace::builder().build(), Err(AxisError::EmptyAxisSpace));
    assert_eq!(AxisUnit::custom(""), Err(AxisError::InvalidUnitSymbol));
    assert_eq!(AxisUnit::custom(" mm"), Err(AxisError::InvalidUnitSymbol));
    assert_eq!(AxisUnit::custom("m\n"), Err(AxisError::InvalidUnitSymbol));
    assert_eq!(
        AxisUnit::custom("ticks/s,"),
        Ok(AxisUnit::Custom("ticks/s,".into()))
    );
    let invalid_direct_unit = AxisSpace::builder()
        .axis(AxisConfig::new(
            "Q",
            AxisKind::Generic,
            AxisUnit::Custom(String::new()),
        ))
        .build();
    assert_eq!(invalid_direct_unit, Err(AxisError::InvalidUnitSymbol));
}
