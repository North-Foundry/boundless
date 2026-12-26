//! Symbolic layout validation and typed process access.

use boundless_hal::{DriveFault, ProcessInputs, ProcessLayout, ProcessOutputs, Sample};

/**
 * Resolve names with their declared types and directions and reject duplicates.
 */
#[test]
fn declarations_and_lookup() {
    let mut builder = ProcessLayout::builder();
    let demand = builder.input::<f64>("demand").unwrap();
    let ready = builder.input::<bool>("ready").unwrap();
    let mode = builder.output::<i64>("mode").unwrap();
    assert!(builder.output::<bool>("ready").is_err());
    assert!(builder.input::<f64>("").is_err());
    let layout = builder.build().unwrap();
    assert_eq!(layout.input::<f64>("demand"), Ok(demand));
    assert_eq!(layout.input::<bool>("ready"), Ok(ready));
    assert_eq!(layout.output::<i64>("mode"), Ok(mode));
    assert_eq!(
        layout.input::<i64>("demand"),
        Err(DriveFault::Configuration)
    );
    assert_eq!(
        layout.output::<f64>("demand"),
        Err(DriveFault::Configuration)
    );
    assert_eq!(
        layout.input::<bool>("absent"),
        Err(DriveFault::Configuration)
    );
    assert_eq!(demand.index(), 0);
    assert_eq!(ready.index(), 0);
    assert_eq!(mode.index(), 0);
    assert_eq!(demand.layout_id(), layout.id());
    assert!(layout.clone().contains_input(demand));
    assert!(layout.contains_output(mode));

    let mut other = ProcessLayout::builder();
    let foreign = other.input::<f64>("demand").unwrap();
    let other = other.build().unwrap();
    assert!(!layout.contains_input(foreign));
    assert!(!other.contains_input(demand));
}

/**
 * Access typed slots without losing sample quality or output validation.
 */
#[test]
fn typed_access() {
    let mut builder = ProcessLayout::builder();
    let numeric = builder.input::<f64>("numeric").unwrap();
    let integer = builder.input::<i64>("integer").unwrap();
    let digital = builder.input::<bool>("digital").unwrap();
    let command = builder.output::<f64>("command").unwrap();
    let mode = builder.output::<i64>("mode").unwrap();
    let enable = builder.output::<bool>("enable").unwrap();
    let layout = builder.build().unwrap().layout();
    let mut inputs = ProcessInputs::new(layout.inputs).unwrap();
    let mut outputs = ProcessOutputs::new(layout.outputs).unwrap();
    inputs.begin(3);
    numeric.set(&mut inputs, Sample::Value(0.5)).unwrap();
    integer.set(&mut inputs, Sample::Stale).unwrap();
    digital.set(&mut inputs, Sample::Value(true)).unwrap();
    assert_eq!(numeric.get(&inputs), Ok(Sample::Value(0.5)));
    assert_eq!(integer.get(&inputs), Ok(Sample::Stale));
    assert_eq!(digital.get(&inputs), Ok(Sample::Value(true)));
    numeric.set(&mut inputs, Sample::Value(f64::NAN)).unwrap();
    assert_eq!(numeric.get(&inputs), Ok(Sample::Invalid));
    command.set(&mut outputs, 1.0).unwrap();
    mode.set(&mut outputs, -2).unwrap();
    enable.set(&mut outputs, true).unwrap();
    assert_eq!(
        command.set(&mut outputs, f64::INFINITY),
        Err(DriveFault::Batch)
    );
    assert_eq!(command.get(&outputs), Ok(1.0));
    assert_eq!(mode.get(&outputs), Ok(-2));
    assert_eq!(enable.get(&outputs), Ok(true));
    assert_eq!(
        numeric.get(&ProcessInputs::default()),
        Err(DriveFault::Batch)
    );
    assert_eq!(
        command.get(&ProcessOutputs::default()),
        Err(DriveFault::Batch)
    );
    inputs.begin(4);
    assert_eq!(digital.get(&inputs), Ok(Sample::Missing));
}
