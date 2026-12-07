use std::fs;
use std::time::Duration;

use boundless_core::{
    AxisSpace, FeedRate, FeedUnit, MotionError, Path, TimedMovement, validate_path_sample,
};
use boundless_math::Scalar;
use boundless_sim::{ExportError, Simulation, Trace};
use serde_json::Value;
use tempfile::tempdir;

struct CustomPath(AxisSpace);

impl Path for CustomPath {
    /**
     * Return the fixed axis space for the custom test geometry.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.0
    }

    /**
     * Interpolate the custom path coordinates for the supplied progress.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        validate_path_sample(&self.0, progress, output)?;
        output.copy_from_slice(&[progress * 10.0]);
        Ok(())
    }
}

/**
 * Build a short trace with unusual axis names and exact endpoint values for
 * exercising public CSV and metadata export behavior.
 */
fn sample_trace() -> Trace {
    let axis_space = AxisSpace::builder()
        .linear("X,axis")
        .rotary("q\"axis")
        .build()
        .unwrap();
    let mut simulation = Simulation::builder()
        .axis_space(axis_space)
        .initial_position(vec![0.0, 0.0])
        .cycle_time(Duration::from_nanos(1))
        .build()
        .unwrap();
    simulation
        .move_linear(
            vec![-0.12345678901234568, 9876543210.123456],
            Duration::from_nanos(3),
        )
        .unwrap();
    simulation.run().unwrap()
}

/**
 * Check streamed CSV header escaping, axis order, timestamps, movement indices,
 * and round-trip preservation of finite binary64 endpoint values.
 */
#[test]
fn exports_ordered_escaped_csv_with_round_trip_coordinates() {
    let directory = tempdir().unwrap();
    let path = directory.path().join("nested/run.csv");
    let trace = sample_trace();
    let outputs = trace.export_csv(&path).unwrap();
    let csv = fs::read_to_string(&outputs.csv).unwrap();
    let rows: Vec<&str> = csv.lines().collect();

    assert_eq!(
        outputs.metadata,
        directory.path().join("nested/run.meta.json")
    );
    assert_eq!(
        rows[0],
        "sample,time_ns,movement_index,\"X,axis.position\",\"q\"\"axis.position\",\"X,axis.velocity\",\"q\"\"axis.velocity\",path.velocity"
    );
    assert_eq!(rows[1], "0,0,,0,0,,,");
    let first_interior: Vec<_> = rows[2].split(',').collect();
    assert_eq!(first_interior[..3], ["1", "1", "0"]);
    assert!((first_interior[3].parse::<f64>().unwrap() - -0.041152263004115226).abs() < 1e-16);
    assert!((first_interior[5].parse::<f64>().unwrap() - -0.12345678901234568 / 3e-9).abs() < 1.0);
    assert!((first_interior[6].parse::<f64>().unwrap() - 9876543210.123456 / 3e-9).abs() < 1e9);
    assert_eq!(first_interior[7], "");
    assert!(rows[4].starts_with("3,3,0,"));
    assert_eq!(rows[4].split(',').count(), 8);
    assert_eq!(&rows[4].split(',').collect::<Vec<_>>()[5..], ["", "", ""]);
    assert_eq!(rows.len(), 5);
    assert_eq!(
        rows[4]
            .split(',')
            .nth(3)
            .unwrap()
            .parse::<f64>()
            .unwrap()
            .to_bits(),
        (-0.12345678901234568_f64).to_bits()
    );
    assert_eq!(
        rows[4]
            .split(',')
            .nth(4)
            .unwrap()
            .parse::<f64>()
            .unwrap()
            .to_bits(),
        9876543210.123456_f64.to_bits()
    );
}

/**
 * Check the version-two JSON schema and ordered axis identifiers and semantics.
 */
#[test]
fn exports_versioned_metadata_with_axis_definitions() {
    let directory = tempdir().unwrap();
    let outputs = sample_trace()
        .export_csv(directory.path().join("trace.csv"))
        .unwrap();
    let metadata: Value = serde_json::from_slice(&fs::read(outputs.metadata).unwrap()).unwrap();

    assert_eq!(metadata["format_version"], 2);
    assert_eq!(metadata["cycle_time_ns"], 1);
    assert_eq!(metadata["duration_ns"], 3);
    assert_eq!(metadata["sample_count"], 4);
    assert_eq!(metadata["movement_count"], 1);
    assert_eq!(metadata["axes"][0]["id"], 0);
    assert_eq!(metadata["axes"][0]["name"], "X,axis");
    assert_eq!(metadata["axes"][0]["kind"], "linear");
    assert_eq!(metadata["axes"][0]["unit"], "mm");
    assert_eq!(metadata["axes"][0]["velocity_unit"], "mm/s");
    assert_eq!(metadata["axes"][1]["id"], 1);
    assert_eq!(metadata["axes"][1]["name"], "q\"axis");
    assert_eq!(metadata["axes"][1]["kind"], "rotary");
    assert_eq!(metadata["axes"][1]["unit"], "deg");
    assert_eq!(metadata["axes"][1]["velocity_unit"], "deg/s");
    assert_eq!(metadata["movements"][0]["index"], 0);
    assert_eq!(metadata["movements"][0]["programming"]["mode"], "duration");
    assert_eq!(metadata["movements"][0]["programming"]["duration_ns"], 3);
    assert_eq!(metadata["movements"][0]["duration_ns"], 3);
    assert_eq!(metadata["movements"][0]["start_time_ns"], 0);
    assert_eq!(metadata["movements"][0]["end_time_ns"], 3);
    assert!(metadata["movements"][0]["path_length"].is_null());
    assert!(metadata["movements"][0]["path_velocity_unit"].is_null());
    assert_eq!(metadata["velocity_semantics"]["initial"], "unavailable");
    assert_eq!(
        metadata["velocity_semantics"]["movement_boundaries"],
        "unavailable"
    );
}

/**
 * Verify stable paired serialization for identical traces across destinations.
 */
#[test]
fn serialization_is_deterministic() {
    let first = tempdir().unwrap();
    let second = tempdir().unwrap();
    let trace = sample_trace();
    let first_paths = trace.export_csv(first.path().join("trace.csv")).unwrap();
    let second_paths = trace.export_csv(second.path().join("trace.csv")).unwrap();

    assert_eq!(
        fs::read(first_paths.csv).unwrap(),
        fs::read(second_paths.csv).unwrap()
    );
    assert_eq!(
        fs::read(first_paths.metadata).unwrap(),
        fs::read(second_paths.metadata).unwrap()
    );
}

/**
 * Verify feed programming, path metrics and analytical velocity serialization.
 */
#[test]
fn exports_feed_programming_and_supported_path_velocity_metadata() {
    let directory = tempdir().unwrap();
    let axis_space = AxisSpace::builder().linear("X").build().unwrap();
    let mut simulation = Simulation::builder()
        .axis_space(axis_space)
        .initial_position([0.0])
        .cycle_time(Duration::from_millis(250))
        .build()
        .unwrap();
    simulation
        .move_linear(
            [10.0],
            FeedRate::new(600.0, FeedUnit::MillimetersPerMinute).unwrap(),
        )
        .unwrap();
    let paths = simulation
        .run()
        .unwrap()
        .export_csv(directory.path().join("feed.csv"))
        .unwrap();

    let csv = fs::read_to_string(paths.csv).unwrap();
    let rows: Vec<_> = csv.lines().collect();
    assert_eq!(
        rows[0],
        "sample,time_ns,movement_index,X.position,X.velocity,path.velocity"
    );
    assert_eq!(rows[2], "1,250000000,0,2.5,10,10");
    assert_eq!(rows.last().unwrap(), &"4,1000000000,0,10,,");

    let metadata: Value = serde_json::from_slice(&fs::read(paths.metadata).unwrap()).unwrap();
    assert_eq!(metadata["movements"][0]["programming"]["mode"], "feed_rate");
    assert_eq!(metadata["movements"][0]["programming"]["value"], 600.0);
    assert_eq!(metadata["movements"][0]["programming"]["unit"], "mm/min");
    assert_eq!(metadata["movements"][0]["duration_ns"], 1_000_000_000_u64);
    assert_eq!(metadata["movements"][0]["path_length"]["value"], 10.0);
    assert_eq!(metadata["movements"][0]["path_length"]["unit"], "mm");
    assert_eq!(metadata["movements"][0]["path_velocity_unit"], "mm/s");
}

/**
 * Verify custom paths without analytical velocity support retain empty fields.
 */
#[test]
fn exports_unavailable_velocity_for_custom_paths() {
    let directory = tempdir().unwrap();
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let mut simulation = Simulation::builder()
        .axis_space(axes.clone())
        .initial_position([0.0])
        .cycle_time(Duration::from_millis(1))
        .build()
        .unwrap();
    simulation
        .append(TimedMovement::new(CustomPath(axes), Duration::from_millis(2)).unwrap())
        .unwrap();
    let paths = simulation
        .run()
        .unwrap()
        .export_csv(directory.path().join("custom.csv"))
        .unwrap();

    let csv = fs::read_to_string(paths.csv).unwrap();
    assert_eq!(csv.lines().nth(1), Some("0,0,,0,,"));
    assert_eq!(csv.lines().nth(2), Some("1,1000000,0,5,,"));
    assert_eq!(csv.lines().nth(3), Some("2,2000000,0,10,,"));
}

/**
 * Verify a shared movement boundary never serializes a fabricated velocity.
 */
#[test]
fn shared_movement_boundary_has_empty_velocity_fields() {
    let directory = tempdir().unwrap();
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let mut simulation = Simulation::builder()
        .axis_space(axes)
        .initial_position([0.0])
        .cycle_time(Duration::from_secs(1))
        .build()
        .unwrap();
    simulation
        .move_linear([10.0], Duration::from_secs(1))
        .unwrap();
    simulation
        .move_linear([20.0], Duration::from_secs(1))
        .unwrap();
    let paths = simulation
        .run()
        .unwrap()
        .export_csv(directory.path().join("boundary.csv"))
        .unwrap();

    let csv = fs::read_to_string(paths.csv).unwrap();
    assert_eq!(csv.lines().nth(2), Some("1,1000000000,0,10,,"));
}

/**
 * Check no-overwrite errors preserve existing CSV or companion JSON contents.
 */
#[test]
fn rejects_existing_outputs_without_changing_them() {
    let directory = tempdir().unwrap();
    let csv_path = directory.path().join("trace.csv");
    let metadata_path = directory.path().join("trace.meta.json");
    let trace = sample_trace();

    fs::write(&metadata_path, b"existing metadata").unwrap();
    assert!(matches!(
        trace.export_csv(&csv_path),
        Err(ExportError::AlreadyExists(_))
    ));
    assert!(!csv_path.exists());
    assert_eq!(fs::read(&metadata_path).unwrap(), b"existing metadata");

    fs::remove_file(&metadata_path).unwrap();
    fs::write(&csv_path, b"existing csv").unwrap();
    assert!(matches!(
        trace.export_csv(&csv_path),
        Err(ExportError::AlreadyExists(_))
    ));
    assert_eq!(fs::read(&csv_path).unwrap(), b"existing csv");
}

/**
 * Check overwrite replaces both outputs and leaves no temporary artifacts.
 */
#[test]
fn overwrite_replaces_existing_pair() {
    let directory = tempdir().unwrap();
    let csv_path = directory.path().join("trace.csv");
    let metadata_path = directory.path().join("trace.meta.json");
    fs::write(&csv_path, b"old csv").unwrap();
    fs::write(&metadata_path, b"old metadata").unwrap();

    let outputs = sample_trace()
        .export_csv_with_overwrite(&csv_path, true)
        .unwrap();

    assert!(
        fs::read_to_string(outputs.csv)
            .unwrap()
            .starts_with("sample,time_ns")
    );
    assert!(serde_json::from_slice::<Value>(&fs::read(outputs.metadata).unwrap()).is_ok());
    assert_eq!(fs::read_dir(directory.path()).unwrap().count(), 2);
}

/**
 * Check that output path directories and symbolic links are rejected safely.
 */
#[cfg(unix)]
#[test]
fn rejects_directory_and_symlink_outputs() {
    use std::os::unix::fs::symlink;

    let directory = tempdir().unwrap();
    let trace = sample_trace();
    let target_dir = directory.path().join("dir.csv");
    fs::create_dir(&target_dir).unwrap();
    assert!(matches!(
        trace.export_csv_with_overwrite(&target_dir, true),
        Err(ExportError::UnsafeTarget(_))
    ));

    let real_file = directory.path().join("real.csv");
    fs::write(&real_file, b"keep").unwrap();
    let link = directory.path().join("link.csv");
    symlink(&real_file, &link).unwrap();
    assert!(matches!(
        trace.export_csv_with_overwrite(&link, true),
        Err(ExportError::UnsafeTarget(_))
    ));
    assert_eq!(fs::read(real_file).unwrap(), b"keep");
}
