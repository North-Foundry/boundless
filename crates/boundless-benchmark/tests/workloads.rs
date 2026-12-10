//! Smoke execution of every version-controlled benchmark definition.

use std::path::Path;

use boundless_benchmark::config::{BenchmarkConfig, Profile};
use boundless_benchmark::discovery;
use boundless_benchmark::worker;

#[test]
fn every_definition_prepares_and_executes_once() {
    let manifest = Path::new(env!("CARGO_MANIFEST_DIR"));
    let repository = manifest
        .parent()
        .and_then(Path::parent)
        .expect("workspace root");
    let definitions = discovery::discover(&[], repository).expect("discover definitions");
    assert!(!definitions.is_empty());
    let config = BenchmarkConfig::for_profile(Profile::Smoke);
    let registry = worker::standard_registry().expect("workload registry");
    for discovered in &definitions {
        let definition = &discovered.definition;
        let workload = registry
            .get(&definition.workload_id, definition.workload_version)
            .unwrap_or_else(|| {
                panic!(
                    "{} references unknown workload {}@{}",
                    discovered.display_path, definition.workload_id, definition.workload_version
                )
            });
        definition
            .parameters
            .validate_against(&workload.descriptor().parameters)
            .unwrap_or_else(|error| {
                panic!(
                    "{} has invalid parameters: {error}",
                    discovered.display_path
                )
            });
        let resolved = definition
            .measurement
            .resolve(&config)
            .unwrap_or_else(|error| {
                panic!(
                    "{} has invalid measurement: {error}",
                    discovered.display_path
                )
            });
        let mut prepared = workload
            .prepare(&definition.parameters, &resolved.settings)
            .unwrap_or_else(|error| panic!("{} cannot prepare: {error}", discovered.display_path));
        let operations = prepared.operation_limit().unwrap_or(1).max(1);
        for _ in 0..operations {
            prepared.operation().unwrap_or_else(|error| {
                panic!(
                    "{} failed its measured operation: {error}",
                    discovered.display_path
                )
            });
        }
        prepared.verify().unwrap_or_else(|error| {
            panic!(
                "{} failed correctness verification: {error}",
                discovered.display_path
            )
        });
    }
}
