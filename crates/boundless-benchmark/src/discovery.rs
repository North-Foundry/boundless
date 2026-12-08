//! Deterministic recursive discovery of `.bldb` benchmark definitions.

use std::collections::BTreeSet;
use std::fs;
use std::path::{Path, PathBuf};

use thiserror::Error;

use crate::definition::{BenchmarkDefinition, DiscoveredDefinition};

/// Default benchmark root below the repository root.
pub const DEFAULT_BENCHMARK_ROOT: &str = "testing/benchmarks";

/// Discover and parse every definition below the supplied files or directories.
///
/// Paths are visited in deterministic order, overlapping roots are deduplicated,
/// and definition preparation or workload code is never executed here.
pub fn discover(
    roots: &[PathBuf],
    repository_root: &Path,
) -> Result<Vec<DiscoveredDefinition>, DiscoveryError> {
    let roots = if roots.is_empty() {
        vec![repository_root.join(DEFAULT_BENCHMARK_ROOT)]
    } else {
        roots.to_vec()
    };
    let mut paths = BTreeSet::new();
    for root in &roots {
        collect_paths(root, &mut paths)?;
    }
    if paths.is_empty() {
        return Err(DiscoveryError::NoDefinitions);
    }
    let mut definitions = Vec::with_capacity(paths.len());
    let mut identities = BTreeSet::new();
    for path in paths {
        let text = fs::read_to_string(&path).map_err(|error| DiscoveryError::Read {
            path: path.clone(),
            message: error.to_string(),
        })?;
        let definition =
            BenchmarkDefinition::parse(&path, &text).map_err(|error| DiscoveryError::Invalid {
                path: path.clone(),
                message: error.to_string(),
            })?;
        if !identities.insert(definition.identity_key()) {
            return Err(DiscoveryError::DuplicateDefinition(path));
        }
        definitions.push(DiscoveredDefinition::new(repository_root, definition));
    }
    Ok(definitions)
}

/// Recursively collect regular `.bldb` files without following symlinks.
fn collect_paths(path: &Path, paths: &mut BTreeSet<PathBuf>) -> Result<(), DiscoveryError> {
    let metadata = fs::symlink_metadata(path).map_err(|error| DiscoveryError::Read {
        path: path.to_path_buf(),
        message: error.to_string(),
    })?;
    if metadata.file_type().is_symlink() {
        return Err(DiscoveryError::UnsupportedPath(path.to_path_buf()));
    }
    if metadata.is_file() {
        if path
            .extension()
            .is_some_and(|extension| extension == "bldb")
        {
            paths.insert(path.to_path_buf());
            return Ok(());
        }
        return Err(DiscoveryError::UnsupportedPath(path.to_path_buf()));
    }
    if !metadata.is_dir() {
        return Err(DiscoveryError::UnsupportedPath(path.to_path_buf()));
    }
    let mut entries: Vec<_> = fs::read_dir(path)
        .map_err(|error| DiscoveryError::Read {
            path: path.to_path_buf(),
            message: error.to_string(),
        })?
        .collect::<Result<_, _>>()
        .map_err(|error| DiscoveryError::Read {
            path: path.to_path_buf(),
            message: error.to_string(),
        })?;
    entries.sort_by_key(|entry| entry.path());
    for entry in entries {
        let entry_path = entry.path();
        let file_type = entry.file_type().map_err(|error| DiscoveryError::Read {
            path: entry_path.clone(),
            message: error.to_string(),
        })?;
        if file_type.is_dir() {
            let name = entry.file_name();
            if name == ".git" || name == "target" || name == "node_modules" {
                continue;
            }
            collect_paths(&entry_path, paths)?;
        } else if file_type.is_file()
            && entry_path
                .extension()
                .is_some_and(|extension| extension == "bldb")
        {
            paths.insert(entry_path);
        }
    }
    Ok(())
}

/// A rejected discovery request or malformed definition.
#[derive(Debug, Error)]
pub enum DiscoveryError {
    #[error("no .bldb benchmark definitions were found")]
    NoDefinitions,
    #[error("cannot read {path}: {message}")]
    Read { path: PathBuf, message: String },
    #[error("invalid benchmark definition {path}: {message}")]
    Invalid { path: PathBuf, message: String },
    #[error("benchmark path must be a .bldb file or a directory: {0}")]
    UnsupportedPath(PathBuf),
    #[error("duplicate benchmark identity in {0}")]
    DuplicateDefinition(PathBuf),
}

#[cfg(test)]
mod tests {
    use super::*;

    const DEFINITION: &str = r#"
schema = 1
title = "Vector addition"
description = "Measures vector addition."
workload_id = "mathematics.vector"
workload_version = 1

[parameters]
dimension = 3

[measurement]
iterations = 10
"#;

    #[test]
    fn discovers_recursively_in_sorted_order() {
        let directory = tempfile::tempdir().expect("tempdir");
        fs::create_dir_all(directory.path().join("testing/benchmarks/math")).expect("dir");
        fs::write(
            directory.path().join("testing/benchmarks/math/vector.bldb"),
            DEFINITION,
        )
        .expect("write");
        let discovered = discover(&[], directory.path()).expect("discover");
        assert_eq!(discovered.len(), 1);
        assert_eq!(discovered[0].definition.workload_id, "mathematics.vector");
        assert!(discovered[0].display_path.ends_with("vector.bldb"));
    }

    #[test]
    fn rejects_duplicate_identities() {
        let directory = tempfile::tempdir().expect("tempdir");
        let root = directory.path().join("testing/benchmarks");
        fs::create_dir_all(&root).expect("dir");
        fs::write(root.join("a.bldb"), DEFINITION).expect("write");
        fs::write(root.join("b.bldb"), DEFINITION).expect("write");
        assert!(matches!(
            discover(&[], directory.path()),
            Err(DiscoveryError::DuplicateDefinition(_))
        ));
    }

    #[test]
    fn rejects_non_definition_paths() {
        let directory = tempfile::tempdir().expect("tempdir");
        let path = directory.path().join("readme.txt");
        fs::write(&path, "not a benchmark").expect("write");
        assert!(matches!(
            discover(&[path], directory.path()),
            Err(DiscoveryError::UnsupportedPath(_))
        ));
    }

    #[test]
    fn reports_no_definitions() {
        let directory = tempfile::tempdir().expect("tempdir");
        fs::create_dir_all(directory.path().join("testing/benchmarks")).expect("dir");
        assert!(matches!(
            discover(&[], directory.path()),
            Err(DiscoveryError::NoDefinitions)
        ));
    }
}
