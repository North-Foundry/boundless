use std::fs;
use std::path::Path;

use tempfile::tempdir;

use crate::export::destination::{ExportPaths, begin_pair};

/**
 * Verify the companion path replaces the CSV extension and retains the parent.
 */
#[test]
fn companion_path_replaces_csv_extension() {
    let paths = ExportPaths::from_csv_path(Path::new("output/foo.csv")).unwrap();
    assert_eq!(paths.csv, Path::new("output/foo.csv"));
    assert_eq!(paths.metadata, Path::new("output/foo.meta.json"));
}

/**
 * Verify both existing output paths are checked before staging when overwrite
 * is disabled.
 */
#[test]
fn existing_target_is_rejected_without_overwrite() {
    let directory = tempdir().unwrap();
    let paths = ExportPaths::from_csv_path(&directory.path().join("foo.csv")).unwrap();
    fs::write(&paths.metadata, b"prior metadata").unwrap();

    let error = begin_pair(&paths, false).unwrap_err();
    assert!(error.to_string().contains("foo.meta.json"));
}

/**
 * Verify directory outputs are rejected even when overwrite is enabled.
 */
#[test]
fn directory_target_is_never_replaced() {
    let directory = tempdir().unwrap();
    let paths = ExportPaths::from_csv_path(&directory.path().join("foo.csv")).unwrap();
    fs::create_dir(&paths.csv).unwrap();

    assert!(begin_pair(&paths, true).is_err());
}

/**
 * Verify output paths cannot reserve the ephemeral directory lock filename.
 */
#[test]
fn lock_filename_is_reserved() {
    let directory = tempdir().unwrap();
    let paths =
        ExportPaths::from_csv_path(&directory.path().join(".boundless-export.lock")).unwrap();

    assert!(begin_pair(&paths, false).is_err());
}

/**
 * Create a flushed temporary output payload for pair installation tests.
 */
fn staged(parent: &Path, contents: &[u8]) -> tempfile::NamedTempFile {
    use std::io::Write;

    let mut file = tempfile::NamedTempFile::new_in(parent).unwrap();
    file.write_all(contents).unwrap();
    file
}

/**
 * Verify a successful new pair contains both payloads and removes its lock.
 */
#[test]
fn installs_both_new_files_and_cleans_lock_directory() {
    let directory = tempdir().unwrap();
    let paths = ExportPaths::from_csv_path(&directory.path().join("foo.csv")).unwrap();
    let lock = begin_pair(&paths, false).unwrap();
    let csv_stage = staged(directory.path(), b"csv");
    super::commit_pair(
        &paths,
        csv_stage,
        staged(directory.path(), b"json"),
        false,
        lock,
    )
    .unwrap();

    assert_eq!(fs::read(&paths.csv).unwrap(), b"csv");
    assert_eq!(fs::read(&paths.metadata).unwrap(), b"json");
    assert!(!directory.path().join(".boundless-export.lock").exists());
}

/**
 * Verify overwrite replaces both prior files with the new pair.
 */
#[test]
fn overwrite_replaces_both_files() {
    let directory = tempdir().unwrap();
    let paths = ExportPaths::from_csv_path(&directory.path().join("foo.csv")).unwrap();
    fs::write(&paths.csv, b"old csv").unwrap();
    fs::write(&paths.metadata, b"old json").unwrap();

    let lock = begin_pair(&paths, true).unwrap();
    super::commit_pair(
        &paths,
        staged(directory.path(), b"new csv"),
        staged(directory.path(), b"new json"),
        true,
        lock,
    )
    .unwrap();

    assert_eq!(fs::read(&paths.csv).unwrap(), b"new csv");
    assert_eq!(fs::read(&paths.metadata).unwrap(), b"new json");
    assert_eq!(fs::read_dir(directory.path()).unwrap().count(), 2);
}

/**
 * Roll back the newly installed CSV if an outside writer creates the companion
 * after validation. The outside writer's content must survive.
 */
#[test]
fn does_not_leave_new_csv_after_a_companion_conflict() {
    let directory = tempdir().unwrap();
    let paths = ExportPaths::from_csv_path(&directory.path().join("trace.csv")).unwrap();
    let lock = begin_pair(&paths, false).unwrap();
    let csv_stage = staged(directory.path(), b"new trace");
    fs::write(&paths.metadata, b"outside writer").unwrap();

    assert!(
        super::commit_pair(
            &paths,
            csv_stage,
            staged(directory.path(), b"new metadata"),
            false,
            lock
        )
        .is_err()
    );
    assert!(!paths.csv.exists());
    assert_eq!(fs::read(&paths.metadata).unwrap(), b"outside writer");
    assert_eq!(fs::read_dir(directory.path()).unwrap().count(), 1);
}

/**
 * Restore both previous files when the staged companion disappears during
 * an explicit overwrite.
 */
#[test]
fn restores_previous_pair_after_failed_overwrite() {
    let directory = tempdir().unwrap();
    let paths = ExportPaths::from_csv_path(&directory.path().join("trace.csv")).unwrap();
    fs::write(&paths.csv, b"old trace").unwrap();
    fs::write(&paths.metadata, b"old metadata").unwrap();
    let _lock = begin_pair(&paths, true).unwrap();
    let csv_stage = staged(directory.path(), b"new trace");
    let metadata_stage = staged(directory.path(), b"new metadata");
    let (file, missing_stage) = metadata_stage.into_parts();
    drop(file);
    fs::remove_file(&missing_stage).unwrap();
    let unrelated_file = tempfile::tempfile_in(directory.path()).unwrap();
    let metadata_stage = tempfile::NamedTempFile::from_parts(unrelated_file, missing_stage);

    assert!(super::install_overwriting(&paths, csv_stage, metadata_stage).is_err());
    assert_eq!(fs::read(&paths.csv).unwrap(), b"old trace");
    assert_eq!(fs::read(&paths.metadata).unwrap(), b"old metadata");
}
