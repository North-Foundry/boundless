use boundless_storage::{Storage, StorageError};
use std::fs;

/**
 * Check both roots, invalid components and immutable source ownership.
 */
#[test]
fn isolated_snapshots() {
    let system = tempfile::tempdir().unwrap();
    let user = tempfile::tempdir().unwrap();
    let storage = Storage::new(system.path(), user.path()).unwrap();
    fs::create_dir(user.path().join("jobs")).unwrap();
    let file = user.path().join("jobs/test.bl");
    fs::write(&file, "G90").unwrap();
    fs::write(system.path().join("test.bl"), "G91").unwrap();
    let snapshot = storage.read("user/jobs/test.bl").unwrap();
    fs::write(file, "G91").unwrap();
    assert_eq!(snapshot, "G90");
    assert_eq!(storage.read("system/test.bl").unwrap(), "G91");
    assert!(matches!(
        storage.read("user/missing.bl"),
        Err(StorageError::Missing)
    ));
    for path in [
        "user//test.bl",
        "/system/test.bl",
        "user/../test.bl",
        "user/C:/x.bl",
        "user/..\\test.bl",
        "user/./test.bl",
        "other/file.bl",
    ] {
        assert!(matches!(storage.read(path), Err(StorageError::InvalidPath)));
    }
    #[cfg(unix)]
    {
        std::os::unix::fs::symlink(system.path(), user.path().join("link")).unwrap();
        assert!(storage.read("user/link/test.bl").is_err());
    }
    assert!(Storage::new(user.path(), user.path().join("jobs")).is_err());
}

/**
 * Reject paths that the Frame storage helper rejects before accessing a file.
 */
#[test]
fn rejects_invalid_frame_paths() {
    let system = tempfile::tempdir().unwrap();
    let user = tempfile::tempdir().unwrap();
    let storage = Storage::new(system.path(), user.path()).unwrap();

    for path in [
        "user/part%20one.bl",
        "system/%2e%2e/job.bl",
        "user/jobs/percent%.bl",
        "user/CON.bl",
        "system/prN.extra.bl",
        "user/AuX/job.bl",
        "user/nUl.bl",
        "user/COM1.bl",
        "user/com0.extra.bl",
        "system/LpT9/job.bl",
        "user/lpt2.bl",
    ] {
        assert!(
            matches!(storage.read(path), Err(StorageError::InvalidPath)),
            "{path}"
        );
    }
}

/**
 * Accept names that resemble device names without matching a reserved stem.
 */
#[test]
fn accepts_frame_path_near_misses() {
    let system = tempfile::tempdir().unwrap();
    let user = tempfile::tempdir().unwrap();
    let storage = Storage::new(system.path(), user.path()).unwrap();
    fs::create_dir(user.path().join("COM10")).unwrap();

    for name in [
        "console.bl",
        "conifer.bl",
        "COM10.bl",
        "LPT12.bl",
        "auxiliary.bl",
    ] {
        fs::write(user.path().join("COM10").join(name), "G90").unwrap();
        assert_eq!(storage.read(&format!("user/COM10/{name}")).unwrap(), "G90");
    }
}

/**
 * Reject oversized program paths before attempting to open a file.
 */
#[test]
fn rejects_oversized_relative_paths() {
    let system = tempfile::tempdir().unwrap();
    let user = tempfile::tempdir().unwrap();
    let storage = Storage::new(system.path(), user.path()).unwrap();
    let over_limit = format!("{}xx.bl", "é/".repeat(340));
    assert_eq!(over_limit.len(), 1025);
    assert!(matches!(
        storage.read(&format!("user/{over_limit}")),
        Err(StorageError::InvalidPath)
    ));
}
