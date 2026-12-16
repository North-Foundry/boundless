use std::{io, path::Path};

use cap_std::{ambient_authority, fs::Dir};

use super::request::Failure;

pub(super) struct MountedRoot {
    pub(super) directory: Dir,
    pub(super) identity: String,
}

/**
 * Open a mounted root once and derive its stable identity from that same
 * directory handle, so a path replacement cannot pass a separate stat check.
 */
pub(super) fn open_root(path: &str, expected: Option<&str>) -> Result<MountedRoot, Failure> {
    let path = Path::new(path);
    if !path.is_absolute() {
        return Err(Failure("INVALID_PATH"));
    }
    let directory = Dir::open_ambient_dir(path, ambient_authority())
        .map_err(|_| Failure("STORAGE_UNAVAILABLE"))?;
    let handle = directory.into_std_file();
    let identity = identity(
        &handle
            .metadata()
            .map_err(|_| Failure("STORAGE_UNAVAILABLE"))?,
    )?;
    if expected.is_some_and(|expected| expected != identity) {
        return Err(Failure("STORAGE_UNAVAILABLE"));
    }
    Ok(MountedRoot {
        directory: Dir::from_std_file(handle),
        identity,
    })
}

/**
 * Produce a device and file identifier for the opened directory on supported
 * desktop operating systems.
 */
fn identity(metadata: &std::fs::Metadata) -> Result<String, Failure> {
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        return Ok(format!("{:x}:{:x}", metadata.dev(), metadata.ino()));
    }
    #[cfg(windows)]
    {
        use std::os::windows::fs::MetadataExt;
        let volume = metadata
            .volume_serial_number()
            .ok_or(Failure("STORAGE_UNAVAILABLE"))?;
        let index = metadata
            .file_index()
            .ok_or(Failure("STORAGE_UNAVAILABLE"))?;
        return Ok(format!("{volume:x}:{index:x}"));
    }
    #[allow(unreachable_code)]
    Err(Failure("STORAGE_UNAVAILABLE"))
}

/**
 * Walk directory components using only capabilities derived from the verified
 * root handle; no absolute or reconstructed mounted paths are used.
 */
pub(super) fn parent_directory(
    root: &Dir,
    components: &[String],
) -> Result<(Dir, String), Failure> {
    let Some((filename, parents)) = components.split_last() else {
        return Err(Failure("INVALID_PATH"));
    };
    Ok((open_directory(root, parents)?, filename.clone()))
}

/**
 * Open a directory path component by component from the mounted root handle.
 */
pub(super) fn open_directory(root: &Dir, components: &[String]) -> Result<Dir, Failure> {
    let mut current = root.try_clone().map_err(Failure::from)?;
    for component in components {
        let metadata = current.symlink_metadata(component).map_err(Failure::from)?;
        if metadata.is_symlink() || !metadata.is_dir() {
            return Err(Failure("INVALID_PATH"));
        }
        current = current.open_dir(component).map_err(|error| {
            if error.kind() == io::ErrorKind::PermissionDenied {
                Failure("INVALID_PATH")
            } else {
                Failure::from(error)
            }
        })?;
    }
    Ok(current)
}
