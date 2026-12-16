use crate::StorageError;

const MAX_RELATIVE_PATH_BYTES: usize = 1024;

/**
 * Validate a slash-separated program path relative to the selected root.
 * The logical root prefix is excluded from the 1024-byte limit. The filename
 * must end in lowercase `.bl`.
 */
pub fn validate_program_path(path: &str) -> Result<(), StorageError> {
    if !path.ends_with(".bl") {
        return Err(StorageError::InvalidPath);
    }
    validate_directory_path(path)
}

/**
 * Validate the components of a slash-separated relative path. An empty path
 * selects the root directory for listing.
 */
pub fn validate_directory_path(path: &str) -> Result<(), StorageError> {
    if path.len() > MAX_RELATIVE_PATH_BYTES || path.contains(['\\', ':', '%']) {
        return Err(StorageError::InvalidPath);
    }
    if !path.is_empty() && path.split('/').any(invalid_component) {
        return Err(StorageError::InvalidPath);
    }
    Ok(())
}

/**
 * Reject empty or ambiguous components consistently across platforms.
 */
fn invalid_component(component: &str) -> bool {
    component.is_empty()
        || component.ends_with(['.', ' '])
        || component.chars().any(char::is_control)
        || reserved_windows_name(component)
}

/**
 * Reject the Windows device names reserved by Frame, including names with
 * extensions and mixed case.
 */
fn reserved_windows_name(component: &str) -> bool {
    let stem = component.split('.').next().unwrap_or_default();
    ["con", "prn", "aux", "nul"]
        .iter()
        .any(|name| stem.eq_ignore_ascii_case(name))
        || ["com", "lpt"].iter().any(|prefix| {
            stem.get(..3)
                .is_some_and(|head| head.eq_ignore_ascii_case(prefix))
                && stem
                    .get(3..)
                    .is_some_and(|tail| tail.len() == 1 && tail.as_bytes()[0].is_ascii_digit())
        })
}

#[cfg(test)]
mod tests {
    use super::{validate_directory_path, validate_program_path};

    /**
     * Keep listing paths distinct from the case-sensitive program suffix.
     */
    #[test]
    fn program_and_directory_paths() {
        assert!(validate_directory_path("").is_ok());
        assert!(validate_directory_path("jobs/archive").is_ok());
        for path in ["", "jobs", "jobs/example.BL", "jobs/example.bl/"] {
            assert!(validate_program_path(path).is_err(), "{path:?}");
        }
        assert!(validate_program_path("jobs/COM10.bl").is_ok());
        assert!(validate_program_path("jobs/ébauche.bl").is_ok());
    }

    /**
     * Measure the relative path limit in UTF-8 bytes.
     */
    #[test]
    fn program_path_length_uses_utf8_bytes() {
        let boundary = format!("{}x.bl", "é/".repeat(340));
        assert_eq!(boundary.len(), 1024);
        assert!(validate_program_path(&boundary).is_ok());
        assert!(validate_program_path(&format!("x{boundary}")).is_err());
    }
}
