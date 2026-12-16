use std::io;

use boundless_storage::{validate_directory_path, validate_program_path};
use cap_std::fs::Dir;
use serde::Deserialize;

use super::mounted_root::open_root;

#[derive(Clone, Copy, Deserialize)]
#[serde(rename_all = "lowercase")]
enum Operation {
    Identify,
    List,
    Read,
    Save,
}

// Keep the helper's existing flat JSON shape and accept unused known fields.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct WireRequest {
    operation: Operation,
    path: Option<String>,
    root_path: Option<String>,
    expected_identity: Option<String>,
    source: Option<String>,
    revision: Option<String>,
    root: Option<String>,
}

pub(super) struct MountedPath {
    pub(super) directory: Dir,
    pub(super) components: Vec<String>,
}

pub(super) enum Request {
    Identify {
        root_path: String,
    },
    List(MountedPath),
    Read(MountedPath),
    Save {
        path: MountedPath,
        source: String,
        revision: Option<String>,
    },
}

impl WireRequest {
    /**
     * Verify the selected directory and validate the relative path before
     * handing an operation its directory capability.
     */
    fn mounted_path(&self) -> Result<MountedPath, Failure> {
        let path = self.path.as_deref().ok_or(Failure("INVALID_PATH"))?;
        if matches!(self.operation, Operation::Save) && self.root.as_deref() != Some("user") {
            return Err(Failure("READ_ONLY"));
        }
        let root_path = self
            .root_path
            .as_deref()
            .ok_or(Failure("STORAGE_UNAVAILABLE"))?;
        let expected = self
            .expected_identity
            .as_deref()
            .ok_or(Failure("STORAGE_UNAVAILABLE"))?;
        let root = open_root(root_path, Some(expected))?;
        match self.operation {
            Operation::List => validate_directory_path(path),
            _ => validate_program_path(path),
        }
        .map_err(|_| Failure("INVALID_PATH"))?;
        Ok(MountedPath {
            directory: root.directory,
            components: path.split_terminator('/').map(str::to_owned).collect(),
        })
    }
}

/**
 * Decode the helper's JSON and resolve the inputs required by each command.
 */
pub(super) fn decode(bytes: &[u8]) -> Result<Request, Failure> {
    let request: WireRequest =
        serde_json::from_slice(bytes).map_err(|_| Failure("INVALID_REQUEST"))?;
    Ok(match request.operation {
        Operation::Identify => Request::Identify {
            root_path: request.root_path.ok_or(Failure("INVALID_REQUEST"))?,
        },
        Operation::List => Request::List(request.mounted_path()?),
        Operation::Read => Request::Read(request.mounted_path()?),
        Operation::Save => Request::Save {
            path: request.mounted_path()?,
            source: request.source.ok_or(Failure("INVALID_REQUEST"))?,
            revision: request.revision,
        },
    })
}

#[derive(Debug)]
pub(super) struct Failure(pub(super) &'static str);

impl From<io::Error> for Failure {
    /**
     * Convert filesystem errors into stable renderer-safe codes.
     */
    fn from(error: io::Error) -> Self {
        Self(match error.kind() {
            io::ErrorKind::NotFound => "NOT_FOUND",
            io::ErrorKind::AlreadyExists => "CONFLICT",
            io::ErrorKind::PermissionDenied
            | io::ErrorKind::InvalidInput
            | io::ErrorKind::NotADirectory => "INVALID_PATH",
            _ => "IO_ERROR",
        })
    }
}

#[cfg(test)]
mod tests {
    use super::{Request, decode};
    use crate::mounted_root::open_root;
    use serde_json::json;

    /**
     * Preserve the flat request schema and tolerate unused known fields.
     */
    #[test]
    fn identify_accepts_unused_known_fields() {
        let request = decode(br#"{"operation":"identify","root_path":"/test","source":null}"#);
        assert!(matches!(
            request,
            Ok(Request::Identify { root_path }) if root_path == "/test"
        ));
    }

    /**
     * Preserve wire errors and the precedence of path and write authorization checks.
     */
    #[test]
    fn malformed_requests_keep_their_error_codes() {
        for (request, expected) in [
            (r#"{"operation":"identify","extra":1}"#, "INVALID_REQUEST"),
            (r#"{"operation":"unknown"}"#, "INVALID_REQUEST"),
            (r#"{"operation":"read","path":1}"#, "INVALID_REQUEST"),
            (
                r#"{"operation":"save","path":null,"root":"system"}"#,
                "INVALID_PATH",
            ),
            (
                r#"{"operation":"save","path":"../job.bl","root":"system"}"#,
                "READ_ONLY",
            ),
            (
                r#"{"operation":"read","path":"../job.bl"}"#,
                "STORAGE_UNAVAILABLE",
            ),
        ] {
            assert!(matches!(decode(request.as_bytes()), Err(error) if error.0 == expected));
        }
    }

    /**
     * Apply the shared program rules to reads and saves after verifying the mount.
     */
    #[test]
    fn mounted_operations_use_shared_path_rules() {
        let directory = tempfile::tempdir().unwrap();
        let root_path = directory.path().to_str().unwrap();
        let identity = open_root(root_path, None).unwrap().identity;
        let request = |operation, path| {
            json!({
                "operation": operation,
                "root": "user",
                "root_path": root_path,
                "expected_identity": identity,
                "path": path,
                "source": "G90"
            })
            .to_string()
        };

        for operation in ["read", "save"] {
            for path in ["jobs/a%20b.bl", "jobs/CoN.bl", "lPt0/nested.bl"] {
                let input = request(operation, path);
                assert!(
                    matches!(decode(input.as_bytes()), Err(error) if error.0 == "INVALID_PATH")
                );
            }
        }
        let input = request("read", "jobs/COM10.bl");
        assert!(matches!(
            decode(input.as_bytes()),
            Ok(Request::Read(path)) if path.components == ["jobs", "COM10.bl"]
        ));
        let input = request("list", "");
        assert!(matches!(
            decode(input.as_bytes()),
            Ok(Request::List(path)) if path.components.is_empty()
        ));
    }
}
