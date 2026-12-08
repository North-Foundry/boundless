//! Local filesystem benchmark history and explicit baseline references.

use std::fs;
use std::io::Write;
use std::path::{Component, Path, PathBuf};

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::config::validate_text_identifier;
use crate::results::{BenchmarkRun, ResultError};

/// Baseline document schema version.
pub const BASELINE_SCHEMA_VERSION: u32 = 1;

/// One run loaded from or saved to the local store.
#[derive(Clone, Debug, PartialEq)]
pub struct StoredRun {
    pub path: PathBuf,
    pub run: BenchmarkRun,
}

/// An explicit reference to one stored run.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Baseline {
    pub schema_version: u32,
    pub environment_id: String,
    pub profile: String,
    pub run_id: String,
    pub commit: String,
    pub created_at: String,
    pub run_path: String,
    pub trusted: bool,
}

/// Filesystem persistence for benchmark runs and baselines.
#[derive(Clone, Debug)]
pub struct RunStore {
    root: PathBuf,
}

impl RunStore {
    /**
     * Create a store rooted at the supplied directory.
     */
    pub fn new(root: impl Into<PathBuf>) -> Self {
        Self { root: root.into() }
    }

    /**
     * Return the store root.
     */
    pub fn root(&self) -> &Path {
        &self.root
    }

    /**
     * Build the safe path for one run.
     */
    pub fn run_path(&self, run: &BenchmarkRun) -> Result<PathBuf, StorageError> {
        validate_text_identifier("environment", &run.environment.id)
            .map_err(|error| StorageError::InvalidIdentifier(error.to_string()))?;
        validate_text_identifier("run", &run.run_id)
            .map_err(|error| StorageError::InvalidIdentifier(error.to_string()))?;
        Ok(self
            .root
            .join("runs")
            .join(&run.environment.id)
            .join(format!("{}.json", run.run_id)))
    }

    /**
     * Write one validated run atomically without silently replacing an
     * existing measurement.
     */
    pub fn save_run(&self, run: &BenchmarkRun) -> Result<StoredRun, StorageError> {
        run.validate()?;
        let path = self.run_path(run)?;
        if path.exists() {
            return Err(StorageError::AlreadyExists(path));
        }
        let parent = path
            .parent()
            .ok_or_else(|| StorageError::UnsafePath(path.clone()))?;
        fs::create_dir_all(parent)?;
        let staged = parent.join(format!(".{}.{}.tmp", run.run_id, std::process::id()));
        let json = run.to_json_pretty()?;
        let result = (|| -> Result<(), StorageError> {
            let mut file = fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(&staged)?;
            file.write_all(json.as_bytes())?;
            file.write_all(b"\n")?;
            file.sync_all()?;
            Ok(())
        })();
        if let Err(error) = result {
            let _ = fs::remove_file(&staged);
            return Err(error);
        }
        let publish = match fs::hard_link(&staged, &path) {
            Ok(()) => Ok(()),
            Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => {
                Err(StorageError::AlreadyExists(path.clone()))
            }
            Err(_) => {
                if path.exists() {
                    Err(StorageError::AlreadyExists(path.clone()))
                } else {
                    fs::rename(&staged, &path).map_err(StorageError::Io)
                }
            }
        };
        let _ = fs::remove_file(&staged);
        publish?;
        Ok(StoredRun {
            path,
            run: run.clone(),
        })
    }

    /**
     * Load and validate one run document.
     */
    pub fn load_run(&self, path: impl AsRef<Path>) -> Result<BenchmarkRun, StorageError> {
        let path = path.as_ref();
        let text = fs::read_to_string(path).map_err(|error| StorageError::Unreadable {
            path: path.to_path_buf(),
            message: error.to_string(),
        })?;
        BenchmarkRun::from_json_str(&text).map_err(|error| StorageError::Corrupt {
            path: path.to_path_buf(),
            message: error.to_string(),
        })
    }

    /**
     * Enumerate every stored run in deterministic path order, including legacy
     * environment trees from earlier result layouts.
     */
    pub fn list_runs(&self) -> Result<Vec<StoredRun>, StorageError> {
        let mut paths = Vec::new();
        for root in [self.root.join("runs"), self.root.join("environments")] {
            if root.exists() {
                collect_json_files(&root, &mut paths)?;
            }
        }
        paths.sort();
        paths
            .into_iter()
            .map(|path| {
                let run = self.load_run(&path)?;
                Ok(StoredRun { path, run })
            })
            .collect()
    }

    /**
     * Locate one run by identifier, rejecting ambiguous matches.
     */
    pub fn find_run(&self, run_id: &str) -> Result<StoredRun, StorageError> {
        validate_text_identifier("run", run_id)
            .map_err(|error| StorageError::InvalidIdentifier(error.to_string()))?;
        let matches: Vec<StoredRun> = self
            .list_runs()?
            .into_iter()
            .filter(|stored| stored.run.run_id == run_id)
            .collect();
        match matches.len() {
            0 => Err(StorageError::RunNotFound(run_id.to_owned())),
            1 => Ok(matches.into_iter().next().expect("one match")),
            _ => Err(StorageError::AmbiguousRun(run_id.to_owned())),
        }
    }

    /**
     * Select an exact stored run as the profile baseline.
     */
    pub fn set_baseline(&self, stored: &StoredRun) -> Result<Baseline, StorageError> {
        let environment_id = stored.run.environment.id.clone();
        let profile = stored.run.configuration.profile.clone();
        validate_text_identifier("profile", &profile)
            .map_err(|error| StorageError::InvalidIdentifier(error.to_string()))?;
        let relative = stored
            .path
            .strip_prefix(&self.root)
            .map_err(|_| StorageError::UnsafePath(stored.path.clone()))?;
        let run_path = relative.to_string_lossy().replace('\\', "/");
        let has_clean = stored.run.definitions.iter().any(|definition| {
            definition.checkpoints.iter().any(|checkpoint| {
                checkpoint
                    .provenance
                    .as_ref()
                    .is_some_and(|provenance| provenance.dirty_fingerprint.is_none())
            })
        });
        let has_dirty = stored.run.definitions.iter().any(|definition| {
            definition.checkpoints.iter().any(|checkpoint| {
                checkpoint
                    .provenance
                    .as_ref()
                    .is_some_and(|provenance| provenance.dirty_fingerprint.is_some())
            })
        });
        let baseline = Baseline {
            schema_version: BASELINE_SCHEMA_VERSION,
            environment_id: environment_id.clone(),
            profile: profile.clone(),
            run_id: stored.run.run_id.clone(),
            commit: stored
                .run
                .definitions
                .first()
                .and_then(|definition| definition.checkpoints.last())
                .and_then(|checkpoint| checkpoint.resolved_commit.clone())
                .unwrap_or_else(|| "unknown".to_owned()),
            created_at: stored.run.created_at.clone(),
            run_path,
            trusted: has_clean && !has_dirty,
        };
        let path = self.baseline_path(&environment_id, &profile)?;
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        let text = serde_json::to_string_pretty(&baseline)?;
        let staged = path.with_extension(format!("json.{}.tmp", std::process::id()));
        fs::write(&staged, format!("{text}\n"))?;
        if path.exists() {
            fs::remove_file(&path)?;
        }
        fs::rename(&staged, &path)?;
        Ok(baseline)
    }

    /**
     * Read the baseline for one environment and profile, if selected.
     */
    pub fn load_baseline(
        &self,
        environment_id: &str,
        profile: &str,
    ) -> Result<Baseline, StorageError> {
        let path = self.baseline_path(environment_id, profile)?;
        let text = fs::read_to_string(&path).map_err(|error| {
            if error.kind() == std::io::ErrorKind::NotFound {
                StorageError::BaselineMissing {
                    environment: environment_id.to_owned(),
                    profile: profile.to_owned(),
                }
            } else {
                StorageError::Io(error)
            }
        })?;
        let baseline: Baseline =
            serde_json::from_str(&text).map_err(|error| StorageError::Corrupt {
                path: path.clone(),
                message: error.to_string(),
            })?;
        if baseline.schema_version != BASELINE_SCHEMA_VERSION {
            return Err(StorageError::UnsupportedBaseline(baseline.schema_version));
        }
        Ok(baseline)
    }

    /**
     * Resolve a baseline's exact run and confirm the stored identity matches.
     */
    pub fn baseline_run(&self, baseline: &Baseline) -> Result<StoredRun, StorageError> {
        let relative = safe_relative(&baseline.run_path)?;
        let path = self.root.join(relative);
        let run = self.load_run(&path)?;
        if run.run_id != baseline.run_id {
            return Err(StorageError::BaselineMismatch(baseline.run_id.clone()));
        }
        Ok(StoredRun { path, run })
    }

    /**
     * Return the baseline path after validating both path segments.
     */
    pub fn baseline_path(
        &self,
        environment_id: &str,
        profile: &str,
    ) -> Result<PathBuf, StorageError> {
        validate_text_identifier("environment", environment_id)
            .map_err(|error| StorageError::InvalidIdentifier(error.to_string()))?;
        validate_text_identifier("profile", profile)
            .map_err(|error| StorageError::InvalidIdentifier(error.to_string()))?;
        Ok(self
            .root
            .join("baselines")
            .join(environment_id)
            .join(format!("{profile}.json")))
    }
}

/// A rejected or unreadable storage operation.
#[derive(Debug, Error)]
pub enum StorageError {
    #[error("filesystem error: {0}")]
    Io(#[from] std::io::Error),
    #[error("result serialization failed: {0}")]
    Result(#[from] ResultError),
    #[error("invalid path-safe identifier: {0}")]
    InvalidIdentifier(String),
    #[error("a measurement already exists at {0}")]
    AlreadyExists(PathBuf),
    #[error("stored run is missing or unreadable at {path}: {message}")]
    Unreadable { path: PathBuf, message: String },
    #[error("stored run is corrupted at {path}: {message}")]
    Corrupt { path: PathBuf, message: String },
    #[error("no stored run has identifier {0}")]
    RunNotFound(String),
    #[error("more than one stored run has identifier {0}")]
    AmbiguousRun(String),
    #[error("no baseline is selected for environment {environment} profile {profile}")]
    BaselineMissing {
        environment: String,
        profile: String,
    },
    #[error("unsupported baseline schema version {0}")]
    UnsupportedBaseline(u32),
    #[error("baseline reference does not match stored run {0}")]
    BaselineMismatch(String),
    #[error("unsafe or escaping relative path: {0:?}")]
    UnsafePath(PathBuf),
}

impl From<serde_json::Error> for StorageError {
    fn from(error: serde_json::Error) -> Self {
        Self::Io(std::io::Error::other(error))
    }
}

fn safe_relative(path: &str) -> Result<PathBuf, StorageError> {
    let candidate = PathBuf::from(path);
    if candidate.is_absolute()
        || candidate
            .components()
            .any(|component| !matches!(component, Component::Normal(_)))
    {
        return Err(StorageError::UnsafePath(candidate));
    }
    Ok(candidate)
}

fn collect_json_files(directory: &Path, paths: &mut Vec<PathBuf>) -> Result<(), StorageError> {
    for entry in fs::read_dir(directory)? {
        let entry = entry?;
        let path = entry.path();
        let kind = entry.file_type()?;
        if kind.is_dir() {
            collect_json_files(&path, paths)?;
        } else if kind.is_file()
            && path.extension().is_some_and(|value| value == "json")
            && !path
                .file_name()
                .is_some_and(|name| name.to_string_lossy().starts_with('.'))
        {
            paths.push(path);
        }
    }
    Ok(())
}
