//! Build-time Git revision metadata and UTC timestamps.

use std::time::{Duration, SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};
use thiserror::Error;

/// The source revision compiled into this benchmark executable.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Revision {
    /// Git object identifier, or the literal unknown when the revision was unavailable.
    pub commit: String,
    /// Git object hash format, such as sha1 or sha256, when recorded.
    pub object_format: Option<String>,
    /// Branch name captured at build time, if available.
    pub branch: Option<String>,
    /// Whether the source tree had uncommitted changes at build time.
    pub dirty: bool,
    /// Whether the build script successfully identified the source revision.
    pub known: bool,
}

impl Revision {
    /// Read revision metadata captured by the build script.
    pub fn from_build() -> Self {
        let known = env!("BOUNDLESS_BENCHMARK_GIT_KNOWN") == "true";
        Self {
            commit: env!("BOUNDLESS_BENCHMARK_GIT_COMMIT").to_owned(),
            object_format: optional(env!("BOUNDLESS_BENCHMARK_GIT_OBJECT_FORMAT")),
            branch: optional(env!("BOUNDLESS_BENCHMARK_GIT_BRANCH")),
            dirty: env!("BOUNDLESS_BENCHMARK_GIT_DIRTY") == "true",
            known,
        }
    }

    /// Validate an opaque revision identifier without assuming SHA-1 length.
    pub fn validate(&self) -> Result<(), RevisionError> {
        if self.known {
            if !(4..=128).contains(&self.commit.len())
                || !self
                    .commit
                    .chars()
                    .all(|character| character.is_ascii_hexdigit())
            {
                return Err(RevisionError::InvalidCommit(self.commit.clone()));
            }
            if let Some(format) = &self.object_format
                && format != "sha1"
                && format != "sha256"
            {
                return Err(RevisionError::InvalidObjectFormat(format.clone()));
            }
        } else if self.commit != "unknown" {
            return Err(RevisionError::UnknownCommitMismatch(self.commit.clone()));
        }
        if let Some(branch) = &self.branch
            && (branch.is_empty() || branch.len() > 255)
        {
            return Err(RevisionError::InvalidBranch(branch.clone()));
        }
        Ok(())
    }

    /// Return a short prefix suitable for an identifier.
    pub fn short_commit(&self) -> &str {
        &self.commit[..self.commit.len().min(12)]
    }
}

/// A rejected revision record.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum RevisionError {
    #[error("invalid Git commit identifier: {0:?}")]
    /// A known revision lacks a hexadecimal identifier of an accepted length.
    InvalidCommit(String),
    #[error("unsupported Git object format: {0}")]
    /// The recorded object format is neither sha1 nor sha256.
    InvalidObjectFormat(String),
    #[error("unknown revision must use the commit value \"unknown\", got {0:?}")]
    /// A revision marked unknown used a commit value other than the unknown sentinel.
    UnknownCommitMismatch(String),
    #[error("invalid branch name: {0:?}")]
    /// The recorded branch name is empty or longer than 255 bytes.
    InvalidBranch(String),
}

/// Generate a path segment from UTC time, the commit prefix, process ID and epoch nanoseconds.
/// Times before the Unix epoch are treated as the epoch.
pub fn generate_run_id(revision: &Revision, now: SystemTime) -> String {
    let nanos = now
        .duration_since(UNIX_EPOCH)
        .unwrap_or(Duration::ZERO)
        .as_nanos();
    let process = std::process::id();
    format!(
        "{}-{}-{process}-{nanos}",
        format_utc(now).replace([':', '-'], ""),
        revision.short_commit()
    )
}

/// Format a system time as an RFC 3339 UTC timestamp with second precision.
/// Times before the Unix epoch are formatted as the epoch.
pub fn format_utc(time: SystemTime) -> String {
    let seconds = time
        .duration_since(UNIX_EPOCH)
        .unwrap_or(Duration::ZERO)
        .as_secs();
    let days = i64::try_from(seconds / 86_400).unwrap_or(0);
    let seconds_of_day = seconds % 86_400;
    let (year, month, day) = civil_from_days(days);
    format!(
        "{year:04}-{month:02}-{day:02}T{:02}:{:02}:{:02}Z",
        seconds_of_day / 3_600,
        (seconds_of_day % 3_600) / 60,
        seconds_of_day % 60
    )
}

/**
 * Convert days since the Unix epoch to a Gregorian civil date.
 */
fn civil_from_days(days: i64) -> (i64, u32, u32) {
    let shifted = days + 719_468;
    let era = shifted.div_euclid(146_097);
    let day_of_era = shifted - era * 146_097;
    let year_of_era =
        (day_of_era - day_of_era / 1_460 + day_of_era / 36_524 - day_of_era / 146_096) / 365;
    let mut year = year_of_era + era * 400;
    let day_of_year = day_of_era - (365 * year_of_era + year_of_era / 4 - year_of_era / 100);
    let month_prime = (5 * day_of_year + 2) / 153;
    let day = day_of_year - (153 * month_prime + 2) / 5 + 1;
    let month = month_prime + if month_prime < 10 { 3 } else { -9 };
    year += i64::from(month <= 2);
    (year, month as u32, day as u32)
}

/**
 * Convert an empty build-script value into an unavailable observation.
 */
fn optional(value: &str) -> Option<String> {
    (!value.trim().is_empty()).then(|| value.trim().to_owned())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn revision(commit: &str, format: &str) -> Revision {
        Revision {
            commit: commit.to_owned(),
            object_format: Some(format.to_owned()),
            branch: Some("main".to_owned()),
            dirty: false,
            known: true,
        }
    }

    #[test]
    fn accepts_sha1_and_sha256_identifiers() {
        assert!(
            revision("0123456789abcdef0123456789abcdef01234567", "sha1")
                .validate()
                .is_ok()
        );
        assert!(
            revision(
                "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef",
                "sha256"
            )
            .validate()
            .is_ok()
        );
    }

    #[test]
    fn accepts_unknown_revision() {
        let revision = Revision {
            commit: "unknown".to_owned(),
            object_format: None,
            branch: None,
            dirty: false,
            known: false,
        };
        assert!(revision.validate().is_ok());
        assert_eq!(revision.short_commit(), "unknown");
    }

    #[test]
    fn rejects_invalid_commit() {
        assert!(revision("not-a-commit", "sha1").validate().is_err());
    }

    #[test]
    fn formats_known_timestamps() {
        assert_eq!(format_utc(UNIX_EPOCH), "1970-01-01T00:00:00Z");
        assert_eq!(
            format_utc(UNIX_EPOCH + Duration::from_secs(1_700_000_000)),
            "2023-11-14T22:13:20Z"
        );
    }

    #[test]
    fn build_revision_is_valid() {
        Revision::from_build().validate().expect("build revision");
    }
}
