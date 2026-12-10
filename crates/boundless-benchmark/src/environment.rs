//! Non-privileged measurement environment metadata.

use std::path::Path;
use std::process::Command;

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::config::validate_text_identifier;

/// Machine and build facts used to judge measurement comparability.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Environment {
    pub id: String,
    pub os: Option<String>,
    pub os_version: Option<String>,
    pub kernel_version: Option<String>,
    pub architecture: Option<String>,
    pub cpu_model: Option<String>,
    #[serde(default)]
    pub cpu_vendor: Option<String>,
    pub logical_processors: Option<u32>,
    pub physical_cores: Option<u32>,
    pub available_memory_bytes: Option<u64>,
    pub rustc_version: Option<String>,
    pub rustc_host: Option<String>,
    pub rustc_target: Option<String>,
    #[serde(default)]
    pub target_features: Option<String>,
    pub build_profile: String,
    pub optimization: String,
    pub cargo_features: Vec<String>,
    pub compiler_flags: Option<String>,
    pub cpu_governor: Option<String>,
    pub cpu_affinity: Option<String>,
}

impl Environment {
    /**
     * Collect reliably available metadata without requiring elevation.
     *
     * Missing observations are represented as `None`; they are never
     * fabricated. No username, hostname, credentials, or secret environment
     * value is recorded.
     */
    pub fn collect(id: impl Into<String>) -> Result<Self, EnvironmentError> {
        let id = id.into();
        validate_text_identifier("environment", &id)
            .map_err(|error| EnvironmentError::InvalidIdentifier(error.to_string()))?;
        let os = Some(std::env::consts::OS.to_owned());
        let architecture = Some(std::env::consts::ARCH.to_owned());
        let (rustc_version, rustc_host) = rustc_identity();
        let target = nonempty(env!("BOUNDLESS_BENCHMARK_TARGET"));
        let build_profile =
            nonempty(env!("BOUNDLESS_BENCHMARK_PROFILE")).unwrap_or_else(|| "unknown".to_owned());
        let optimization = if cfg!(debug_assertions) {
            "debug (unoptimized assertions enabled)".to_owned()
        } else {
            format!("release profile: {build_profile}")
        };
        let cargo_features = env!("BOUNDLESS_BENCHMARK_FEATURES")
            .split(',')
            .filter(|feature| !feature.is_empty())
            .map(str::to_owned)
            .collect();
        Ok(Self {
            id,
            os,
            os_version: os_version(),
            kernel_version: kernel_version(),
            architecture,
            cpu_model: cpu_model(),
            cpu_vendor: cpu_vendor(),
            logical_processors: std::thread::available_parallelism()
                .ok()
                .and_then(|count| u32::try_from(count.get()).ok()),
            physical_cores: physical_cores(),
            available_memory_bytes: available_memory(),
            rustc_version,
            rustc_host,
            rustc_target: target,
            target_features: nonempty(env!("BOUNDLESS_BENCHMARK_TARGET_FEATURES")),
            build_profile,
            optimization,
            cargo_features,
            compiler_flags: nonempty(env!("BOUNDLESS_BENCHMARK_RUSTFLAGS")),
            cpu_governor: cpu_governor(),
            cpu_affinity: None,
        })
    }

    /**
     * Validate the stable identifier and required fields.
     */
    pub fn validate(&self) -> Result<(), EnvironmentError> {
        validate_text_identifier("environment", &self.id)
            .map_err(|error| EnvironmentError::InvalidIdentifier(error.to_string()))?;
        if self.build_profile.is_empty() || self.optimization.is_empty() {
            return Err(EnvironmentError::InvalidIdentifier(
                "empty build profile metadata".to_owned(),
            ));
        }
        Ok(())
    }

    /**
     * Report whether two environments are expected to produce comparable
     * measurements: same explicit identifier, operating system, architecture,
     * and CPU model when known.
     */
    pub fn is_compatible_with(&self, other: &Self) -> bool {
        self.id == other.id
            && self.os == other.os
            && self.architecture == other.architecture
            && self.cpu_model == other.cpu_model
    }
}

/// A rejected environment identifier or malformed metadata.
#[derive(Debug, Error)]
pub enum EnvironmentError {
    #[error("invalid environment metadata: {0}")]
    InvalidIdentifier(String),
}

/**
 * Read the compiler release and host from `rustc -vV`.
 */
fn rustc_identity() -> (Option<String>, Option<String>) {
    let Some(text) = command_output("rustc", &["-vV"]) else {
        return (None, None);
    };
    let mut release = None;
    let mut host = None;
    for line in text.lines() {
        if let Some(value) = line.strip_prefix("release: ") {
            release = Some(value.trim().to_owned());
        }
        if let Some(value) = line.strip_prefix("host: ") {
            host = Some(value.trim().to_owned());
        }
    }
    (release, host)
}

/**
 * Read a human-readable operating system version.
 */
fn os_version() -> Option<String> {
    match std::env::consts::OS {
        "linux" => std::fs::read_to_string("/etc/os-release")
            .ok()
            .and_then(|text| {
                text.lines()
                    .find_map(|line| line.strip_prefix("PRETTY_NAME="))
                    .map(|value| value.trim_matches('"').to_owned())
            })
            .or_else(|| std::fs::read_to_string("/proc/version").ok()),
        "macos" => command_output("sw_vers", &["-productVersion"]),
        _ => None,
    }
}

/**
 * Read the operating system kernel release.
 */
fn kernel_version() -> Option<String> {
    match std::env::consts::OS {
        "linux" | "android" | "macos" | "ios" | "freebsd" => command_output("uname", &["-r"]),
        _ => None,
    }
}

/**
 * Read a CPU marketing model string when the platform exposes one.
 */
fn cpu_model() -> Option<String> {
    match std::env::consts::OS {
        "linux" => std::fs::read_to_string("/proc/cpuinfo")
            .ok()
            .and_then(|text| {
                text.lines()
                    .find_map(|line| line.strip_prefix("model name"))
                    .and_then(|line| line.split_once(':'))
                    .map(|(_, value)| value.trim().to_owned())
            }),
        "macos" => command_output("sysctl", &["-n", "machdep.cpu.brand_string"]),
        "windows" => nonempty(
            std::env::var("PROCESSOR_IDENTIFIER")
                .unwrap_or_default()
                .as_str(),
        ),
        _ => None,
    }
}

/**
 * Read the CPU manufacturer when the platform exposes one.
 */
fn cpu_vendor() -> Option<String> {
    match std::env::consts::OS {
        "linux" => std::fs::read_to_string("/proc/cpuinfo")
            .ok()
            .and_then(|text| {
                text.lines()
                    .find_map(|line| line.strip_prefix("vendor_id"))
                    .and_then(|line| line.split_once(':'))
                    .map(|(_, value)| value.trim().to_owned())
            }),
        "macos" => command_output("sysctl", &["-n", "machdep.cpu.vendor"]),
        "windows" => nonempty(
            std::env::var("PROCESSOR_IDENTIFIER")
                .unwrap_or_default()
                .as_str(),
        )
        .and_then(|value| value.split_whitespace().next().map(str::to_owned)),
        _ => None,
    }
}

/**
 * Read the physical core count when directly available.
 */
fn physical_cores() -> Option<u32> {
    match std::env::consts::OS {
        "linux" => std::fs::read_to_string("/proc/cpuinfo")
            .ok()
            .and_then(|text| {
                let mut pairs = std::collections::BTreeSet::new();
                let mut physical = None;
                let mut core = None;
                for line in text.lines().chain(std::iter::once("")) {
                    if let Some((key, value)) = line.split_once(':') {
                        match key.trim() {
                            "physical id" => physical = Some(value.trim().to_owned()),
                            "core id" => core = Some(value.trim().to_owned()),
                            _ => {}
                        }
                    } else if line.is_empty()
                        && let (Some(physical), Some(core)) = (physical.take(), core.take())
                    {
                        pairs.insert((physical, core));
                    }
                }
                u32::try_from(pairs.len().max(1)).ok()
            }),
        "macos" => command_output("sysctl", &["-n", "hw.physicalcpu"])
            .and_then(|value| value.trim().parse().ok()),
        _ => None,
    }
}

/**
 * Read total physical memory, which is not the same as currently available memory.
 */
fn available_memory() -> Option<u64> {
    match std::env::consts::OS {
        "linux" => std::fs::read_to_string("/proc/meminfo")
            .ok()
            .and_then(|text| {
                text.lines()
                    .find_map(|line| line.strip_prefix("MemAvailable:"))
                    .or_else(|| text.lines().find_map(|line| line.strip_prefix("MemTotal:")))
                    .and_then(|value| value.split_whitespace().next())
                    .and_then(|value| value.parse::<u64>().ok())
                    .and_then(|kilobytes| kilobytes.checked_mul(1024))
            }),
        "macos" => command_output("sysctl", &["-n", "hw.memsize"])
            .and_then(|value| value.trim().parse().ok()),
        _ => None,
    }
}

/**
 * Read a CPU frequency governor when the kernel exposes one.
 */
fn cpu_governor() -> Option<String> {
    std::fs::read_to_string("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor")
        .ok()
        .map(|value| value.trim().to_owned())
        .filter(|value| !value.is_empty())
}

/**
 * Run one command and return trimmed standard output on success.
 */
fn command_output(program: &str, arguments: &[&str]) -> Option<String> {
    let output = Command::new(program).args(arguments).output().ok()?;
    if !output.status.success() {
        return None;
    }
    nonempty(&String::from_utf8(output.stdout).ok()?)
}

/**
 * Convert an empty string into an unavailable observation.
 */
fn nonempty(value: &str) -> Option<String> {
    let trimmed = value.trim();
    (!trimmed.is_empty()).then(|| trimmed.to_owned())
}

/**
 * Report whether a path exists without requiring read permission.
 */
#[allow(dead_code)]
fn path_exists(path: impl AsRef<Path>) -> bool {
    path.as_ref().exists()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn collects_local_environment() {
        let environment = Environment::collect("test-machine").expect("environment");
        assert_eq!(environment.id, "test-machine");
        assert!(environment.os.is_some());
        assert!(environment.architecture.is_some());
        assert!(environment.validate().is_ok());
    }

    #[test]
    fn identifies_compatible_environments() {
        let environment = Environment::collect("bench").expect("environment");
        assert!(environment.is_compatible_with(&environment));
        let mut other = environment.clone();
        other.id = "other".to_owned();
        assert!(!environment.is_compatible_with(&other));
    }

    #[test]
    fn rejects_unsafe_environment_identifier() {
        assert!(Environment::collect("../escape").is_err());
    }

    #[test]
    fn reads_legacy_metadata_without_new_optional_fields() {
        let environment = Environment::collect("legacy").expect("environment");
        let mut value = serde_json::to_value(&environment).expect("serialize");
        let object = value.as_object_mut().expect("object");
        object.remove("cpu_vendor");
        object.remove("target_features");
        let decoded: Environment = serde_json::from_value(value).expect("legacy decode");
        assert!(decoded.cpu_vendor.is_none());
        assert!(decoded.target_features.is_none());
        assert_eq!(decoded.id, environment.id);
    }
}
