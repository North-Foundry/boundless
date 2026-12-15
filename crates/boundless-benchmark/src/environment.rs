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
    /// User supplied stable identifier used to group comparable measurement environments.
    pub id: String,
    /// Operating system name reported by the Rust target, when available.
    pub os: Option<String>,
    /// Operating system product version or descriptive release string, if observable.
    pub os_version: Option<String>,
    /// Kernel release reported by the operating system, if available.
    pub kernel_version: Option<String>,
    /// Target CPU architecture reported by Rust.
    pub architecture: Option<String>,
    /// CPU marketing model reported by the platform, if available.
    pub cpu_model: Option<String>,
    #[serde(default)]
    /// CPU manufacturer identifier reported by the platform, if available.
    pub cpu_vendor: Option<String>,
    /// Available logical processor count reported to the process, if known.
    pub logical_processors: Option<u32>,
    /// Physical CPU core count reported by the platform, if known.
    pub physical_cores: Option<u32>,
    /// System memory in bytes; falls back to total memory on platforms without an available count.
    pub available_memory_bytes: Option<u64>,
    /// Rust compiler release reported by rustc, if available.
    pub rustc_version: Option<String>,
    /// Host target triple reported by rustc, if available.
    pub rustc_host: Option<String>,
    /// Target triple recorded when the benchmark was built, if available.
    pub rustc_target: Option<String>,
    #[serde(default)]
    /// CPU target features recorded at build time, if available.
    pub target_features: Option<String>,
    /// Cargo build profile recorded for the benchmark executable.
    pub build_profile: String,
    /// Description of the build optimization mode used in comparisons.
    pub optimization: String,
    /// Cargo features enabled when building the executable.
    pub cargo_features: Vec<String>,
    /// Compiler flags recorded at build time, if available.
    pub compiler_flags: Option<String>,
    /// Observed CPU frequency governor, if exposed by the platform.
    pub cpu_governor: Option<String>,
    /// Recorded CPU affinity description, if supplied.
    pub cpu_affinity: Option<String>,
    /// CPU instruction-set extensions exposed by the platform, if available.
    #[serde(default)]
    pub cpu_extensions: Option<String>,
    /// Current CPU frequency in whole megahertz, if exposed by the platform.
    #[serde(default)]
    pub cpu_frequency_mhz: Option<u32>,
    /// Maximum CPU frequency in whole megahertz, if exposed by the platform.
    #[serde(default)]
    pub cpu_max_frequency_mhz: Option<u32>,
    /// Best-effort system load averages at measurement time, if observable.
    #[serde(default)]
    pub system_load_average: Option<String>,
}

/// One reason two environment records are not safely comparable.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CompatibilityReason {
    /// The explicit environment identifiers differ.
    DifferentEnvironmentIdentifier,
    /// Operating system names or versions differ.
    DifferentOperatingSystem,
    /// Kernel releases differ.
    DifferentKernel,
    /// Target architectures differ.
    DifferentArchitecture,
    /// CPU marketing models differ.
    DifferentCpuModel,
    /// CPU vendors differ.
    DifferentCpuVendor,
    /// Logical or physical processor counts differ.
    DifferentProcessorCount,
    /// Rust compiler versions differ.
    DifferentCompiler,
    /// Compilation targets or hosts differ.
    DifferentCompilerTarget,
    /// Emitted target features differ.
    DifferentTargetFeatures,
    /// Build profiles or optimization descriptions differ.
    DifferentBuildProfile,
    /// Cargo feature selections differ.
    DifferentCargoFeatures,
    /// Compiler flags differ.
    DifferentCompilerFlags,
    /// Runtime CPU governor or affinity observations differ.
    DifferentRuntimeEnvironment,
    /// Observed CPU instruction-set extensions differ.
    DifferentCpuExtensions,
    /// A relevant observation is missing on one side of the comparison.
    IncompleteMetadata,
}

/// Result of comparing two environment records.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CompatibilityReport {
    reasons: Vec<CompatibilityReason>,
    warnings: Vec<String>,
}

impl CompatibilityReport {
    /// Return whether no comparability reason was found.
    pub fn is_compatible(&self) -> bool {
        self.reasons.is_empty()
    }

    /// Borrow every observed difference or uncertainty.
    pub fn reasons(&self) -> &[CompatibilityReason] {
        &self.reasons
    }

    /// Advisory environmental differences that do not by themselves make two
    /// records incompatible but can affect timing comparisons.
    pub fn warnings(&self) -> &[String] {
        &self.warnings
    }
}

impl Environment {
    /// Collect reliably available metadata without requiring elevation.
    ///
    /// Missing observations are represented as `None`; they are never
    /// fabricated. No username, hostname, credentials, or secret environment
    /// value is recorded.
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
            cpu_affinity: cpu_affinity(),
            cpu_extensions: cpu_extensions(),
            cpu_frequency_mhz: cpu_frequency_mhz(),
            cpu_max_frequency_mhz: cpu_max_frequency_mhz(),
            system_load_average: system_load_average(),
        })
    }

    /// Validate the stable identifier and required fields.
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

    /// Report whether two environments are expected to produce comparable
    /// measurements under the full structured compatibility policy.
    pub fn is_compatible_with(&self, other: &Self) -> bool {
        self.compatibility_with(other).is_compatible()
    }

    /// Compare hardware identity, build configuration and the runtime
    /// environment, reporting every reason that prevents a trusted comparison.
    ///
    /// A field observed on only one side reports `IncompleteMetadata`; missing
    /// optional fields are never treated as confirmed equality with a newly
    /// observed value. Two records that both omit the same optional field remain
    /// comparable when every observed field agrees.
    pub fn compatibility_with(&self, other: &Self) -> CompatibilityReport {
        let mut reasons = Vec::new();
        if self.id != other.id {
            reasons.push(CompatibilityReason::DifferentEnvironmentIdentifier);
        }
        if self.os != other.os {
            reasons.push(CompatibilityReason::DifferentOperatingSystem);
        }
        if optional_difference(&self.os_version, &other.os_version) {
            reasons.push(CompatibilityReason::DifferentOperatingSystem);
        }
        if optional_difference(&self.kernel_version, &other.kernel_version) {
            reasons.push(CompatibilityReason::DifferentKernel);
        }
        if self.architecture != other.architecture {
            reasons.push(CompatibilityReason::DifferentArchitecture);
        }
        if optional_difference(&self.cpu_model, &other.cpu_model) {
            reasons.push(CompatibilityReason::DifferentCpuModel);
        }
        if optional_difference(&self.cpu_vendor, &other.cpu_vendor) {
            reasons.push(CompatibilityReason::DifferentCpuVendor);
        }
        if matches!(
            (&self.logical_processors, &other.logical_processors),
            (Some(left), Some(right)) if left != right
        ) || matches!(
            (&self.physical_cores, &other.physical_cores),
            (Some(left), Some(right)) if left != right
        ) {
            reasons.push(CompatibilityReason::DifferentProcessorCount);
        }
        if optional_difference(&self.rustc_version, &other.rustc_version) {
            reasons.push(CompatibilityReason::DifferentCompiler);
        }
        if optional_difference(&self.rustc_host, &other.rustc_host)
            || optional_difference(&self.rustc_target, &other.rustc_target)
        {
            reasons.push(CompatibilityReason::DifferentCompilerTarget);
        }
        if optional_difference(&self.target_features, &other.target_features) {
            reasons.push(CompatibilityReason::DifferentTargetFeatures);
        }
        if self.build_profile != other.build_profile || self.optimization != other.optimization {
            reasons.push(CompatibilityReason::DifferentBuildProfile);
        }
        if self.cargo_features != other.cargo_features {
            reasons.push(CompatibilityReason::DifferentCargoFeatures);
        }
        if optional_difference(&self.compiler_flags, &other.compiler_flags) {
            reasons.push(CompatibilityReason::DifferentCompilerFlags);
        }
        if optional_difference(&self.cpu_governor, &other.cpu_governor)
            || optional_difference(&self.cpu_affinity, &other.cpu_affinity)
        {
            reasons.push(CompatibilityReason::DifferentRuntimeEnvironment);
        }
        if optional_difference(&self.cpu_extensions, &other.cpu_extensions) {
            reasons.push(CompatibilityReason::DifferentCpuExtensions);
        }
        if incomplete(&self.os_version, &other.os_version)
            || incomplete(&self.kernel_version, &other.kernel_version)
            || incomplete(&self.cpu_model, &other.cpu_model)
            || incomplete(&self.cpu_vendor, &other.cpu_vendor)
            || self.logical_processors.is_some() != other.logical_processors.is_some()
            || self.physical_cores.is_some() != other.physical_cores.is_some()
            || incomplete(&self.rustc_version, &other.rustc_version)
            || incomplete(&self.rustc_host, &other.rustc_host)
            || incomplete(&self.rustc_target, &other.rustc_target)
            || incomplete(&self.target_features, &other.target_features)
            || incomplete(&self.compiler_flags, &other.compiler_flags)
            || incomplete(&self.cpu_governor, &other.cpu_governor)
            || incomplete(&self.cpu_extensions, &other.cpu_extensions)
        {
            reasons.push(CompatibilityReason::IncompleteMetadata);
        }
        let mut warnings = Vec::new();
        if matches!((&self.cpu_frequency_mhz, &other.cpu_frequency_mhz), (Some(left), Some(right)) if left != right)
        {
            warnings.push("CPU frequency differs".to_owned());
        }
        if let (Some(left), Some(right)) = (&self.system_load_average, &other.system_load_average)
            && left != right
        {
            warnings.push("system load average differs".to_owned());
        }
        if self.cpu_max_frequency_mhz.is_some() != other.cpu_max_frequency_mhz.is_some() {
            warnings.push("maximum CPU frequency is only partially observed".to_owned());
        }
        let mut unique = Vec::with_capacity(reasons.len());
        for reason in reasons {
            if !unique.contains(&reason) {
                unique.push(reason);
            }
        }
        CompatibilityReport {
            reasons: unique,
            warnings,
        }
    }
}

/**
 * Report a definite difference between two optional observations.
 */
fn optional_difference(left: &Option<String>, right: &Option<String>) -> bool {
    matches!((left, right), (Some(left), Some(right)) if left != right)
}

/**
 * Report an observation that exists on exactly one side.
 */
fn incomplete(left: &Option<String>, right: &Option<String>) -> bool {
    left.is_some() != right.is_some()
}

/// A rejected environment identifier or malformed metadata.
#[derive(Debug, Error)]
pub enum EnvironmentError {
    #[error("invalid environment metadata: {0}")]
    /// The environment identifier or required build metadata failed validation.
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
 * Read exposed CPU feature flags in a stable order.
 */
fn cpu_extensions() -> Option<String> {
    match std::env::consts::OS {
        "linux" => std::fs::read_to_string("/proc/cpuinfo")
            .ok()
            .and_then(|text| {
                text.lines()
                    .find_map(|line| line.strip_prefix("flags"))
                    .and_then(|line| line.split_once(':'))
                    .map(|(_, value)| value.split_whitespace().collect::<Vec<_>>().join(","))
            }),
        "macos" => {
            let parts = [
                command_output("sysctl", &["-n", "machdep.cpu.features"]),
                command_output("sysctl", &["-n", "machdep.cpu.leaf7_features"]),
            ];
            let joined = parts.into_iter().flatten().collect::<Vec<_>>().join(" ");
            nonempty(&joined)
        }
        "windows" => nonempty(
            std::env::var("PROCESSOR_IDENTIFIER")
                .unwrap_or_default()
                .as_str(),
        ),
        _ => None,
    }
}

/**
 * Read the currently reported CPU frequency, when the platform exposes it.
 */
fn cpu_frequency_mhz() -> Option<u32> {
    match std::env::consts::OS {
        "linux" => first_frequency_mhz(&[
            "/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq",
            "/sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_cur_freq",
        ]),
        "macos" => command_output("sysctl", &["-n", "hw.cpufrequency"])
            .and_then(|value| value.trim().parse::<u64>().ok())
            .and_then(|hertz| u32::try_from(hertz / 1_000_000).ok()),
        _ => None,
    }
}

/**
 * Read the highest nominal CPU frequency, when the platform exposes it.
 */
fn cpu_max_frequency_mhz() -> Option<u32> {
    match std::env::consts::OS {
        "linux" => first_frequency_mhz(&[
            "/sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_max_freq",
            "/sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq",
        ]),
        "macos" => command_output("sysctl", &["-n", "hw.cpufrequency_max"])
            .and_then(|value| value.trim().parse::<u64>().ok())
            .and_then(|hertz| u32::try_from(hertz / 1_000_000).ok()),
        _ => None,
    }
}

fn first_frequency_mhz(paths: &[&str]) -> Option<u32> {
    for path in paths {
        if let Ok(text) = std::fs::read_to_string(path)
            && let Ok(kilohertz) = text.trim().parse::<u64>()
        {
            return u32::try_from(kilohertz / 1_000).ok();
        }
    }
    None
}

/**
 * Read the allowed CPU set for the current process without changing affinity.
 */
fn cpu_affinity() -> Option<String> {
    match std::env::consts::OS {
        "linux" => std::fs::read_to_string("/proc/self/status")
            .ok()
            .and_then(|text| {
                text.lines()
                    .find_map(|line| line.strip_prefix("Cpus_allowed_list:"))
                    .map(|value| value.trim().to_owned())
            })
            .filter(|value| !value.is_empty()),
        _ => None,
    }
}

/**
 * Read recent system load averages as an advisory environmental observation.
 */
fn system_load_average() -> Option<String> {
    match std::env::consts::OS {
        "linux" => std::fs::read_to_string("/proc/loadavg")
            .ok()
            .and_then(|text| {
                let fields: Vec<&str> = text.split_whitespace().take(3).collect();
                (fields.len() == 3).then(|| fields.join(" "))
            }),
        "macos" => command_output("sysctl", &["-n", "vm.loadavg"]).map(|value| {
            value
                .trim_matches(|c| c == '{' || c == '}' || c == ' ')
                .to_owned()
        }),
        _ => None,
    }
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

    /**
     * Return a deterministic environment with every optional field populated.
     */
    fn complete() -> Environment {
        let mut environment = Environment::collect("bench").expect("environment");
        environment.os = Some("macos".to_owned());
        environment.os_version = Some("14.0".to_owned());
        environment.kernel_version = Some("23.0".to_owned());
        environment.architecture = Some("aarch64".to_owned());
        environment.cpu_model = Some("test-cpu".to_owned());
        environment.cpu_vendor = Some("test-vendor".to_owned());
        environment.logical_processors = Some(8);
        environment.physical_cores = Some(4);
        environment.rustc_version = Some("1.99.0".to_owned());
        environment.rustc_host = Some("aarch64-apple-darwin".to_owned());
        environment.rustc_target = Some("aarch64-apple-darwin".to_owned());
        environment.target_features = Some("neon".to_owned());
        environment.build_profile = "release".to_owned();
        environment.optimization = "release profile: release".to_owned();
        environment.compiler_flags = Some("-C target-cpu=native".to_owned());
        environment.cpu_governor = Some("performance".to_owned());
        environment.cpu_affinity = Some("0-7".to_owned());
        environment
    }

    /**
     * Verify that every structured comparability dimension is reported.
     */
    #[test]
    fn reports_structured_compatibility_reasons() {
        let environment = complete();
        assert!(environment.compatibility_with(&environment).is_compatible());

        type Mutation = Box<dyn Fn(&mut Environment)>;
        let cases: Vec<(CompatibilityReason, Mutation)> = vec![
            (
                CompatibilityReason::DifferentEnvironmentIdentifier,
                Box::new(|other| other.id = "other".to_owned()),
            ),
            (
                CompatibilityReason::DifferentCpuModel,
                Box::new(|other| other.cpu_model = Some("other-cpu".to_owned())),
            ),
            (
                CompatibilityReason::DifferentArchitecture,
                Box::new(|other| other.architecture = Some("x86_64".to_owned())),
            ),
            (
                CompatibilityReason::DifferentCompiler,
                Box::new(|other| other.rustc_version = Some("1.98.0".to_owned())),
            ),
            (
                CompatibilityReason::DifferentCompilerFlags,
                Box::new(|other| other.compiler_flags = Some("-C opt-level=2".to_owned())),
            ),
            (
                CompatibilityReason::DifferentTargetFeatures,
                Box::new(|other| other.target_features = Some("sve".to_owned())),
            ),
            (
                CompatibilityReason::DifferentBuildProfile,
                Box::new(|other| other.build_profile = "debug".to_owned()),
            ),
            (
                CompatibilityReason::DifferentKernel,
                Box::new(|other| other.kernel_version = Some("24.0".to_owned())),
            ),
            (
                CompatibilityReason::DifferentRuntimeEnvironment,
                Box::new(|other| other.cpu_governor = Some("powersave".to_owned())),
            ),
            (
                CompatibilityReason::DifferentProcessorCount,
                Box::new(|other| other.logical_processors = Some(16)),
            ),
        ];
        for (expected, mutation) in cases {
            let mut other = environment.clone();
            mutation(&mut other);
            let report = environment.compatibility_with(&other);
            assert!(!report.is_compatible(), "{expected:?}");
            assert!(report.reasons().contains(&expected), "{expected:?}");
            assert!(!environment.is_compatible_with(&other));
        }
    }

    /**
     * Verify that missing optional metadata is distinguished from confirmed equality.
     */
    #[test]
    fn distinguishes_missing_metadata_from_equality() {
        let complete = complete();
        let mut incomplete = complete.clone();
        incomplete.cpu_vendor = None;
        incomplete.target_features = None;
        incomplete.compiler_flags = None;
        incomplete.cpu_governor = None;
        let report = complete.compatibility_with(&incomplete);
        assert!(!report.is_compatible());
        assert!(
            report
                .reasons()
                .contains(&CompatibilityReason::IncompleteMetadata)
        );
        // Two records with the same missing fields remain comparable when all
        // observed values agree.
        assert!(incomplete.compatibility_with(&incomplete).is_compatible());
    }

    #[test]
    fn reads_metadata_without_optional_fields() {
        let environment = Environment::collect("older-metadata").expect("environment");
        let mut value = serde_json::to_value(&environment).expect("serialize");
        let object = value.as_object_mut().expect("object");
        object.remove("cpu_vendor");
        object.remove("target_features");
        let decoded: Environment = serde_json::from_value(value).expect("optional decode");
        assert!(decoded.cpu_vendor.is_none());
        assert!(decoded.target_features.is_none());
        assert_eq!(decoded.id, environment.id);
    }
}
