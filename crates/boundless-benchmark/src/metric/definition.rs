use std::collections::BTreeMap;
use std::fmt;

use serde::{Deserialize, Serialize};

use super::summary::MetricError;

/// Schema version of metric documents embedded in benchmark reports.
pub const METRIC_SCHEMA_VERSION: u32 = 1;

/// Measurement family or instrumentation mode for a metric.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MetricMode {
    /// Time per operation or sample.
    Latency,
    /// Rate of completed operations or processed data.
    Throughput,
    /// Allocation counts and traffic measured by instrumentation.
    Allocations,
    /// Memory usage measurements in declared units.
    Memory,
    /// Workload specific measurements or counters.
    Workload,
    /// A benchmark defined measurement mode.
    Custom,
}

impl MetricMode {
    /// Parse a mode name from CLI or declarative definition text.
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "latency" => Some(Self::Latency),
            "throughput" => Some(Self::Throughput),
            "allocations" => Some(Self::Allocations),
            "memory" => Some(Self::Memory),
            "workload" => Some(Self::Workload),
            "custom" => Some(Self::Custom),
            _ => None,
        }
    }

    /// Return the stable lowercase mode name.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Latency => "latency",
            Self::Throughput => "throughput",
            Self::Allocations => "allocations",
            Self::Memory => "memory",
            Self::Workload => "workload",
            Self::Custom => "custom",
        }
    }

    /// Return whether this mode measures elapsed time or a rate derived from it.
    pub fn is_timing(self) -> bool {
        matches!(self, Self::Latency | Self::Throughput)
    }

    /// Return whether this mode is expected to be deterministic under one build.
    pub fn is_deterministic(self) -> bool {
        matches!(self, Self::Allocations | Self::Memory | Self::Workload)
    }
}

/// Whether repeated observations are expected to vary statistically.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MetricReliability {
    /// Observations vary; sample count and relative error govern significance.
    #[default]
    Statistical,
    /// Observations are deterministic under a fixed build and environment.
    Deterministic,
}

/// Aggregation rule applied to raw observations before comparison.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MetricAggregation {
    /// Use the sole observation; multiple samples are rejected.
    Single,
    /// Use the arithmetic mean of observations.
    Mean,
    /// Use the nearest rank median.
    Median,
    /// Use the smallest observation.
    Minimum,
    /// Use the largest observation.
    Maximum,
    /// Use the sum of observations.
    Sum,
}

impl MetricAggregation {
    /// Parse an aggregation name.
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "single" => Some(Self::Single),
            "mean" => Some(Self::Mean),
            "median" => Some(Self::Median),
            "minimum" | "min" => Some(Self::Minimum),
            "maximum" | "max" => Some(Self::Maximum),
            "sum" => Some(Self::Sum),
            _ => None,
        }
    }
}

/// Physical unit of a metric value.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MetricUnit {
    /// Time in billionths of a second.
    Nanoseconds,
    /// Time in millionths of a second.
    Microseconds,
    /// Time in thousandths of a second.
    Milliseconds,
    /// Time in seconds.
    Seconds,
    /// Storage size in bytes.
    Bytes,
    /// Number of occurrences or items.
    Count,
    /// Completed operations per second.
    OperationsPerSecond,
    /// Processed bytes per second.
    BytesPerSecond,
    /// Dimensionless ratio, where one represents unity.
    Ratio,
    /// Percentage on a scale where 100 represents unity.
    Percent,
    /// A unit identified by the supplied nonempty symbol.
    Custom(String),
}

impl MetricUnit {
    /// Return a compact human-readable unit symbol.
    pub fn symbol(&self) -> &str {
        match self {
            Self::Nanoseconds => "ns",
            Self::Microseconds => "us",
            Self::Milliseconds => "ms",
            Self::Seconds => "s",
            Self::Bytes => "B",
            Self::Count => "count",
            Self::OperationsPerSecond => "ops/s",
            Self::BytesPerSecond => "B/s",
            Self::Ratio => "ratio",
            Self::Percent => "%",
            Self::Custom(symbol) => symbol,
        }
    }

    /// Validate custom unit symbols.
    pub fn validate(&self) -> Result<(), MetricError> {
        if let Self::Custom(symbol) = self
            && symbol.trim().is_empty()
        {
            return Err(MetricError::InvalidUnit(
                "custom unit must not be empty".to_owned(),
            ));
        }
        Ok(())
    }

    /// Convert a value between compatible time units.
    ///
    /// Identical units convert without precision loss. Conversion between
    /// different non-time units returns `None`; the reporting layer explicitly
    /// marks those metrics as not comparable rather than guessing a scale.
    pub fn convert(value: f64, from: Self, to: Self) -> Option<f64> {
        if !value.is_finite() {
            return None;
        }
        if from == to {
            return Some(value);
        }
        let from_seconds = time_seconds_factor(&from)?;
        let to_seconds = time_seconds_factor(&to)?;
        Some(value * from_seconds / to_seconds)
    }
}

fn time_seconds_factor(unit: &MetricUnit) -> Option<f64> {
    match unit {
        MetricUnit::Nanoseconds => Some(1e-9),
        MetricUnit::Microseconds => Some(1e-6),
        MetricUnit::Milliseconds => Some(1e-3),
        MetricUnit::Seconds => Some(1.0),
        _ => None,
    }
}

impl fmt::Display for MetricUnit {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(self.symbol())
    }
}

/// Whether a metric improves when its value decreases, increases, or is
/// informational only.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MetricDirection {
    /// A decrease represents an improvement.
    LowerIsBetter,
    /// An increase represents an improvement.
    HigherIsBetter,
    /// The metric has no declared performance preference.
    Neutral,
}

impl MetricDirection {
    /// Return whether the direction has a performance polarity.
    pub fn is_performance_direction(self) -> bool {
        !matches!(self, Self::Neutral)
    }

    /// Interpret a positive candidate-minus-baseline difference as regression.
    pub fn is_regression(self, delta: f64) -> bool {
        match self {
            Self::LowerIsBetter => delta > 0.0,
            Self::HigherIsBetter => delta < 0.0,
            Self::Neutral => false,
        }
    }

    /// Return positive magnitude when `delta` improves the metric.
    pub fn improvement_delta(self, delta: f64) -> f64 {
        match self {
            Self::LowerIsBetter => -delta,
            Self::HigherIsBetter => delta,
            Self::Neutral => 0.0,
        }
    }
}

/// Absolute and relative tolerance plus a statistical noise guard.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MetricTolerance {
    /// Relative tolerance as a fraction, for example `0.10` for ten percent.
    pub relative: f64,
    /// Absolute tolerance in the metric's declared unit.
    pub absolute: f64,
    /// Normal-distribution multiplier for combined standard error.
    /// Zero disables the statistical noise guard.
    #[serde(default = "default_confidence_multiplier")]
    pub confidence_multiplier: f64,
}

fn default_confidence_multiplier() -> f64 {
    1.96
}

impl MetricTolerance {
    /// Construct and validate a tolerance.
    pub fn new(
        relative: f64,
        absolute: f64,
        confidence_multiplier: f64,
    ) -> Result<Self, MetricError> {
        let tolerance = Self {
            relative,
            absolute,
            confidence_multiplier,
        };
        tolerance.validate()?;
        Ok(tolerance)
    }

    /// Exact equality tolerance for deterministic counts and memory metrics.
    pub fn exact() -> Self {
        Self {
            relative: 0.0,
            absolute: 0.0,
            confidence_multiplier: 0.0,
        }
    }

    /// Default noise-aware tolerance for timing and throughput metrics.
    pub fn noisy(relative: f64) -> Self {
        Self {
            relative,
            absolute: 0.0,
            confidence_multiplier: 1.96,
        }
    }

    /// Central default tolerance for timing and throughput metrics.
    pub fn default_timing() -> Self {
        Self::noisy(DEFAULT_TIMING_RELATIVE_TOLERANCE)
    }

    /// Reject negative or nonfinite tolerances.
    pub fn validate(&self) -> Result<(), MetricError> {
        if !self.relative.is_finite()
            || !self.absolute.is_finite()
            || !self.confidence_multiplier.is_finite()
            || self.relative < 0.0
            || self.absolute < 0.0
            || self.confidence_multiplier < 0.0
        {
            return Err(MetricError::InvalidTolerance {
                relative: self.relative,
                absolute: self.absolute,
                confidence_multiplier: self.confidence_multiplier,
            });
        }
        Ok(())
    }
}

/// Default relative tolerance for timing and throughput metrics.
pub const DEFAULT_TIMING_RELATIVE_TOLERANCE: f64 = 0.10;

/// Information required to judge whether two metric observations are
/// semantically comparable.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MetricComparability {
    /// Stable identifier for the measured workload.
    pub workload_id: String,
    /// Version of the workload contract.
    pub workload_version: u32,
    /// Version of the benchmark implementation contract.
    pub implementation_version: u32,
    /// Version of the measurement methodology.
    pub methodology_version: u32,
    /// Measurement mode and instrumentation used.
    pub mode: MetricMode,
    /// Rule used to reduce raw observations to a value.
    pub aggregation: MetricAggregation,
    /// Whether observations are deterministic or statistically variable.
    #[serde(default)]
    pub reliability: MetricReliability,
    /// Stable workload parameters that must match for comparison.
    #[serde(default)]
    pub parameters: BTreeMap<String, String>,
}

impl MetricComparability {
    /// Construct comparability metadata for one workload metric.
    pub fn new(
        workload_id: impl Into<String>,
        workload_version: u32,
        implementation_version: u32,
        methodology_version: u32,
        mode: MetricMode,
        aggregation: MetricAggregation,
    ) -> Self {
        Self {
            workload_id: workload_id.into(),
            workload_version,
            implementation_version,
            methodology_version,
            mode,
            aggregation,
            reliability: MetricReliability::Statistical,
            parameters: BTreeMap::new(),
        }
    }

    /// Declare that this metric is deterministic and does not require a
    /// statistical reliability guard.
    pub fn deterministic(mut self) -> Self {
        self.reliability = MetricReliability::Deterministic;
        self
    }

    /// Attach a stable string parameter used to reconstruct the workload.
    pub fn with_parameter(mut self, key: impl Into<String>, value: impl Into<String>) -> Self {
        self.parameters.insert(key.into(), value.into());
        self
    }

    /// Return concrete semantic differences between two comparability records.
    pub fn differences(&self, other: &Self) -> Vec<String> {
        let mut differences = Vec::new();
        if self.workload_id != other.workload_id {
            differences.push("workload identifier differs".to_owned());
        }
        if self.workload_version != other.workload_version {
            differences.push("workload version differs".to_owned());
        }
        if self.implementation_version != other.implementation_version {
            differences.push("benchmark implementation version differs".to_owned());
        }
        if self.methodology_version != other.methodology_version {
            differences.push("measurement methodology version differs".to_owned());
        }
        if self.mode != other.mode {
            differences.push("measurement mode or instrumentation differs".to_owned());
        }
        if self.aggregation != other.aggregation {
            differences.push("sample aggregation differs".to_owned());
        }
        if self.reliability != other.reliability {
            differences.push("metric reliability class differs".to_owned());
        }
        if self.parameters != other.parameters {
            differences.push("workload parameters differ".to_owned());
        }
        differences
    }
}

/// Complete declaration of a metric used by a benchmark.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MetricDefinition {
    /// Stable metric identifier used to match observations.
    pub id: String,
    /// Human readable metric name.
    pub name: String,
    /// Optional explanation of the measurement boundary.
    pub description: Option<String>,
    /// Unit of all values and absolute tolerances.
    pub unit: MetricUnit,
    /// Whether higher or lower values indicate improvement.
    pub direction: MetricDirection,
    /// Thresholds used to classify changes.
    pub tolerance: MetricTolerance,
    /// Workload and methodology metadata required for comparison.
    pub comparability: MetricComparability,
}

impl MetricDefinition {
    /// Construct a validated metric definition.
    pub fn new(
        id: impl Into<String>,
        name: impl Into<String>,
        unit: MetricUnit,
        direction: MetricDirection,
        tolerance: MetricTolerance,
        comparability: MetricComparability,
    ) -> Result<Self, MetricError> {
        let definition = Self {
            id: id.into(),
            name: name.into(),
            description: None,
            unit,
            direction,
            tolerance,
            comparability,
        };
        definition.validate()?;
        Ok(definition)
    }

    /// Attach a human-readable explanation of the measurement boundary.
    pub fn with_description(mut self, description: impl Into<String>) -> Self {
        self.description = Some(description.into());
        self
    }

    /// Validate identifiers, unit, tolerance, and comparability metadata.
    pub fn validate(&self) -> Result<(), MetricError> {
        if !valid_metric_id(&self.id) {
            return Err(MetricError::InvalidMetricId(self.id.clone()));
        }
        if self.name.trim().is_empty() {
            return Err(MetricError::InvalidMetricName(self.id.clone()));
        }
        self.unit.validate()?;
        self.tolerance.validate()?;
        if self.comparability.workload_id.is_empty()
            || self.comparability.workload_version == 0
            || self.comparability.implementation_version == 0
            || self.comparability.methodology_version == 0
        {
            return Err(MetricError::InvalidComparability(self.id.clone()));
        }
        Ok(())
    }

    /// Return concrete differences that prevent semantic comparison.
    pub fn comparability_differences(&self, other: &Self) -> Vec<String> {
        let mut differences = self.comparability.differences(&other.comparability);
        if self.unit != other.unit {
            differences.push(format!("unit differs ({} vs {})", self.unit, other.unit));
        }
        if self.direction != other.direction {
            differences.push("improvement direction differs".to_owned());
        }
        if self.tolerance != other.tolerance {
            differences.push("tolerance differs".to_owned());
        }
        differences
    }
}

fn valid_metric_id(id: &str) -> bool {
    !id.is_empty()
        && id.len() <= 160
        && id.chars().all(|character| {
            character.is_ascii_lowercase() || character.is_ascii_digit() || "_-".contains(character)
        })
}
