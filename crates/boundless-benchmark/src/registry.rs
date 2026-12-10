//! Versioned workload registry and the public workload definition contract.

use std::collections::{BTreeMap, BTreeSet};

use serde::de::{self, Visitor};
use serde::{Deserialize, Deserializer, Serialize, Serializer};
use thiserror::Error;

use crate::config::MeasurementMode;

/// Version of the workload registry contract implemented by this worker.
pub const WORKLOAD_REGISTRY_VERSION: u32 = 1;
/// Version of the measurement implementation exposed by this worker.
pub const MEASUREMENT_IMPLEMENTATION_VERSION: u32 = 1;

/// A typed, JSON-stable workload parameter value.
#[derive(Clone, Debug, PartialEq)]
pub enum ParameterValue {
    Integer(i64),
    Float(f64),
    Bool(bool),
    Text(String),
}

impl ParameterValue {
    /**
     * Return the stable type name used in validation messages.
     */
    pub fn kind(&self) -> &'static str {
        match self {
            Self::Integer(_) => "integer",
            Self::Float(_) => "float",
            Self::Bool(_) => "boolean",
            Self::Text(_) => "text",
        }
    }

    /**
     * Return the value as an integer when it has that representation.
     */
    pub fn as_integer(&self) -> Option<i64> {
        match self {
            Self::Integer(value) => Some(*value),
            _ => None,
        }
    }

    /**
     * Return the value as a float when it has that representation.
     */
    pub fn as_float(&self) -> Option<f64> {
        match self {
            Self::Float(value) => Some(*value),
            _ => None,
        }
    }

    /**
     * Return the value as a boolean when it has that representation.
     */
    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Bool(value) => Some(*value),
            _ => None,
        }
    }

    /**
     * Return the value as text when it has that representation.
     */
    pub fn as_text(&self) -> Option<&str> {
        match self {
            Self::Text(value) => Some(value.as_str()),
            _ => None,
        }
    }

    /**
     * Reject nonfinite floating-point parameters.
     */
    pub fn validate(&self) -> Result<(), RegistryError> {
        if let Self::Float(value) = self
            && !value.is_finite()
        {
            return Err(RegistryError::NonFiniteParameter(*value));
        }
        Ok(())
    }
}

impl Serialize for ParameterValue {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        match self {
            Self::Integer(value) => serializer.serialize_i64(*value),
            Self::Float(value) => {
                if !value.is_finite() {
                    return Err(serde::ser::Error::custom(
                        "nonfinite parameter values cannot be serialized",
                    ));
                }
                serializer.serialize_f64(*value)
            }
            Self::Bool(value) => serializer.serialize_bool(*value),
            Self::Text(value) => serializer.serialize_str(value),
        }
    }
}

impl<'de> Deserialize<'de> for ParameterValue {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct ParameterVisitor;

        impl Visitor<'_> for ParameterVisitor {
            type Value = ParameterValue;

            fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                formatter.write_str("an integer, finite float, boolean, or text parameter")
            }

            fn visit_bool<E: de::Error>(self, value: bool) -> Result<Self::Value, E> {
                Ok(ParameterValue::Bool(value))
            }

            fn visit_i64<E: de::Error>(self, value: i64) -> Result<Self::Value, E> {
                Ok(ParameterValue::Integer(value))
            }

            fn visit_u64<E: de::Error>(self, value: u64) -> Result<Self::Value, E> {
                i64::try_from(value)
                    .map(ParameterValue::Integer)
                    .map_err(|_| E::custom("integer parameter exceeds the signed 64-bit range"))
            }

            fn visit_f64<E: de::Error>(self, value: f64) -> Result<Self::Value, E> {
                if !value.is_finite() {
                    return Err(E::custom("parameter must be finite"));
                }
                Ok(ParameterValue::Float(value))
            }

            fn visit_str<E: de::Error>(self, value: &str) -> Result<Self::Value, E> {
                Ok(ParameterValue::Text(value.to_owned()))
            }

            fn visit_string<E: de::Error>(self, value: String) -> Result<Self::Value, E> {
                Ok(ParameterValue::Text(value))
            }
        }

        deserializer.deserialize_any(ParameterVisitor)
    }
}

/// Ordered, named workload parameters stored separately from the identifier.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(transparent)]
pub struct BenchmarkParameters(BTreeMap<String, ParameterValue>);

impl BenchmarkParameters {
    /**
     * Create an empty parameter set.
     */
    pub fn new() -> Self {
        Self::default()
    }

    /**
     * Insert or replace one named parameter and return the updated set.
     */
    pub fn with(mut self, name: impl Into<String>, value: impl Into<ParameterValue>) -> Self {
        self.0.insert(name.into(), value.into());
        self
    }

    /**
     * Insert one named parameter.
     */
    pub fn insert(&mut self, name: impl Into<String>, value: impl Into<ParameterValue>) {
        self.0.insert(name.into(), value.into());
    }

    /**
     * Look up one named parameter.
     */
    pub fn get(&self, name: &str) -> Option<&ParameterValue> {
        self.0.get(name)
    }

    /**
     * Read an optional integer parameter.
     */
    pub fn integer(&self, name: &str) -> Option<i64> {
        self.get(name).and_then(ParameterValue::as_integer)
    }

    /**
     * Read an optional float parameter.
     */
    pub fn float(&self, name: &str) -> Option<f64> {
        self.get(name).and_then(ParameterValue::as_float)
    }

    /**
     * Read an optional boolean parameter.
     */
    pub fn boolean(&self, name: &str) -> Option<bool> {
        self.get(name).and_then(ParameterValue::as_bool)
    }

    /**
     * Read an optional text parameter.
     */
    pub fn text(&self, name: &str) -> Option<&str> {
        self.get(name).and_then(ParameterValue::as_text)
    }

    /**
     * Iterate parameters in stable name order.
     */
    pub fn iter(&self) -> impl Iterator<Item = (&str, &ParameterValue)> {
        self.0.iter().map(|(name, value)| (name.as_str(), value))
    }

    /**
     * Validate names and values.
     */
    pub fn validate(&self) -> Result<(), RegistryError> {
        for (name, value) in &self.0 {
            validate_parameter_name(name)?;
            value.validate()?;
        }
        Ok(())
    }

    /**
     * Check names, types, and required entries against a workload specification.
     */
    pub fn validate_against(&self, specs: &[ParameterSpec]) -> Result<(), RegistryError> {
        self.validate()?;
        let expected: BTreeMap<&str, &ParameterSpec> = specs
            .iter()
            .map(|spec| (spec.name.as_str(), spec))
            .collect();
        for (name, value) in &self.0 {
            let Some(spec) = expected.get(name.as_str()) else {
                return Err(RegistryError::UnknownParameter(name.clone()));
            };
            if !spec.kind.matches(value) {
                return Err(RegistryError::ParameterType {
                    name: name.clone(),
                    expected: spec.kind.name(),
                    actual: value.kind(),
                });
            }
        }
        for spec in specs {
            if spec.required && !self.0.contains_key(&spec.name) {
                return Err(RegistryError::MissingParameter(spec.name.clone()));
            }
        }
        Ok(())
    }

    /**
     * Return a canonical JSON representation used for identity matching.
     */
    pub fn canonical_json(&self) -> String {
        serde_json::to_string(&self.0).unwrap_or_else(|_| "{}".to_owned())
    }
}

impl From<i64> for ParameterValue {
    fn from(value: i64) -> Self {
        Self::Integer(value)
    }
}

impl From<u32> for ParameterValue {
    fn from(value: u32) -> Self {
        Self::Integer(i64::from(value))
    }
}

impl From<u64> for ParameterValue {
    fn from(value: u64) -> Self {
        Self::Integer(i64::try_from(value).unwrap_or(i64::MAX))
    }
}

impl From<usize> for ParameterValue {
    fn from(value: usize) -> Self {
        Self::Integer(i64::try_from(value).unwrap_or(i64::MAX))
    }
}

impl From<f64> for ParameterValue {
    fn from(value: f64) -> Self {
        Self::Float(value)
    }
}

impl From<bool> for ParameterValue {
    fn from(value: bool) -> Self {
        Self::Bool(value)
    }
}

impl From<&str> for ParameterValue {
    fn from(value: &str) -> Self {
        Self::Text(value.to_owned())
    }
}

impl From<String> for ParameterValue {
    fn from(value: String) -> Self {
        Self::Text(value)
    }
}

/// Supported parameter type.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ParameterKind {
    Integer,
    Float,
    Boolean,
    Text,
}

impl ParameterKind {
    /**
     * Return the lowercase type name.
     */
    pub fn name(self) -> &'static str {
        match self {
            Self::Integer => "integer",
            Self::Float => "float",
            Self::Boolean => "boolean",
            Self::Text => "text",
        }
    }

    /**
     * Report whether a concrete value has this type.
     */
    pub fn matches(self, value: &ParameterValue) -> bool {
        matches!(
            (self, value),
            (Self::Integer, ParameterValue::Integer(_))
                | (Self::Float, ParameterValue::Float(_))
                | (Self::Boolean, ParameterValue::Bool(_))
                | (Self::Text, ParameterValue::Text(_))
        )
    }
}

/// One supported workload parameter.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ParameterSpec {
    pub name: String,
    pub kind: ParameterKind,
    pub required: bool,
}

impl ParameterSpec {
    /**
     * Create a required parameter specification.
     */
    pub fn required(name: impl Into<String>, kind: ParameterKind) -> Self {
        Self {
            name: name.into(),
            kind,
            required: true,
        }
    }

    /**
     * Create an optional parameter specification.
     */
    pub fn optional(name: impl Into<String>, kind: ParameterKind) -> Self {
        Self {
            name: name.into(),
            kind,
            required: false,
        }
    }
}

/// Benchmark family used for filtering and reporting.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum BenchmarkCategory {
    Mathematics,
    Axes,
    Geometry,
    Planning,
    Profiles,
    Execution,
    Validation,
    Primitives,
    Simulation,
    Kinematics,
    Measurement,
}

impl BenchmarkCategory {
    /**
     * Parse a category name.
     */
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "mathematics" => Some(Self::Mathematics),
            "axes" => Some(Self::Axes),
            "geometry" => Some(Self::Geometry),
            "planning" => Some(Self::Planning),
            "profiles" => Some(Self::Profiles),
            "execution" => Some(Self::Execution),
            "validation" => Some(Self::Validation),
            "primitives" => Some(Self::Primitives),
            "simulation" => Some(Self::Simulation),
            "kinematics" => Some(Self::Kinematics),
            "measurement" => Some(Self::Measurement),
            _ => None,
        }
    }

    /**
     * Return the stable lowercase category name.
     */
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Mathematics => "mathematics",
            Self::Axes => "axes",
            Self::Geometry => "geometry",
            Self::Planning => "planning",
            Self::Profiles => "profiles",
            Self::Execution => "execution",
            Self::Validation => "validation",
            Self::Primitives => "primitives",
            Self::Simulation => "simulation",
            Self::Kinematics => "kinematics",
            Self::Measurement => "measurement",
        }
    }
}

impl std::fmt::Display for BenchmarkCategory {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(self.as_str())
    }
}

/// Stable description of one registered workload implementation.
#[derive(Clone, Debug, PartialEq)]
pub struct WorkloadDescriptor {
    pub id: String,
    pub version: u32,
    pub name: String,
    pub description: String,
    pub category: BenchmarkCategory,
    pub parameters: Vec<ParameterSpec>,
    pub modes: Vec<MeasurementMode>,
}

impl WorkloadDescriptor {
    /**
     * Create a descriptor with all measurement modes enabled.
     */
    pub fn new(
        id: impl Into<String>,
        version: u32,
        name: impl Into<String>,
        description: impl Into<String>,
        category: BenchmarkCategory,
        parameters: Vec<ParameterSpec>,
    ) -> Self {
        Self {
            id: id.into(),
            version,
            name: name.into(),
            description: description.into(),
            category,
            parameters,
            modes: vec![
                MeasurementMode::Latency,
                MeasurementMode::Throughput,
                MeasurementMode::Allocations,
            ],
        }
    }

    /**
     * Restrict supported measurement modes.
     */
    pub fn with_modes(mut self, modes: impl IntoIterator<Item = MeasurementMode>) -> Self {
        self.modes = modes.into_iter().collect();
        self
    }

    /**
     * Return the registry key including the workload version.
     */
    pub fn key(&self) -> String {
        format!("{}@{}", self.id, self.version)
    }

    /**
     * Validate identifier syntax, version, parameter specs, and modes.
     */
    pub fn validate(&self) -> Result<(), RegistryError> {
        if self.id.is_empty()
            || self.id.len() > 160
            || !self.id.chars().all(|character| {
                character.is_ascii_lowercase()
                    || character.is_ascii_digit()
                    || "._-".contains(character)
            })
        {
            return Err(RegistryError::InvalidWorkloadId(self.id.clone()));
        }
        if self.version == 0 {
            return Err(RegistryError::ZeroWorkloadVersion(self.id.clone()));
        }
        if self.modes.is_empty() {
            return Err(RegistryError::NoMeasurementModes(self.id.clone()));
        }
        let mut modes = BTreeSet::new();
        for mode in &self.modes {
            if !modes.insert(*mode) {
                return Err(RegistryError::DuplicateMeasurementMode(self.id.clone()));
            }
        }
        let mut names = BTreeSet::new();
        for spec in &self.parameters {
            validate_parameter_name(&spec.name)?;
            if !names.insert(spec.name.clone()) {
                return Err(RegistryError::DuplicateParameterName(spec.name.clone()));
            }
        }
        Ok(())
    }
}

/// Effective settings passed to workload preparation.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WorkloadSettings {
    pub logical_tick_ns: u64,
    pub execution_budget_ns: u64,
    pub warmup_operations: u64,
    pub iterations: u64,
    pub repetitions: u32,
    pub batch_size: u64,
    pub seed: u64,
    pub max_workload_duration_ns: u64,
}

impl WorkloadSettings {
    /**
     * Return one logical tick as a duration.
     */
    pub fn tick(&self) -> std::time::Duration {
        std::time::Duration::from_nanos(self.logical_tick_ns)
    }

    /**
     * Return the configured execution budget as a duration.
     */
    pub fn budget(&self) -> std::time::Duration {
        std::time::Duration::from_nanos(self.execution_budget_ns)
    }

    /**
     * Return the operations one repetition must support, including warm-up.
     */
    pub fn planned_operations(&self) -> u64 {
        self.warmup_operations.saturating_add(self.iterations)
    }

    /**
     * Reject settings that could produce zero samples or unbounded work.
     */
    pub fn validate(&self) -> Result<(), RegistryError> {
        for (name, value) in [
            ("iterations", self.iterations),
            ("repetitions", u64::from(self.repetitions)),
            ("batch_size", self.batch_size),
            ("logical_tick_ns", self.logical_tick_ns),
            ("execution_budget_ns", self.execution_budget_ns),
            ("max_workload_duration_ns", self.max_workload_duration_ns),
        ] {
            if value == 0 {
                return Err(RegistryError::InvalidSettings(format!(
                    "{name} must be positive"
                )));
            }
        }
        Ok(())
    }
}

/// Structured correctness observation attached to end-to-end workloads.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct WorkloadDetails {
    pub logical_motion_ns: Option<u64>,
    pub executor_ticks: Option<u64>,
    pub completed_primitives: Option<u64>,
    pub final_position: Option<Vec<f64>>,
    pub note: Option<String>,
    /// Absolute solution error against an independent reference.
    pub solution_error: Option<f64>,
    /// Solution error relative to the reference solution norm.
    pub relative_solution_error: Option<f64>,
    /// Residual norm of the measured solution.
    pub residual_norm: Option<f64>,
    /// Residual norm relative to the reference residual.
    pub relative_residual: Option<f64>,
    /// Normalized backward error of the measured solution.
    pub backward_error: Option<f64>,
    /// Normalized least-squares optimality residual.
    pub optimality_residual: Option<f64>,
    /// Numerical rank reported by the solver.
    pub estimated_rank: Option<u64>,
    /// Numerical rank expected from the independent construction.
    pub expected_rank: Option<u64>,
    /// Condition-number estimate reported by the solver.
    pub condition_number: Option<f64>,
    /// Lower bound of the expected condition-number range.
    pub expected_condition_number_min: Option<f64>,
    /// Upper bound of the expected condition-number range.
    pub expected_condition_number_max: Option<f64>,
    /// Mathematical iterations or sweeps observed for the latest solve.
    pub iterations: Option<u64>,
    /// Successful solves represented by the measurement.
    pub successful_solves: Option<u64>,
    /// Failed solves represented by the measurement.
    pub failed_solves: Option<u64>,
    /// Largest observed configuration-continuity step along a trajectory.
    pub max_continuity: Option<f64>,
    /// Largest expected continuity step from the reference trajectory.
    pub expected_max_continuity: Option<f64>,
}

/// A prepared, mutable fixture with one measurable operation.
///
/// Preparation and construction are always outside the timed section. The
/// operation must not log, serialize, or assert beyond returning an error, and
/// correctness verification runs separately.
pub trait PreparedWorkload {
    /// Execute exactly one measured operation.
    fn operation(&mut self) -> Result<(), BenchmarkError>;

    /// Verify the fixture reached its intended state.
    fn verify(&self) -> Result<(), BenchmarkError>;

    /// Report logical motion time represented by one operation, when meaningful.
    fn motion_duration_per_operation_ns(&self) -> Option<u64> {
        None
    }

    /// Report structured workload facts after execution.
    fn details(&self) -> Option<WorkloadDetails> {
        None
    }

    /// Maximum operations this fixture can execute before it must be rebuilt.
    ///
    /// One-shot end-to-end fixtures report one so repeated measurement uses
    /// independent repetitions rather than invalidating the workload.
    fn operation_limit(&self) -> Option<u64> {
        None
    }
}

/// One parametric benchmark workload implementation.
pub trait BenchmarkWorkload {
    /// Return the immutable workload descriptor.
    fn descriptor(&self) -> &WorkloadDescriptor;

    /// Construct a deterministic fixture outside the measured section.
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError>;
}

/// A workload preparation or measured-operation failure.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
#[error("{message}")]
pub struct BenchmarkError {
    pub message: String,
}

impl BenchmarkError {
    /**
     * Construct a benchmark error from a human-readable message.
     */
    pub fn new(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
        }
    }
}

impl From<RegistryError> for BenchmarkError {
    fn from(error: RegistryError) -> Self {
        Self::new(error.to_string())
    }
}

impl From<std::io::Error> for BenchmarkError {
    fn from(error: std::io::Error) -> Self {
        Self::new(error.to_string())
    }
}

/// A rejected workload registration or parameter definition.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum RegistryError {
    #[error("invalid workload identifier: {0}")]
    InvalidWorkloadId(String),
    #[error("workload {0} has a zero version")]
    ZeroWorkloadVersion(String),
    #[error("workload {0} declares no measurement modes")]
    NoMeasurementModes(String),
    #[error("workload {0} declares a measurement mode more than once")]
    DuplicateMeasurementMode(String),
    #[error("invalid parameter name: {0}")]
    InvalidParameterName(String),
    #[error("duplicate parameter name: {0}")]
    DuplicateParameterName(String),
    #[error("unknown parameter: {0}")]
    UnknownParameter(String),
    #[error("parameter is missing: {0}")]
    MissingParameter(String),
    #[error("parameter {name} must be {expected}, got {actual}")]
    ParameterType {
        name: String,
        expected: &'static str,
        actual: &'static str,
    },
    #[error("parameter value must be finite, got {0}")]
    NonFiniteParameter(f64),
    #[error("invalid workload settings: {0}")]
    InvalidSettings(String),
    #[error("duplicate workload registration: {0}")]
    DuplicateWorkload(String),
    #[error("workload {0} is not registered in this worker")]
    UnknownWorkload(String),
}

/// Ordered workload registry.
#[derive(Default)]
pub struct BenchmarkRegistry {
    workloads: Vec<Box<dyn BenchmarkWorkload>>,
    keys: BTreeSet<String>,
}

impl BenchmarkRegistry {
    /**
     * Construct an empty registry.
     */
    pub fn new() -> Self {
        Self::default()
    }

    /**
     * Register one workload, rejecting invalid descriptors and duplicates.
     */
    pub fn register(
        &mut self,
        workload: impl BenchmarkWorkload + 'static,
    ) -> Result<(), RegistryError> {
        workload.descriptor().validate()?;
        let key = workload.descriptor().key();
        if !self.keys.insert(key.clone()) {
            return Err(RegistryError::DuplicateWorkload(key));
        }
        self.workloads.push(Box::new(workload));
        Ok(())
    }

    /**
     * Return the number of registered workloads.
     */
    pub fn len(&self) -> usize {
        self.workloads.len()
    }

    /**
     * Report whether no workloads are registered.
     */
    pub fn is_empty(&self) -> bool {
        self.workloads.is_empty()
    }

    /**
     * Iterate over every workload in registration order.
     */
    pub fn iter(&self) -> impl Iterator<Item = &dyn BenchmarkWorkload> {
        self.workloads.iter().map(Box::as_ref)
    }

    /**
     * Find an exact workload implementation by identifier and version.
     */
    pub fn get(&self, id: &str, version: u32) -> Option<&dyn BenchmarkWorkload> {
        self.workloads.iter().map(Box::as_ref).find(|workload| {
            workload.descriptor().id == id && workload.descriptor().version == version
        })
    }

    /**
     * Select workloads by identifier substring and category.
     */
    pub fn select(
        &self,
        filters: &[String],
        category: Option<BenchmarkCategory>,
    ) -> Vec<&dyn BenchmarkWorkload> {
        self.iter()
            .filter(|workload| {
                let descriptor = workload.descriptor();
                category.is_none_or(|category| descriptor.category == category)
                    && (filters.is_empty()
                        || filters.iter().any(|filter| {
                            descriptor
                                .id
                                .to_ascii_lowercase()
                                .contains(&filter.to_ascii_lowercase())
                        }))
            })
            .collect()
    }
}

/**
 * Validate a parameter name as lowercase ASCII with underscores.
 */
fn validate_parameter_name(name: &str) -> Result<(), RegistryError> {
    if name.is_empty()
        || name.len() > 64
        || !name
            .chars()
            .all(|character| character.is_ascii_lowercase() || character == '_')
    {
        return Err(RegistryError::InvalidParameterName(name.to_owned()));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Fake(WorkloadDescriptor);

    impl BenchmarkWorkload for Fake {
        fn descriptor(&self) -> &WorkloadDescriptor {
            &self.0
        }

        fn prepare(
            &self,
            _parameters: &BenchmarkParameters,
            _settings: &WorkloadSettings,
        ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
            Err(BenchmarkError::new("not prepared"))
        }
    }

    fn descriptor(id: &str, version: u32) -> WorkloadDescriptor {
        WorkloadDescriptor::new(
            id,
            version,
            "name",
            "description",
            BenchmarkCategory::Execution,
            vec![ParameterSpec::required(
                "axis_count",
                ParameterKind::Integer,
            )],
        )
    }

    #[test]
    fn rejects_duplicate_workloads_but_allows_versions() {
        let mut registry = BenchmarkRegistry::new();
        registry
            .register(Fake(descriptor("execution.test", 1)))
            .expect("first");
        assert!(matches!(
            registry.register(Fake(descriptor("execution.test", 1))),
            Err(RegistryError::DuplicateWorkload(_))
        ));
        registry
            .register(Fake(descriptor("execution.test", 2)))
            .expect("version two");
        assert_eq!(registry.len(), 2);
    }

    #[test]
    fn filters_and_category_selection() {
        let mut registry = BenchmarkRegistry::new();
        registry
            .register(Fake(descriptor("execution.linear", 1)))
            .expect("execution");
        let mut geometry = descriptor("geometry.linear", 1);
        geometry.category = BenchmarkCategory::Geometry;
        registry.register(Fake(geometry)).expect("geometry");
        assert_eq!(registry.select(&["linear".to_owned()], None).len(), 2);
        assert_eq!(
            registry
                .select(&[], Some(BenchmarkCategory::Geometry))
                .len(),
            1
        );
    }

    #[test]
    fn validates_parameter_names_types_and_required_entries() {
        let specs = vec![
            ParameterSpec::required("axis_count", ParameterKind::Integer),
            ParameterSpec::optional("phase", ParameterKind::Text),
        ];
        BenchmarkParameters::new()
            .with("axis_count", 3_i64)
            .validate_against(&specs)
            .expect("valid");
        assert!(matches!(
            BenchmarkParameters::new()
                .with("axis_count", "three")
                .validate_against(&specs),
            Err(RegistryError::ParameterType { .. })
        ));
        assert!(matches!(
            BenchmarkParameters::new().validate_against(&specs),
            Err(RegistryError::MissingParameter(_))
        ));
        assert!(matches!(
            BenchmarkParameters::new()
                .with("axis_count", 3_i64)
                .with("typo", 1_i64)
                .validate_against(&specs),
            Err(RegistryError::UnknownParameter(_))
        ));
    }

    #[test]
    fn text_parameters_are_stable_and_serializable() {
        let parameters = BenchmarkParameters::new()
            .with("axis_count", 3_i64)
            .with("profile_phase", "cruise");
        let json = parameters.canonical_json();
        assert!(json.contains("profile_phase"));
        let decoded: BenchmarkParameters = serde_json::from_str(&json).expect("round trip");
        assert_eq!(decoded, parameters);
    }
}
