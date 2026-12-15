use std::collections::BTreeMap;

use super::model::{
    ComparisonKind, ComparisonSummary, OverallComparisonStatus, ReportCheckpoint, ReportComparison,
};
use crate::metadata::BuildMetadata;
use crate::metric::{MetricComparison, MetricStatus, MetricValue, compare_metric_values};

/// Build one comparison between two checkpoints without recomputing results
/// anywhere else. Failed or incompatible checkpoints produce explicit
/// non-comparable rows instead of partial deltas.
pub fn compare_checkpoints(
    baseline: &ReportCheckpoint,
    candidate: &ReportCheckpoint,
    kind: ComparisonKind,
) -> ReportComparison {
    let mut comparison = ReportComparison {
        baseline_checkpoint: baseline.name.clone(),
        baseline_commit: baseline.resolved_commit.clone(),
        candidate_checkpoint: candidate.name.clone(),
        candidate_commit: candidate.resolved_commit.clone(),
        kind,
        comparable: true,
        status: OverallComparisonStatus::Unchanged,
        summary: ComparisonSummary::default(),
        metrics: Vec::new(),
        error: None,
    };
    if !baseline.measured() || !candidate.measured() {
        comparison.comparable = false;
        comparison.status = OverallComparisonStatus::Failed;
        comparison.error = Some(format!(
            "checkpoint is not measured successfully ({}: {}, {}: {})",
            baseline.name,
            baseline.status.as_str(),
            candidate.name,
            candidate.status.as_str()
        ));
        return comparison;
    }
    if let Some(reason) =
        build_compatibility_issue(baseline.build.as_ref(), candidate.build.as_ref())
    {
        comparison.comparable = false;
        comparison.status = OverallComparisonStatus::NotComparable;
        comparison.error = Some(reason);
        return comparison;
    }
    let mut by_id: BTreeMap<String, MetricValue> = BTreeMap::new();
    for metric in &candidate.metrics {
        by_id.insert(metric.definition.id.clone(), metric.clone());
    }
    let mut baseline_by_id: BTreeMap<String, MetricValue> = BTreeMap::new();
    for metric in &baseline.metrics {
        baseline_by_id.insert(metric.definition.id.clone(), metric.clone());
    }
    let mut ids = Vec::new();
    for metric in &baseline.metrics {
        if !ids.contains(&metric.definition.id) {
            ids.push(metric.definition.id.clone());
        }
    }
    for metric in &candidate.metrics {
        if !ids.contains(&metric.definition.id) {
            ids.push(metric.definition.id.clone());
        }
    }
    let comparisons: Vec<MetricComparison> = ids
        .iter()
        .map(|id| {
            let baseline_metric = baseline_by_id.get(id);
            let candidate_metric = by_id.get(id);
            let mut metric = compare_metric_values(baseline_metric, candidate_metric);
            if baseline_metric.is_none() && candidate_metric.is_none() {
                metric.status = MetricStatus::Unavailable;
                metric.explanation =
                    Some("metric was not recorded by either checkpoint".to_owned());
            }
            metric
        })
        .collect();
    comparison.summary = ComparisonSummary::from_metrics(&comparisons);
    comparison.status = overall_status(&comparison.summary);
    comparison.metrics = comparisons;
    comparison
}

/// Compare build settings that can change measured behavior.
pub fn build_compatibility_issue(
    baseline: Option<&BuildMetadata>,
    candidate: Option<&BuildMetadata>,
) -> Option<String> {
    match (baseline, candidate) {
        (Some(baseline), Some(candidate)) => {
            if baseline.rustc_version != candidate.rustc_version {
                return Some("compiler version differs".to_owned());
            }
            if baseline.rustc_host != candidate.rustc_host
                || baseline.target_triple != candidate.target_triple
                || baseline.target_architecture != candidate.target_architecture
            {
                return Some("compilation target differs".to_owned());
            }
            if baseline.cargo_profile != candidate.cargo_profile
                || baseline.optimization_level != candidate.optimization_level
                || baseline.debug_assertions != candidate.debug_assertions
                || baseline.lto != candidate.lto
                || baseline.codegen_units != candidate.codegen_units
                || baseline.panic_strategy != candidate.panic_strategy
            {
                return Some("build profile or optimization settings differ".to_owned());
            }
            if baseline.features != candidate.features {
                return Some("Cargo features differ".to_owned());
            }
            if baseline.rustflags != candidate.rustflags
                || baseline.target_features != candidate.target_features
                || baseline.target_cpu != candidate.target_cpu
                || baseline.rustflags_source != candidate.rustflags_source
            {
                return Some("compiler flags differ".to_owned());
            }
            None
        }
        (None, None) => None,
        _ => Some("build metadata is missing on one side".to_owned()),
    }
}

fn overall_status(summary: &ComparisonSummary) -> OverallComparisonStatus {
    if summary.regressed > 0 && summary.improved > 0 {
        OverallComparisonStatus::Mixed
    } else if summary.regressed > 0 {
        OverallComparisonStatus::Regressed
    } else if summary.improved > 0 {
        OverallComparisonStatus::Improved
    } else if summary.not_comparable > 0 {
        OverallComparisonStatus::NotComparable
    } else if summary.inconclusive > 0 || summary.unavailable > 0 {
        OverallComparisonStatus::Inconclusive
    } else {
        OverallComparisonStatus::Unchanged
    }
}
