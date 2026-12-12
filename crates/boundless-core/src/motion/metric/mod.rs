mod euclidean_linear_length;
mod path_length;
mod path_metric;

pub use euclidean_linear_length::euclidean_linear_length;
pub use path_length::PathLength;
pub use path_metric::{MetricError, PathMetric};

pub(super) use euclidean_linear_length::measure_affine;
