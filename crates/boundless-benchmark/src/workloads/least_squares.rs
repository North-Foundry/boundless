//! Dense mathematical least-squares solver workloads.

use std::hint::black_box;

use boundless_math::{
    DenseMatrix, LeastSquaresDiagnostics, LeastSquaresSolver, LeastSquaresWorkspace, Scalar,
    SvdLeastSquares,
};

use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkRegistry, BenchmarkWorkload,
    ParameterKind, ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadDetails,
    WorkloadSettings,
};

use super::solver_choice::SolverChoice;

/// Matrix dataset exercised by a mathematical benchmark.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Dataset {
    WellConditioned,
    ModeratelyIllConditioned,
    SeverelyIllConditioned,
    RankDeficient,
    Damped,
    Random,
}

impl Dataset {
    /**
     * Parse one stable dataset identifier.
     */
    fn parse(value: &str) -> Result<Self, BenchmarkError> {
        match value {
            "well_conditioned" => Ok(Self::WellConditioned),
            "moderately_ill_conditioned" => Ok(Self::ModeratelyIllConditioned),
            "severely_ill_conditioned" => Ok(Self::SeverelyIllConditioned),
            "rank_deficient" => Ok(Self::RankDeficient),
            "damped" => Ok(Self::Damped),
            "random" => Ok(Self::Random),
            other => Err(BenchmarkError::new(format!(
                "unsupported least-squares dataset {other:?}"
            ))),
        }
    }

    /**
     * Return the stable identifier used by definitions.
     */
    fn identifier(self) -> &'static str {
        match self {
            Self::WellConditioned => "well_conditioned",
            Self::ModeratelyIllConditioned => "moderately_ill_conditioned",
            Self::SeverelyIllConditioned => "severely_ill_conditioned",
            Self::RankDeficient => "rank_deficient",
            Self::Damped => "damped",
            Self::Random => "random",
        }
    }

    /**
     * Return the reference rank tolerance used to build the accuracy target.
     */
    fn reference_tolerance(self) -> Scalar {
        match self {
            Self::RankDeficient => 1e-12,
            _ => 1e-14,
        }
    }

    /**
     * Return the accepted solution error for benchmark verification.
     */
    fn solution_tolerance(self) -> Scalar {
        match self {
            Self::WellConditioned | Self::RankDeficient | Self::Damped => 1e-4,
            Self::ModeratelyIllConditioned | Self::Random => 1e-3,
            Self::SeverelyIllConditioned => 1e-1,
        }
    }

    /**
     * Return the accepted residual difference for benchmark verification.
     */
    fn residual_tolerance(self) -> Scalar {
        match self {
            Self::SeverelyIllConditioned => 1e-3,
            Self::ModeratelyIllConditioned => 1e-4,
            _ => 1e-6,
        }
    }
}

/// Registered dense least-squares workload.
pub struct LeastSquaresWorkload {
    descriptor: WorkloadDescriptor,
}

impl LeastSquaresWorkload {
    /**
     * Create the dense least-squares workload descriptor.
     */
    pub fn new() -> Self {
        Self {
            descriptor: WorkloadDescriptor::new(
                "mathematics.least_squares",
                1,
                "Dense least-squares solve",
                "Measures one dense least-squares solve with a selected mathematical implementation.",
                BenchmarkCategory::Mathematics,
                vec![
                    ParameterSpec::required("solver", ParameterKind::Text),
                    ParameterSpec::required("rows", ParameterKind::Integer),
                    ParameterSpec::required("columns", ParameterKind::Integer),
                    ParameterSpec::required("dataset", ParameterKind::Text),
                    ParameterSpec::optional("tolerance", ParameterKind::Float),
                    ParameterSpec::optional("damping", ParameterKind::Float),
                ],
            ),
        }
    }
}

impl BenchmarkWorkload for LeastSquaresWorkload {
    /**
     * Borrow the immutable workload descriptor.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        &self.descriptor
    }

    /**
     * Construct a deterministic matrix, right-hand side, output and workspace.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor.parameters)?;
        let solver_choice = SolverChoice::parse(
            parameters
                .text("solver")
                .ok_or_else(|| BenchmarkError::new("missing solver"))?,
        )?;
        let dataset = Dataset::parse(
            parameters
                .text("dataset")
                .ok_or_else(|| BenchmarkError::new("missing dataset"))?,
        )?;
        let rows = dimension(parameters, "rows")?;
        let columns = dimension(parameters, "columns")?;
        let tolerance = parameters.float("tolerance");
        if tolerance.is_some_and(|value| !value.is_finite() || value < 0.0) {
            return Err(BenchmarkError::new(
                "tolerance must be finite and nonnegative",
            ));
        }
        let damping = parameters.float("damping").unwrap_or(0.1);
        if !damping.is_finite() || damping <= 0.0 {
            return Err(BenchmarkError::new("damping must be finite and positive"));
        }
        let (matrix, rhs, reference_solution, reference_residual) =
            dataset_fixture(dataset, rows, columns, damping, settings.seed)?;
        let solver = solver_choice.build(tolerance)?;
        let requirements = solver
            .workspace_requirements(matrix.rows(), matrix.columns())
            .map_err(math_error)?;
        let workspace = LeastSquaresWorkspace::new(requirements).map_err(math_error)?;
        let output_columns = matrix.columns();
        Ok(Box::new(PreparedLeastSquares {
            solver,
            solver_choice,
            dataset,
            matrix,
            rhs,
            output: vec![0.0; output_columns],
            workspace,
            reference_solution,
            reference_residual,
            diagnostics: None,
            rows,
            columns,
        }))
    }
}

/// Prepared mathematical least-squares fixture.
struct PreparedLeastSquares {
    solver: Box<dyn LeastSquaresSolver>,
    solver_choice: SolverChoice,
    dataset: Dataset,
    matrix: DenseMatrix,
    rhs: Vec<Scalar>,
    output: Vec<Scalar>,
    workspace: LeastSquaresWorkspace,
    reference_solution: Vec<Scalar>,
    reference_residual: Scalar,
    diagnostics: Option<LeastSquaresDiagnostics>,
    rows: usize,
    columns: usize,
}

impl PreparedWorkload for PreparedLeastSquares {
    /**
     * Execute one measured solve without allocating.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let diagnostics = self
            .solver
            .solve(
                &self.matrix,
                &self.rhs,
                &mut self.output,
                &mut self.workspace,
            )
            .map_err(math_error)?;
        self.diagnostics = Some(diagnostics);
        black_box(&diagnostics);
        Ok(())
    }

    /**
     * Verify that the final solution is finite and numerically consistent.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        if self.output.iter().any(|value| !value.is_finite()) {
            return Err(BenchmarkError::new("solution contains non-finite values"));
        }
        let residual = residual_norm(&self.matrix, &self.output, &self.rhs)?;
        if !residual.is_finite() {
            return Err(BenchmarkError::new("residual is not finite"));
        }
        let solution_error = euclidean_distance(&self.output, &self.reference_solution);
        if solution_error > self.dataset.solution_tolerance() {
            return Err(BenchmarkError::new(format!(
                "solution error {solution_error} exceeds the benchmark tolerance"
            )));
        }
        if (residual - self.reference_residual).abs()
            > self.dataset.residual_tolerance() * (1.0 + self.reference_residual.abs())
        {
            return Err(BenchmarkError::new(format!(
                "residual {residual} differs from reference {}",
                self.reference_residual
            )));
        }
        Ok(())
    }

    /**
     * Report accuracy and solver diagnostics as structured notes.
     */
    fn details(&self) -> Option<WorkloadDetails> {
        let residual = residual_norm(&self.matrix, &self.output, &self.rhs).ok()?;
        let solution_error = euclidean_distance(&self.output, &self.reference_solution);
        let backward_error = backward_error(&self.matrix, &self.output, &self.rhs, residual);
        let diagnostics = self.diagnostics?;
        Some(WorkloadDetails {
            note: Some(format!(
                "solver={} dataset={} shape={}x{} residual={residual:.6e} solution_error={solution_error:.6e} backward_error={backward_error:.6e} reference_residual={:.6e} rank={:?} threshold={:?} condition={:?} iterations={:?}",
                self.solver_choice.identifier(),
                self.dataset.identifier(),
                self.rows,
                self.columns,
                self.reference_residual,
                diagnostics.estimated_rank,
                diagnostics.rank_threshold,
                diagnostics.condition_number,
                diagnostics.iterations,
            )),
            ..WorkloadDetails::default()
        })
    }
}

/**
 * Build one deterministic dataset and an independent SVD accuracy reference.
 */
fn dataset_fixture(
    dataset: Dataset,
    rows: usize,
    columns: usize,
    damping: Scalar,
    seed: u64,
) -> Result<(DenseMatrix, Vec<Scalar>, Vec<Scalar>, Scalar), BenchmarkError> {
    let (matrix, rhs) = match dataset {
        Dataset::Damped => damped_fixture(rows, columns, damping, seed)?,
        _ => {
            let matrix = dataset_matrix(dataset, rows, columns, seed)?;
            let truth = truth_vector(columns);
            let rhs = matvec(&matrix, &truth)?;
            (matrix, rhs)
        }
    };
    let reference = reference_solution(&matrix, &rhs, dataset.reference_tolerance())?;
    let reference_residual = residual_norm(&matrix, &reference, &rhs)?;
    Ok((matrix, rhs, reference, reference_residual))
}

/**
 * Build one deterministic non-damped matrix.
 */
fn dataset_matrix(
    dataset: Dataset,
    rows: usize,
    columns: usize,
    seed: u64,
) -> Result<DenseMatrix, BenchmarkError> {
    let mut values = vec![0.0; rows * columns];
    match dataset {
        Dataset::WellConditioned => {
            for row in 0..rows {
                for column in 0..columns {
                    values[row * columns + column] = if row == column {
                        2.0
                    } else {
                        0.05 / (1.0 + row as Scalar + column as Scalar)
                    };
                }
            }
        }
        Dataset::ModeratelyIllConditioned => {
            for row in 0..rows {
                for column in 0..columns {
                    let scale = 10.0_f64.powi(-(column as i32));
                    let base = if row == column {
                        1.0
                    } else {
                        0.02 / (1.0 + row as Scalar + column as Scalar)
                    };
                    values[row * columns + column] = scale * base;
                }
            }
        }
        Dataset::SeverelyIllConditioned => {
            for row in 0..rows {
                for column in 0..columns {
                    let scale = 10.0_f64.powi(-(2 * column as i32));
                    let base = if row == column {
                        1.0
                    } else {
                        0.01 / (1.0 + row as Scalar + column as Scalar)
                    };
                    values[row * columns + column] = scale * base;
                }
            }
        }
        Dataset::RankDeficient => {
            for row in 0..rows {
                for column in 0..columns {
                    values[row * columns + column] = ((row + 1) * (column + 2)) as Scalar;
                }
                if columns > 1 {
                    values[row * columns + columns - 1] = values[row * columns];
                }
            }
        }
        Dataset::Random => {
            let mut generator = LinearCongruential::new(seed);
            for row in 0..rows {
                for column in 0..columns {
                    values[row * columns + column] = generator.next_signed();
                }
                if row < columns {
                    values[row * columns + row] += 2.0;
                }
            }
        }
        Dataset::Damped => {
            return Err(BenchmarkError::new("damped matrices are built separately"));
        }
    }
    DenseMatrix::new(rows, columns, values).map_err(math_error)
}

/**
 * Return one deterministic reference solution for consistent datasets.
 */
fn truth_vector(columns: usize) -> Vec<Scalar> {
    (0..columns)
        .map(|index| {
            let magnitude = 1.0 + (index % 4) as Scalar * 0.75;
            if index % 2 == 0 {
                magnitude
            } else {
                -magnitude
            }
        })
        .collect()
}

/**
 * Build an augmented damped least-squares system from a deterministic Jacobian.
 */
fn damped_fixture(
    rows: usize,
    columns: usize,
    damping: Scalar,
    seed: u64,
) -> Result<(DenseMatrix, Vec<Scalar>), BenchmarkError> {
    let mut generator = LinearCongruential::new(seed);
    let mut values = vec![0.0; (rows + columns) * columns];
    let mut rhs = vec![0.0; rows + columns];
    for row in 0..rows {
        for column in 0..columns {
            let value = generator.next_signed();
            values[row * columns + column] = value;
        }
    }
    for row in rhs.iter_mut().take(rows) {
        *row = generator.next_signed();
    }
    for index in 0..columns {
        values[(rows + index) * columns + index] = damping;
    }
    Ok((
        DenseMatrix::new(rows + columns, columns, values).map_err(math_error)?,
        rhs,
    ))
}

/**
 * Compute a high-accuracy least-squares reference solution with SVD.
 */
fn reference_solution(
    matrix: &DenseMatrix,
    right_hand_side: &[Scalar],
    tolerance: Scalar,
) -> Result<Vec<Scalar>, BenchmarkError> {
    let solver = SvdLeastSquares::new()
        .with_rank_tolerances(0.0, tolerance)
        .map_err(math_error)?;
    let requirements = solver
        .workspace_requirements(matrix.rows(), matrix.columns())
        .map_err(math_error)?;
    let mut workspace = LeastSquaresWorkspace::new(requirements).map_err(math_error)?;
    let mut output = vec![0.0; matrix.columns()];
    solver
        .solve(matrix, right_hand_side, &mut output, &mut workspace)
        .map_err(math_error)?;
    Ok(output)
}

/**
 * Multiply one dense matrix by one vector.
 */
fn matvec(matrix: &DenseMatrix, vector: &[Scalar]) -> Result<Vec<Scalar>, BenchmarkError> {
    if vector.len() != matrix.columns() {
        return Err(BenchmarkError::new("matrix-vector dimension mismatch"));
    }
    let mut output = vec![0.0; matrix.rows()];
    for (row, output_value) in output.iter_mut().enumerate() {
        for (column, &vector_value) in vector.iter().enumerate() {
            *output_value = matrix
                .value(row, column)
                .ok_or_else(|| BenchmarkError::new("matrix entry is missing"))?
                .mul_add(vector_value, *output_value);
        }
    }
    Ok(output)
}

/**
 * Compute the Euclidean norm of `A*x - b` without allocating.
 */
fn residual_norm(
    matrix: &DenseMatrix,
    output: &[Scalar],
    rhs: &[Scalar],
) -> Result<Scalar, BenchmarkError> {
    if output.len() != matrix.columns() || rhs.len() != matrix.rows() {
        return Err(BenchmarkError::new("residual dimension mismatch"));
    }
    let mut maximum: Scalar = 0.0;
    for (row, &rhs_value) in rhs.iter().enumerate() {
        let mut sum = 0.0;
        for (column, &output_value) in output.iter().enumerate() {
            sum = matrix
                .value(row, column)
                .ok_or_else(|| BenchmarkError::new("matrix entry is missing"))?
                .mul_add(output_value, sum);
        }
        maximum = maximum.max((sum - rhs_value).abs());
    }
    if maximum == 0.0 {
        return Ok(0.0);
    }
    let mut sum = 0.0;
    for (row, &rhs_value) in rhs.iter().enumerate() {
        let mut value = 0.0;
        for (column, &output_value) in output.iter().enumerate() {
            value = matrix
                .value(row, column)
                .ok_or_else(|| BenchmarkError::new("matrix entry is missing"))?
                .mul_add(output_value, value);
        }
        let scaled = (value - rhs_value) / maximum;
        sum = scaled.mul_add(scaled, sum);
    }
    Ok(maximum * sum.sqrt())
}

/**
 * Compute the Euclidean distance between two vectors.
 */
fn euclidean_distance(left: &[Scalar], right: &[Scalar]) -> Scalar {
    let mut maximum: Scalar = 0.0;
    for (left, right) in left.iter().zip(right) {
        maximum = maximum.max((left - right).abs());
    }
    if maximum == 0.0 {
        return 0.0;
    }
    let mut sum = 0.0;
    for (left, right) in left.iter().zip(right) {
        let scaled = (left - right) / maximum;
        sum = scaled.mul_add(scaled, sum);
    }
    maximum * sum.sqrt()
}

/**
 * Compute a normalized backward error for one least-squares solution.
 */
fn backward_error(
    matrix: &DenseMatrix,
    output: &[Scalar],
    rhs: &[Scalar],
    residual: Scalar,
) -> Scalar {
    let norm_a = matrix
        .values()
        .iter()
        .fold(0.0 as Scalar, |maximum, value| maximum.max(value.abs()));
    let norm_x = output
        .iter()
        .fold(0.0 as Scalar, |maximum, value| maximum.max(value.abs()));
    let norm_b = rhs
        .iter()
        .fold(0.0 as Scalar, |maximum, value| maximum.max(value.abs()));
    let denominator = norm_a * norm_x + norm_b;
    if denominator == 0.0 {
        residual
    } else {
        residual / denominator
    }
}

/**
 * Read one positive matrix dimension.
 */
fn dimension(parameters: &BenchmarkParameters, name: &str) -> Result<usize, BenchmarkError> {
    let value = parameters
        .integer(name)
        .ok_or_else(|| BenchmarkError::new(format!("missing {name}")))?;
    usize::try_from(value)
        .ok()
        .filter(|value| *value > 0 && *value <= 4_096)
        .ok_or_else(|| BenchmarkError::new(format!("{name} must be between 1 and 4096")))
}

/**
 * Deterministic 64-bit linear congruential generator.
 */
struct LinearCongruential {
    state: u64,
}

impl LinearCongruential {
    /**
     * Create a generator with one nonzero seed.
     */
    fn new(seed: u64) -> Self {
        Self { state: seed | 1 }
    }

    /**
     * Advance and return one value in `[-1, 1]`.
     */
    fn next_signed(&mut self) -> Scalar {
        self.state = self
            .state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        ((self.state >> 11) as Scalar / (1u64 << 53) as Scalar) * 2.0 - 1.0
    }
}

/**
 * Convert one mathematical error into the benchmark error surface.
 */
fn math_error(error: boundless_math::MathError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Register mathematical least-squares workloads.
 */
pub fn register(registry: &mut BenchmarkRegistry) -> Result<(), crate::registry::RegistryError> {
    registry.register(LeastSquaresWorkload::new())
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Build deterministic workload settings for module tests.
     */
    fn settings() -> WorkloadSettings {
        WorkloadSettings {
            logical_tick_ns: 1_000_000,
            execution_budget_ns: 250_000,
            warmup_operations: 0,
            iterations: 3,
            repetitions: 1,
            batch_size: 1,
            seed: 7,
            max_workload_duration_ns: 60_000_000_000,
        }
    }

    /**
     * Build parameters for one mathematical workload instance.
     */
    fn parameters(solver: &str, rows: usize, columns: usize, dataset: &str) -> BenchmarkParameters {
        BenchmarkParameters::new()
            .with("solver", solver)
            .with("rows", rows as i64)
            .with("columns", columns as i64)
            .with("dataset", dataset)
    }

    /**
     * Execute and verify one prepared workload repeatedly.
     */
    fn run(parameters: &BenchmarkParameters, settings: &WorkloadSettings) {
        let workload = LeastSquaresWorkload::new();
        let mut prepared = workload.prepare(parameters, settings).expect("prepare");
        for _ in 0..settings.iterations {
            prepared.operation().expect("operation");
        }
        prepared.verify().expect("verify");
        assert!(prepared.details().is_some());
    }

    /**
     * Verify representative supported solver and dataset combinations.
     */
    #[test]
    fn supported_combinations_solve_and_verify() {
        let settings = settings();
        for solver in ["normal_equations_cholesky", "householder_qr", "svd"] {
            run(&parameters(solver, 6, 6, "well_conditioned"), &settings);
            run(&parameters(solver, 12, 6, "random"), &settings);
            run(&parameters(solver, 6, 6, "damped"), &settings);
        }
        run(
            &parameters("householder_qr", 12, 6, "moderately_ill_conditioned"),
            &settings,
        );
        run(
            &parameters("svd", 12, 6, "severely_ill_conditioned"),
            &settings,
        );
        run(&parameters("svd", 12, 6, "rank_deficient"), &settings);
        run(&parameters("svd", 4, 7, "random"), &settings);
    }

    /**
     * Verify that unsupported shapes fail during preparation.
     */
    #[test]
    fn unsupported_shapes_are_rejected() {
        let workload = LeastSquaresWorkload::new();
        let settings = settings();
        assert!(
            workload
                .prepare(&parameters("householder_qr", 4, 7, "random"), &settings)
                .is_err()
        );
        assert!(
            workload
                .prepare(&parameters("unknown", 4, 4, "random"), &settings)
                .is_err()
        );
        assert!(
            workload
                .prepare(&parameters("svd", 0, 4, "random"), &settings)
                .is_err()
        );
    }
}
