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
    AnalyticalConsistent,
    AnalyticalInconsistent,
    AnalyticalMinimumNorm,
    ControlledConditioning,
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
            "analytical_consistent" => Ok(Self::AnalyticalConsistent),
            "analytical_inconsistent" => Ok(Self::AnalyticalInconsistent),
            "analytical_minimum_norm" => Ok(Self::AnalyticalMinimumNorm),
            "controlled_conditioning" => Ok(Self::ControlledConditioning),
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
            Self::AnalyticalConsistent => "analytical_consistent",
            Self::AnalyticalInconsistent => "analytical_inconsistent",
            Self::AnalyticalMinimumNorm => "analytical_minimum_norm",
            Self::ControlledConditioning => "controlled_conditioning",
        }
    }

    /**
     * Return the reference rank tolerance used to build the accuracy target.
     */
    fn reference_tolerance(self) -> Scalar {
        match self {
            Self::RankDeficient => 1e-12,
            Self::AnalyticalMinimumNorm => 1e-12,
            _ => 1e-14,
        }
    }

    /**
     * Return the accepted solution error for benchmark verification.
     */
    fn solution_tolerance(self) -> Scalar {
        match self {
            Self::WellConditioned | Self::RankDeficient | Self::Damped => 1e-4,
            Self::AnalyticalConsistent | Self::AnalyticalInconsistent => 1e-4,
            Self::AnalyticalMinimumNorm => 1e-4,
            Self::ModeratelyIllConditioned | Self::Random | Self::ControlledConditioning => 1e-3,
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
                    ParameterSpec::optional("conditioning", ParameterKind::Float),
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
        let conditioning = parameters.float("conditioning").unwrap_or(1e6);
        if !conditioning.is_finite() || conditioning < 1.0 {
            return Err(BenchmarkError::new(
                "conditioning must be finite and at least one",
            ));
        }
        let fixture =
            dataset_fixture(dataset, rows, columns, damping, settings.seed, conditioning)?;
        let solver = solver_choice.build(tolerance)?;
        let requirements = solver
            .workspace_requirements(fixture.matrix.rows(), fixture.matrix.columns())
            .map_err(math_error)?;
        let workspace = LeastSquaresWorkspace::new(requirements).map_err(math_error)?;
        let output_columns = fixture.matrix.columns();
        Ok(Box::new(PreparedLeastSquares {
            solver,
            solver_choice,
            dataset,
            matrix: fixture.matrix,
            rhs: fixture.rhs,
            output: vec![0.0; output_columns],
            workspace,
            reference_solution: fixture.solution,
            reference_residual: fixture.residual,
            expected_rank: fixture.expected_rank,
            expected_condition_range: fixture.condition_range,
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
    expected_rank: Option<usize>,
    expected_condition_range: Option<(Scalar, Scalar)>,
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
        let reference_norm = stable_vector_norm(&self.reference_solution);
        let relative_solution_error = solution_error / reference_norm.max(Scalar::MIN_POSITIVE);
        let relative_residual = residual / stable_vector_norm(&self.rhs).max(Scalar::MIN_POSITIVE);
        let optimality_residual =
            optimality_residual(&self.matrix, &self.output, &self.rhs).ok()?;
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
            solution_error: Some(solution_error),
            relative_solution_error: Some(relative_solution_error),
            residual_norm: Some(residual),
            relative_residual: Some(relative_residual),
            backward_error: Some(backward_error),
            optimality_residual: Some(optimality_residual),
            estimated_rank: diagnostics.estimated_rank.map(|rank| rank as u64),
            expected_rank: self.expected_rank.map(|rank| rank as u64),
            condition_number: diagnostics.condition_number,
            expected_condition_number_min: self
                .expected_condition_range
                .map(|(minimum, _)| minimum),
            expected_condition_number_max: self
                .expected_condition_range
                .map(|(_, maximum)| maximum),
            iterations: diagnostics.iterations.map(|iterations| iterations as u64),
            successful_solves: Some(1),
            failed_solves: Some(0),
            ..WorkloadDetails::default()
        })
    }
}

/**
 * One benchmark input with an independently constructed accuracy reference.
 */
struct ReferenceFixture {
    matrix: DenseMatrix,
    rhs: Vec<Scalar>,
    solution: Vec<Scalar>,
    residual: Scalar,
    expected_rank: Option<usize>,
    condition_range: Option<(Scalar, Scalar)>,
}

/**
 * Build one deterministic dataset and its accuracy reference.
 *
 * Analytical datasets derive the expected solution from known singular
 * vectors, singular values and null-space perturbations. They do not use the
 * measured SVD implementation as their own reference.
 */
fn dataset_fixture(
    dataset: Dataset,
    rows: usize,
    columns: usize,
    damping: Scalar,
    seed: u64,
    conditioning: Scalar,
) -> Result<ReferenceFixture, BenchmarkError> {
    match dataset {
        Dataset::AnalyticalConsistent => {
            analytical_fixture(rows, columns, seed, 1e3, rows.min(columns), false)
        }
        Dataset::AnalyticalInconsistent => {
            analytical_fixture(rows, columns, seed, 1e4, rows.min(columns), true)
        }
        Dataset::AnalyticalMinimumNorm => {
            let rank = rows.min(columns);
            if rank < 2 {
                return Err(BenchmarkError::new(
                    "analytical minimum-norm datasets require at least two dimensions",
                ));
            }
            analytical_fixture(rows, columns, seed, 1e6, rank - 1, false)
        }
        Dataset::ControlledConditioning => {
            analytical_fixture(rows, columns, seed, conditioning, rows.min(columns), false)
        }
        Dataset::Damped => {
            let (matrix, rhs) = damped_fixture(rows, columns, damping, seed)?;
            let (reference, diagnostics) =
                reference_solution(&matrix, &rhs, dataset.reference_tolerance())?;
            let reference_residual = residual_norm(&matrix, &reference, &rhs)?;
            Ok(ReferenceFixture {
                matrix,
                rhs,
                solution: reference,
                residual: reference_residual,
                expected_rank: diagnostics.estimated_rank,
                condition_range: diagnostics.condition_number.map(|value| (value, value)),
            })
        }
        _ => {
            let matrix = dataset_matrix(dataset, rows, columns, seed)?;
            let truth = truth_vector(columns);
            let rhs = matvec(&matrix, &truth)?;
            let (reference, diagnostics) =
                reference_solution(&matrix, &rhs, dataset.reference_tolerance())?;
            let reference_residual = residual_norm(&matrix, &reference, &rhs)?;
            Ok(ReferenceFixture {
                matrix,
                rhs,
                solution: reference,
                residual: reference_residual,
                expected_rank: diagnostics.estimated_rank,
                condition_range: diagnostics.condition_number.map(|value| (value, value)),
            })
        }
    }
}

/**
 * Construct a matrix `A = U * S * Vᵀ` with known factors and reference solution.
 */
fn analytical_fixture(
    rows: usize,
    columns: usize,
    seed: u64,
    conditioning: Scalar,
    rank: usize,
    inconsistent: bool,
) -> Result<ReferenceFixture, BenchmarkError> {
    let count = rows.min(columns);
    if rank == 0 || rank > count {
        return Err(BenchmarkError::new(
            "analytical rank must be positive and at most the smaller dimension",
        ));
    }
    if !conditioning.is_finite() || conditioning < 1.0 {
        return Err(BenchmarkError::new(
            "analytical conditioning must be finite and at least one",
        ));
    }
    let left = orthonormal_basis(rows, count, seed ^ 0x9e37_79b9_7f4a_7c15);
    let right = orthonormal_basis(columns, count, seed.rotate_left(17) ^ 0xd1b5_4a32_d192_ed03);
    let mut singular_values = vec![0.0; count];
    for (index, value) in singular_values.iter_mut().enumerate() {
        if index < rank {
            *value = if count == 1 {
                1.0
            } else {
                let fraction = index as Scalar / (count - 1) as Scalar;
                10.0_f64.powf(-fraction * conditioning.log10())
            };
        }
    }
    let mut coefficients = vec![0.0; count];
    for (index, coefficient) in coefficients.iter_mut().enumerate().take(rank) {
        let magnitude = 1.0 + 0.5 * index as Scalar;
        *coefficient = if index % 2 == 0 {
            magnitude
        } else {
            -magnitude
        };
    }
    let mut values = vec![0.0; rows * columns];
    for row in 0..rows {
        for column in 0..columns {
            let mut value = 0.0;
            for index in 0..rank {
                value = left[row * count + index].mul_add(
                    singular_values[index] * right[column * count + index],
                    value,
                );
            }
            values[row * columns + column] = value;
        }
    }
    let matrix = DenseMatrix::new(rows, columns, values).map_err(math_error)?;
    let mut solution = vec![0.0; columns];
    for column in 0..columns {
        for index in 0..rank {
            solution[column] =
                right[column * count + index].mul_add(coefficients[index], solution[column]);
        }
    }
    let mut rhs = vec![0.0; rows];
    for row in 0..rows {
        for index in 0..rank {
            rhs[row] = left[row * count + index]
                .mul_add(singular_values[index] * coefficients[index], rhs[row]);
        }
    }
    let mut residual = 0.0;
    if inconsistent && rows > rank {
        let mut remainder = vec![0.0; rows];
        for (row, value) in remainder.iter_mut().enumerate() {
            let phase = (row as Scalar + 1.0) * (1.0 + (seed % 17) as Scalar) * 0.31;
            *value = phase.sin() + 0.25 * (phase * 0.5).cos();
        }
        for _pass in 0..2 {
            for index in 0..rank {
                let mut projection = 0.0;
                for (row, value) in remainder.iter().enumerate() {
                    projection = left[row * count + index].mul_add(*value, projection);
                }
                for (row, value) in remainder.iter_mut().enumerate() {
                    *value = left[row * count + index].mul_add(-projection, *value);
                }
            }
        }
        for (row, value) in rhs.iter_mut().enumerate() {
            *value += remainder[row];
        }
        residual = stable_vector_norm(&remainder);
    }
    let expected_condition = if rank > 1 {
        singular_values[0] / singular_values[rank - 1]
    } else {
        1.0
    };
    Ok(ReferenceFixture {
        matrix,
        rhs,
        solution,
        residual,
        expected_rank: Some(rank),
        condition_range: Some((expected_condition, expected_condition)),
    })
}

/**
 * Build `count` orthonormal columns in `dimension` dimensions using Givens rotations.
 */
fn orthonormal_basis(dimension: usize, count: usize, seed: u64) -> Vec<Scalar> {
    let mut values = vec![0.0; dimension * count];
    for index in 0..count {
        values[index * count + index] = 1.0;
    }
    for pass in 0..3 {
        for left in 0..count {
            for right in (left + 1)..count {
                let phase = (seed % 10_007) as Scalar * 0.001
                    + pass as Scalar * 0.37
                    + left as Scalar * 0.11
                    + right as Scalar * 0.23;
                let angle = 0.35 * phase.sin();
                let cosine = angle.cos();
                let sine = angle.sin();
                for row in 0..dimension {
                    let left_value = values[row * count + left];
                    let right_value = values[row * count + right];
                    values[row * count + left] = cosine * left_value - sine * right_value;
                    values[row * count + right] = sine * left_value + cosine * right_value;
                }
            }
        }
    }
    values
}

/**
 * Compute a Euclidean norm with scale normalization.
 */
fn stable_vector_norm(values: &[Scalar]) -> Scalar {
    let maximum = values
        .iter()
        .fold(0.0 as Scalar, |maximum, value| maximum.max(value.abs()));
    if maximum == 0.0 {
        return 0.0;
    }
    let mut sum = 0.0;
    for value in values {
        let scaled = value / maximum;
        sum = scaled.mul_add(scaled, sum);
    }
    maximum * sum.sqrt()
}

/**
 * Build one deterministic non-analytical matrix.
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
        Dataset::AnalyticalConsistent
        | Dataset::AnalyticalInconsistent
        | Dataset::AnalyticalMinimumNorm
        | Dataset::ControlledConditioning => {
            return Err(BenchmarkError::new(
                "analytical datasets are constructed from known factors",
            ));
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
            values[row * columns + column] = generator.next_signed();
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
 *
 * This remains the comparative reference for datasets without an independent
 * analytical construction. It is not used as the reference for either the
 * analytical datasets or the SVD solver's own correctness claims.
 */
fn reference_solution(
    matrix: &DenseMatrix,
    right_hand_side: &[Scalar],
    tolerance: Scalar,
) -> Result<(Vec<Scalar>, LeastSquaresDiagnostics), BenchmarkError> {
    let solver = SvdLeastSquares::new()
        .with_rank_tolerances(0.0, tolerance)
        .map_err(math_error)?;
    let requirements = solver
        .workspace_requirements(matrix.rows(), matrix.columns())
        .map_err(math_error)?;
    let mut workspace = LeastSquaresWorkspace::new(requirements).map_err(math_error)?;
    let mut output = vec![0.0; matrix.columns()];
    let diagnostics = solver
        .solve(matrix, right_hand_side, &mut output, &mut workspace)
        .map_err(math_error)?;
    Ok((output, diagnostics))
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
 * Compute the normalized least-squares optimality residual
 * `||Aᵀ(A*x - b)|| / (||A|| * (||A|| * ||x|| + ||b||))`.
 */
fn optimality_residual(
    matrix: &DenseMatrix,
    output: &[Scalar],
    rhs: &[Scalar],
) -> Result<Scalar, BenchmarkError> {
    if output.len() != matrix.columns() || rhs.len() != matrix.rows() {
        return Err(BenchmarkError::new("optimality dimension mismatch"));
    }
    let mut residual = vec![0.0; matrix.rows()];
    for (row, residual_value) in residual.iter_mut().enumerate() {
        let mut sum = 0.0;
        for (column, &output_value) in output.iter().enumerate() {
            sum = matrix
                .value(row, column)
                .ok_or_else(|| BenchmarkError::new("matrix entry is missing"))?
                .mul_add(output_value, sum);
        }
        *residual_value = sum - rhs[row];
    }
    let residual_norm = stable_vector_norm(&residual);
    if residual_norm == 0.0 {
        return Ok(0.0);
    }
    let mut gradient = vec![0.0; matrix.columns()];
    for (column, gradient_value) in gradient.iter_mut().enumerate() {
        let mut sum = 0.0;
        for (row, &residual_value) in residual.iter().enumerate() {
            sum = matrix
                .value(row, column)
                .ok_or_else(|| BenchmarkError::new("matrix entry is missing"))?
                .mul_add(residual_value, sum);
        }
        *gradient_value = sum;
    }
    let gradient_norm = stable_vector_norm(&gradient);
    if gradient_norm == 0.0 {
        return Ok(0.0);
    }
    let matrix_norm = stable_vector_norm(matrix.values());
    let denominator =
        matrix_norm * (matrix_norm * stable_vector_norm(output) + stable_vector_norm(rhs));
    Ok(gradient_norm / denominator.max(Scalar::MIN_POSITIVE))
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

    /**
     * Verify analytical references satisfy the least-squares conditions without
     * consulting the measured solver.
     */
    #[test]
    fn analytical_references_are_independently_consistent() {
        for dataset in [
            Dataset::AnalyticalConsistent,
            Dataset::AnalyticalInconsistent,
            Dataset::AnalyticalMinimumNorm,
            Dataset::ControlledConditioning,
        ] {
            let fixture = dataset_fixture(dataset, 12, 6, 0.1, 11, 1e6).expect("fixture");
            let residual =
                residual_norm(&fixture.matrix, &fixture.solution, &fixture.rhs).expect("residual");
            assert!(
                (residual - fixture.residual).abs() <= 1e-8 * (1.0 + fixture.residual.abs()),
                "{dataset:?} residual {residual} reference {}",
                fixture.residual
            );
            let optimality = optimality_residual(&fixture.matrix, &fixture.solution, &fixture.rhs)
                .expect("optimality");
            assert!(optimality < 1e-10, "{dataset:?} optimality {optimality}");
            assert!(fixture.expected_rank.is_some());
        }
    }

    /**
     * Verify every analytical dataset across representative shapes.
     */
    #[test]
    fn analytical_datasets_run_across_the_matrix() {
        let settings = settings();
        for (rows, columns) in [(3, 3), (6, 3), (8, 4), (12, 6), (18, 12), (32, 16)] {
            for solver in ["normal_equations_cholesky", "householder_qr", "svd"] {
                run(
                    &parameters(solver, rows, columns, "analytical_consistent"),
                    &settings,
                );
                run(
                    &parameters(solver, rows, columns, "analytical_inconsistent"),
                    &settings,
                );
            }
        }
        for (rows, columns) in [(4, 7), (6, 3), (12, 6)] {
            let mut parameters = parameters("svd", rows, columns, "analytical_minimum_norm");
            parameters.insert("tolerance", 1e-12);
            run(&parameters, &settings);
        }
        let mut parameters = parameters("svd", 12, 6, "controlled_conditioning");
        parameters.insert("conditioning", 1e8);
        run(&parameters, &settings);
    }
}
