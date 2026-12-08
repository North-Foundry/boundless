# Mathematics

`Scalar` is native `f64`. Points are affine positions and vectors are displacements. Both store a positive, runtime-defined number of finite components in immutable, ordered storage. Dimension-sensitive operations reject mismatches. Vector addition, subtraction, scaling, division, dot products, norms and normalization operate independently of coordinate units. Points support displacement, translation, distance and linear interpolation.

Norms and normalization first scale by the largest magnitude. The scaled sum of squares prevents intermediate overflow and avoids rounding each subnormal square separately. The dot product accumulates in component order and can lose precision from cancellation or reject overflowing partial sums. Binary64 rounding and underflow still apply. Interpolation preserves exact endpoints and handles opposite-sign coordinates without first subtracting them. Unrepresentable zero and origin allocation sizes return an error.

The standard crate provides `EuclideanMetric`, which delegates displacement and norm calculation to these affine point and vector operations. Core retains the shared `euclidean_linear_length` measurement used by the planner and `TimedMovement` defaults. A coordinate-space distance that overflows stays unavailable for duration-based interpolation. Linear diagnostics subtract before dividing for nearby coordinates, and halve the endpoints and time when the raw signed displacement overflows.

Use exact equality for exact comparisons and `Tolerance::new(absolute, relative)` for approximate ones. Each pair of components may differ by at most the larger of the absolute tolerance and the relative tolerance times the larger component magnitude. Tolerances are finite and nonnegative. Non-finite scalar inputs never approximately compare equal.

Incremental axis targets add finite offsets to finite current coordinates. If
the result is not representable as a finite `Scalar`, target resolution fails;
rotary coordinates are not implicitly wrapped. Cursor boundary times use an
exact ratio of binary64 distance and speed and round upward to integer
nanoseconds. Interior interpolation and cursor positions still use binary64
arithmetic and therefore retain normal rounding limitations.
