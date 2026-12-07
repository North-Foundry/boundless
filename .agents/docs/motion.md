# Motion

A `Path` consumes finite geometric progress in the closed interval [0, 1] and writes every coordinate in axis-space order into a caller-provided slice. Implementations keep their axis space and output deterministic for their lifetime. Progress parameterizes geometry and carries no physical distance or timing semantics. The public `validate_path_sample` helper checks progress and the slice dimension. Custom implementations should preserve their exact endpoints and return errors for invalid inputs or non-finite results.

`LinearPath` validates that both absolute endpoints belong to compatible axis spaces. It evaluates each component from those endpoints using the same progress across all axes. Stationary components and zero-length paths are valid. Endpoint samples preserve the stored coordinates exactly.

`TimedMovement` pairs any owned path with a positive `Duration`. Construction samples and validates both endpoints. Use `TimedMovement::from_boxed` when selecting a path from a heterogeneous collection. Sampling receives elapsed time explicitly, rejects time beyond the duration and rounds the ratio of interior integer nanosecond counts to binary64 progress. An interior ratio that rounds to one is kept one representable step below the endpoint. The stored endpoints supply samples at elapsed zero and at the full duration. Callers must discard the output buffer after an error.

Applications implement geometry in external Rust crates through the SDK. Future behavioral primitives may need direction changes, dynamic feed, stopping conditions, or process feedback. This foundation permits velocity discontinuities at boundaries and provides no physical motion planning.
