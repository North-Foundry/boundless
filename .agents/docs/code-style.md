# Code style

## Rust source organization

Give every source file a clear responsibility. Keep substantial domain types, traits, algorithms, configuration, runtime state, errors, serialization, and CLI concerns in cohesive modules. Keep tightly coupled definitions together when that improves readability. Prefer files below roughly 200–300 lines where practical and use cohesion to guide file boundaries.

Keep `lib.rs` and `mod.rs` focused on module declarations, visibility, deliberate re-exports, and crate-level documentation. Keep `main.rs` focused on initialization, dispatch, and top-level error handling. Review module boundaries as each milestone is completed.

Avoid catch-all modules such as `utils.rs`, `helpers.rs`, `common.rs`, and `types.rs`. Use domain-specific names.

## Naming

Use complete, descriptive English identifiers for project-defined APIs and local names. Prefer names such as `elapsed_time`, `target_position`, and `axis_configuration` over cryptic abbreviations. Keep Rust- or dependency-mandated names unchanged. Narrowly scoped conventional mathematical symbols are acceptable when their meaning is clear.

Write source code, documentation, comments, and identifiers in English.

## Documentation

Document every project-defined function and method, including private helpers and tests. Use multiline Rust documentation blocks, even for one-sentence descriptions:

```rust
/**
 * Calculate the interpolated position between two points.
 */
```

Explain responsibility and, when relevant, units, invariants, errors, and side effects. Keep comments useful and close to the behavior they explain. Remove placeholders and dead code from completed work.

## Errors and dependencies

Represent expected invalid input and domain failures with explicit, predictable errors. Avoid panics for user-controlled or runtime inputs. Use `Scalar` (`f64`) consistently for project numerical APIs. Keep dependencies minimal and introduce no `unsafe` without a concrete, documented need.
