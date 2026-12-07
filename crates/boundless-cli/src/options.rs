use std::{path::PathBuf, time::Duration};

use boundless_sdk::Scalar;

use crate::error::ArgumentError;

pub(crate) struct Options {
    values: std::collections::BTreeMap<String, String>,
    pub(crate) overwrite: bool,
}

impl Options {
    /**
     * Return an optional parsed option value.
     */
    pub(crate) fn value(&self, name: &str) -> Option<&str> {
        self.values.get(name).map(String::as_str)
    }
}

/**
 * Parse equals-style and separate option values while preserving negative values.
 */
pub(crate) fn parse_options(
    tokens: &[String],
    allowed_names: &[&str],
) -> Result<Options, ArgumentError> {
    let mut result = Options {
        values: Default::default(),
        overwrite: false,
    };
    let mut index = 0;
    while index < tokens.len() {
        let token = &tokens[index];
        let Some(option) = token.strip_prefix("--") else {
            return Err(ArgumentError(format!("unexpected argument `{token}`")));
        };
        let (name, inline) = option
            .split_once('=')
            .map_or((option, None), |(name, value)| (name, Some(value)));
        if name == "overwrite" && inline.is_none() {
            if result.overwrite {
                return Err(ArgumentError(
                    "option `--overwrite` was provided more than once".into(),
                ));
            }
            result.overwrite = true;
        } else if allowed_names.contains(&name) {
            let value = match inline {
                Some(value) => value.to_owned(),
                None => {
                    index += 1;
                    let value = tokens.get(index).ok_or_else(|| {
                        ArgumentError(format!("option `--{name}` requires a value"))
                    })?;
                    if value.starts_with("--") {
                        return Err(ArgumentError(format!(
                            "option `--{name}` requires a value before `{value}`"
                        )));
                    }
                    value.clone()
                }
            };
            if result.values.insert(name.to_owned(), value).is_some() {
                return Err(ArgumentError(format!(
                    "option `--{name}` was provided more than once"
                )));
            }
        } else {
            return Err(ArgumentError(format!("unknown option `--{name}`")));
        }
        index += 1;
    }
    Ok(result)
}

/**
 * Return the value of a required option or a clear missing-option error.
 */
pub(crate) fn required<'a>(options: &'a Options, name: &str) -> Result<&'a str, ArgumentError> {
    options
        .value(name)
        .ok_or_else(|| ArgumentError(format!("missing required option `--{name}`")))
}

/**
 * Return a required nonempty output path.
 */
pub(crate) fn required_path(options: &Options, name: &str) -> Result<PathBuf, ArgumentError> {
    let path = required(options, name)?;
    if path.is_empty() {
        return Err(ArgumentError(format!(
            "option `--{name}` must not be empty"
        )));
    }
    Ok(PathBuf::from(path))
}

/**
 * Parse nonempty axis names in their declared order.
 */
pub(crate) fn split_names(value: &str, option: &str) -> Result<Vec<String>, ArgumentError> {
    let names: Vec<_> = value.split(',').map(str::trim).collect();
    if names.iter().any(|name| name.is_empty()) {
        return Err(ArgumentError(format!(
            "`--{option}` must contain comma-separated nonempty names"
        )));
    }
    Ok(names.into_iter().map(str::to_owned).collect())
}

/**
 * Parse a comma-separated list of finite decimal coordinates.
 */
pub(crate) fn split_numbers(value: &str, option: &str) -> Result<Vec<Scalar>, ArgumentError> {
    value
        .split(',')
        .map(|part| {
            let number = part.trim().parse::<Scalar>().map_err(|_| {
                ArgumentError(format!("`--{option}` contains invalid number `{part}`"))
            })?;
            if !number.is_finite() {
                return Err(ArgumentError(format!("`--{option}` values must be finite")));
            }
            Ok(number)
        })
        .collect()
}

/**
 * Convert a positive integer duration option to nanoseconds safely.
 */
pub(crate) fn duration_from(
    value: &str,
    option: &str,
    unit_ns: u64,
) -> Result<Duration, ArgumentError> {
    let count = value
        .parse::<u64>()
        .map_err(|_| ArgumentError(format!("`--{option}` must be a positive integer")))?;
    if count == 0 {
        return Err(ArgumentError(format!(
            "`--{option}` must be greater than zero"
        )));
    }
    let nanos = count
        .checked_mul(unit_ns)
        .ok_or_else(|| ArgumentError(format!("`--{option}` is too large")))?;
    Ok(Duration::from_nanos(nanos))
}
