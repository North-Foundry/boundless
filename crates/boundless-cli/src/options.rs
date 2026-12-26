use std::time::Duration;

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
