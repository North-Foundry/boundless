use super::write_field;

/**
 * Verify CSV fields quote delimiters, escaped quotes, and embedded newlines.
 */
#[test]
fn fields_escape_special_characters() {
    let mut field = Vec::new();
    write_field(&mut field, "axis,\"one\"\nunit").unwrap();
    assert_eq!(field, b"\"axis,\"\"one\"\"\nunit\"");
}

/**
 * Verify simple CSV fields remain unquoted.
 */
#[test]
fn fields_leave_simple_values_unquoted() {
    let mut field = Vec::new();
    write_field(&mut field, "X.position").unwrap();
    assert_eq!(field, b"X.position");
}
