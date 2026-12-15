use boundless_state::{Error, Registry};
use serde::Serialize;
use serde_json::Value;

/**
 * Compare JSON values while preserving the sign and exact bits of floats.
 */
pub fn assert_json_equivalent(actual: &Value, expected: &Value, context: &str) {
    match (actual, expected) {
        (Value::Null, Value::Null) | (Value::Bool(_), Value::Bool(_)) => {
            assert_eq!(actual, expected, "{context}");
        }
        (Value::String(actual), Value::String(expected)) => {
            assert_eq!(actual, expected, "{context}");
        }
        (Value::Number(actual), Value::Number(expected)) => {
            assert_eq!(actual.is_f64(), expected.is_f64(), "{context}");
            if expected.is_f64() {
                let actual_bits = actual.as_f64().expect("float number").to_bits();
                let expected_bits = expected.as_f64().expect("float number").to_bits();
                assert_eq!(
                    actual_bits, expected_bits,
                    "{context}: actual bits={actual_bits:#018x} ({actual}), expected bits={expected_bits:#018x} ({expected})"
                );
            } else if expected.is_i64() {
                assert_eq!(
                    actual.as_i64(),
                    expected.as_i64(),
                    "{context}: {actual} vs {expected}"
                );
            } else {
                assert_eq!(
                    actual.as_u64(),
                    expected.as_u64(),
                    "{context}: {actual} vs {expected}"
                );
            }
        }
        (Value::Array(actual), Value::Array(expected)) => {
            assert_eq!(actual.len(), expected.len(), "{context}: array length");
            for (index, (actual, expected)) in actual.iter().zip(expected).enumerate() {
                assert_json_equivalent(actual, expected, &format!("{context}[{index}]"));
            }
        }
        (Value::Object(actual), Value::Object(expected)) => {
            assert_eq!(actual.len(), expected.len(), "{context}: object length");
            for (key, expected_value) in expected {
                let actual_value = actual
                    .get(key)
                    .unwrap_or_else(|| panic!("{context}: missing key {key:?}"));
                assert_json_equivalent(actual_value, expected_value, &format!("{context}.{key}"));
            }
        }
        _ => panic!("{context}: {actual:?} does not match {expected:?}"),
    }
}

/**
 * Register one value and compare its cached JSON with serde_json::to_value.
 */
pub fn assert_matches_serde_json<T>(value: T, context: &str)
where
    T: Serialize + Send + Sync + 'static,
{
    let expected = serde_json::to_value(&value)
        .unwrap_or_else(|error| panic!("{context}: serde_json rejected value: {error}"));
    let registry = Registry::new();
    registry
        .register("/value", value)
        .unwrap_or_else(|error| panic!("{context}: registry rejected value: {error}"));
    let actual = registry.read("/value").expect("registered value");
    assert_json_equivalent(&actual, &expected, context);
}

/**
 * Assert that registry serialization rejects a value with Error::Serialization.
 */
pub fn assert_rejected<T>(value: T, context: &str)
where
    T: Serialize + Send + Sync + 'static,
{
    let registry = Registry::new();
    match registry.register("/value", value) {
        Err(Error::Serialization(_)) => {}
        Err(error) => panic!("{context}: expected serialization error, got {error:?}"),
        Ok(_) => panic!("{context}: expected serialization rejection"),
    }
}

/**
 * Assert that serde_json and the registry both reject a value.
 */
pub fn assert_rejected_like_serde_json<T>(value: T, context: &str)
where
    T: Serialize + Send + Sync + 'static,
{
    assert!(
        serde_json::to_value(&value).is_err(),
        "{context}: serde_json unexpectedly accepted value"
    );
    assert_rejected(value, context);
}

/**
 * Serialize one arbitrary entry through a map without imposing Ord or Hash bounds on its key.
 */
pub struct SingleEntryMap<K, V> {
    pub key: K,
    pub value: V,
}

impl<K: Serialize, V: Serialize> Serialize for SingleEntryMap<K, V> {
    /**
     * Emit one map entry using the key and value serializers supplied by serde.
     */
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        use serde::ser::SerializeMap;

        let mut map = serializer.serialize_map(Some(1))?;
        map.serialize_entry(&self.key, &self.value)?;
        map.end()
    }
}
