use std::cmp::Ordering;
use std::collections::BTreeMap;

use boundless_state::{Error, Registry};
use serde::Serialize;

fn assert_matches_serde_json<T>(value: T)
where
    T: Serialize + Send + Sync + 'static,
{
    let expected = serde_json::to_value(&value).unwrap();
    let registry = Registry::new();
    registry.register("/value", value).unwrap();
    assert_eq!(registry.read("/value").unwrap(), expected);
}

fn assert_rejected<T>(value: T)
where
    T: Serialize + Send + Sync + 'static,
{
    let registry = Registry::new();
    assert!(matches!(
        registry.register("/value", value),
        Err(Error::Serialization(_))
    ));
}

#[derive(Serialize)]
struct Newtype(i32);

#[derive(Serialize)]
struct FloatNewtype(f64);

#[derive(Serialize)]
struct TupleStruct(i32, String, bool);

#[derive(Serialize)]
struct Record {
    id: u64,
    label: Option<String>,
    values: Vec<f64>,
}

#[derive(Serialize)]
enum Shape {
    Unit,
    Newtype(i64),
    Tuple(i32, String),
    Struct { x: f32, values: Vec<u8> },
}

#[derive(Serialize)]
enum FloatShape {
    Newtype(f64),
    Tuple(i32, f32),
    Struct { x: f64 },
}

#[derive(PartialEq, Eq, PartialOrd, Ord, Serialize)]
enum KeyShape {
    Unit,
    Newtype(i64),
}

#[derive(Serialize)]
struct KeyMaps {
    integers: BTreeMap<i32, String>,
    unsigned: BTreeMap<u64, u8>,
    booleans: BTreeMap<bool, u8>,
    characters: BTreeMap<char, u8>,
    strings: BTreeMap<String, Vec<Option<i32>>>,
}

#[derive(Clone, Copy, Debug)]
struct FloatKey(f64);

impl PartialEq for FloatKey {
    fn eq(&self, other: &Self) -> bool {
        self.0.total_cmp(&other.0) == Ordering::Equal
    }
}

impl Eq for FloatKey {}

impl PartialOrd for FloatKey {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for FloatKey {
    fn cmp(&self, other: &Self) -> Ordering {
        self.0.total_cmp(&other.0)
    }
}

impl Serialize for FloatKey {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        serializer.serialize_f64(self.0)
    }
}

#[derive(Clone, Copy, Debug)]
struct FloatKey32(f32);

impl PartialEq for FloatKey32 {
    fn eq(&self, other: &Self) -> bool {
        self.0.total_cmp(&other.0) == Ordering::Equal
    }
}

impl Eq for FloatKey32 {}

impl PartialOrd for FloatKey32 {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for FloatKey32 {
    fn cmp(&self, other: &Self) -> Ordering {
        self.0.total_cmp(&other.0)
    }
}

impl Serialize for FloatKey32 {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        serializer.serialize_f32(self.0)
    }
}

struct ByteValue(&'static [u8]);

impl Serialize for ByteValue {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        serializer.serialize_bytes(self.0)
    }
}

struct Collected(u32);

impl Serialize for Collected {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        serializer.collect_str(&self.0)
    }
}

#[test]
fn primitive_and_compound_values_match_serde_json() {
    assert_matches_serde_json(false);
    assert_matches_serde_json(true);
    assert_matches_serde_json(i8::MIN);
    assert_matches_serde_json(i8::MAX);
    assert_matches_serde_json(i16::MIN);
    assert_matches_serde_json(i32::MIN);
    assert_matches_serde_json(i64::MIN);
    assert_matches_serde_json(i64::MAX);
    assert_matches_serde_json(i128::from(i64::MIN));
    assert_matches_serde_json(u8::MAX);
    assert_matches_serde_json(u16::MAX);
    assert_matches_serde_json(u32::MAX);
    assert_matches_serde_json(u64::MAX);
    assert_matches_serde_json(u128::from(u64::MAX));
    assert_matches_serde_json(0.0_f32);
    assert_matches_serde_json(-0.0_f32);
    assert_matches_serde_json(1.25_f32);
    assert_matches_serde_json(f32::MIN);
    assert_matches_serde_json(f32::MAX);
    assert_matches_serde_json(0.0_f64);
    assert_matches_serde_json(-0.0_f64);
    assert_matches_serde_json(1.25_f64);
    assert_matches_serde_json(f64::MIN);
    assert_matches_serde_json(f64::MAX);
    assert_matches_serde_json('a');
    assert_matches_serde_json('é');
    assert_matches_serde_json('🙂');
    assert_matches_serde_json("");
    assert_matches_serde_json("state text");
    assert_matches_serde_json(String::from("owned"));
    assert_matches_serde_json(());
    assert_matches_serde_json(None::<u32>);
    assert_matches_serde_json(Some(7_u32));
    assert_matches_serde_json(Vec::<i32>::new());
    assert_matches_serde_json(vec![-2, 0, 5]);
    assert_matches_serde_json([1_u8, 2, 3]);
    assert_matches_serde_json((1_i32, "tuple", false));

    assert_matches_serde_json(Newtype(-9));
    assert_matches_serde_json(TupleStruct(4, "tuple".into(), true));
    assert_matches_serde_json(Record {
        id: 42,
        label: Some("value".into()),
        values: vec![1.0, 2.5],
    });
    assert_matches_serde_json(Shape::Unit);
    assert_matches_serde_json(Shape::Newtype(-3));
    assert_matches_serde_json(Shape::Tuple(8, "variant".into()));
    assert_matches_serde_json(Shape::Struct {
        x: 1.5,
        values: vec![1, 2, 3],
    });
    assert_matches_serde_json(ByteValue(&[0, 1, 127, 255]));
    assert_matches_serde_json(Collected(37));
    assert_matches_serde_json(serde_json::json!({
        "array": [1, 2, null, true, "text"],
        "object": {"nested": 1.5}
    }));
}

#[test]
fn map_keys_match_serde_json() {
    assert_matches_serde_json(KeyMaps {
        integers: BTreeMap::from([(-2, "negative".into()), (7, "positive".into())]),
        unsigned: BTreeMap::from([(0, 0), (u64::MAX, 255)]),
        booleans: BTreeMap::from([(false, 1), (true, 2)]),
        characters: BTreeMap::from([('a', 1), ('é', 2)]),
        strings: BTreeMap::from([
            ("first".into(), vec![Some(1), None]),
            ("second".into(), Vec::new()),
        ]),
    });
    assert_matches_serde_json(BTreeMap::from([
        (FloatKey(-2.25), 1_u8),
        (FloatKey(0.0), 2),
        (FloatKey(1.5), 3),
        (FloatKey(f64::MIN_POSITIVE), 4),
        (FloatKey(f64::MAX), 5),
    ]));
    assert_matches_serde_json(BTreeMap::from([
        (FloatKey32(-0.0), 1_u8),
        (FloatKey32(0.1), 2),
        (FloatKey32(f32::MAX), 3),
        (FloatKey32(f32::MIN_POSITIVE), 4),
        (FloatKey32(-1e20), 5),
    ]));
    assert_matches_serde_json(BTreeMap::from([(KeyShape::Unit, 1_u8)]));
    let unsupported_key = BTreeMap::from([(KeyShape::Newtype(2), 1_u8)]);
    assert!(serde_json::to_value(&unsupported_key).is_err());
    assert_rejected(unsupported_key);
}

#[test]
fn out_of_range_integers_fail_like_serde_json() {
    assert!(serde_json::to_value(i128::MAX).is_err());
    assert!(serde_json::to_value(i128::MIN).is_err());
    assert!(serde_json::to_value(u128::MAX).is_err());
    assert_rejected(i128::MAX);
    assert_rejected(i128::MIN);
    assert_rejected(u128::MAX);
}

#[test]
fn non_finite_floats_are_rejected_recursively() {
    assert_rejected(f32::NAN);
    assert_rejected(f32::INFINITY);
    assert_rejected(f64::NEG_INFINITY);
    assert_rejected(Some(f64::NAN));
    assert_rejected(vec![1.0, f64::NAN]);
    assert_rejected(BTreeMap::from([("value", f64::INFINITY)]));
    assert_rejected((1.0_f64, f32::NAN));
    assert_rejected(Shape::Struct {
        x: f32::NAN,
        values: Vec::new(),
    });
    assert_rejected(FloatNewtype(f64::NAN));
    assert_rejected(FloatShape::Newtype(f64::INFINITY));
    assert_rejected(FloatShape::Tuple(1, f32::NAN));
    assert_rejected(FloatShape::Struct {
        x: f64::NEG_INFINITY,
    });
    let non_finite_key = BTreeMap::from([(FloatKey(f64::NAN), 1_u8)]);
    assert!(serde_json::to_value(&non_finite_key).is_err());
    assert_rejected(non_finite_key);
}
