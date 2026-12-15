use std::cmp::Ordering;
use std::collections::BTreeMap;

use boundless_state::{Error, Registry};
use serde::Serialize;
use serde::ser::{SerializeMap, SerializeSeq};
use serde_json::Value;

mod serializer_support;

use serializer_support::{
    SingleEntryMap, assert_matches_serde_json, assert_rejected, assert_rejected_like_serde_json,
};

#[derive(Serialize)]
struct Newtype(i32);

#[derive(Serialize)]
struct FloatNewtype(f64);

#[derive(Serialize)]
struct TupleStruct(i32, String, bool);

#[derive(Serialize)]
struct EmptyTupleStruct;

#[derive(Serialize)]
struct UnitStruct;

#[derive(Serialize)]
struct EmptyStruct {}

#[derive(Serialize)]
struct Record {
    id: u64,
    label: Option<String>,
    values: Vec<f64>,
}

#[derive(Serialize)]
struct Attributes {
    #[serde(rename = "renamed")]
    visible: u32,
    #[serde(skip_serializing_if = "Option::is_none")]
    optional: Option<u8>,
    #[serde(flatten)]
    extra: BTreeMap<String, i64>,
}

#[derive(Serialize)]
#[serde(transparent)]
struct Transparent(i64);

#[derive(Serialize)]
enum Shape {
    Unit,
    Newtype(i64),
    Tuple(i32, String),
    Struct { x: f32, values: Vec<u8> },
}

#[derive(Serialize)]
#[serde(rename_all = "snake_case")]
enum RenamedShape {
    UnitValue,
    #[serde(rename = "custom")]
    Renamed(i32),
}

#[derive(Serialize)]
struct InternalPayload {
    value: i64,
    active: bool,
}

#[derive(Serialize)]
#[serde(tag = "kind")]
enum InternallyTagged {
    Unit,
    Named { value: i64 },
    Wrapped(InternalPayload),
}

#[derive(Serialize)]
#[serde(tag = "type", content = "data")]
enum AdjacentlyTagged {
    Unit,
    Newtype(i64),
    Tuple(i32, bool),
    Struct { value: f32 },
}

#[derive(Serialize)]
#[serde(untagged)]
enum Untagged {
    Text(String),
    Number(i64),
    Record { value: bool },
    List(Vec<i32>),
    Empty,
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
    Tuple(i32, i32),
    Struct { value: i32 },
}

#[derive(Serialize)]
struct KeyMaps {
    signed_8: BTreeMap<i8, u8>,
    signed_16: BTreeMap<i16, u8>,
    signed_32: BTreeMap<i32, String>,
    signed_64: BTreeMap<i64, u8>,
    signed_128: BTreeMap<i128, u8>,
    sized_signed: BTreeMap<isize, u8>,
    unsigned_8: BTreeMap<u8, u8>,
    unsigned_16: BTreeMap<u16, u8>,
    unsigned_32: BTreeMap<u32, u8>,
    unsigned_64: BTreeMap<u64, u8>,
    unsigned_128: BTreeMap<u128, u8>,
    sized_unsigned: BTreeMap<usize, u8>,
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

struct CollectedText(&'static str);

impl Serialize for CollectedText {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        serializer.collect_str(self.0)
    }
}

struct HumanReadable;

impl Serialize for HumanReadable {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        let human_readable = serializer.is_human_readable();
        serializer.serialize_bool(human_readable)
    }
}

struct CollisionMap;

impl Serialize for CollisionMap {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        let mut map = serializer.serialize_map(Some(4))?;
        map.serialize_entry("same", &1_u8)?;
        map.serialize_entry(&1_u8, &"integer")?;
        map.serialize_key("1")?;
        map.serialize_value(&"string")?;
        map.serialize_entry("same", &2_u8)?;
        map.serialize_entry(&true, &"boolean")?;
        map.serialize_entry("true", &"string-true")?;
        map.end()
    }
}

struct UnknownLengthSeq(Vec<i32>);

impl Serialize for UnknownLengthSeq {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        let mut sequence = serializer.serialize_seq(None)?;
        for value in &self.0 {
            sequence.serialize_element(value)?;
        }
        sequence.end()
    }
}

struct UnknownLengthMap;

impl Serialize for UnknownLengthMap {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        let mut map = serializer.serialize_map(None)?;
        map.serialize_key("first")?;
        map.serialize_value(&1_u8)?;
        map.serialize_entry(&2_i32, &"second")?;
        map.end()
    }
}

struct Failing;

impl Serialize for Failing {
    fn serialize<S>(&self, _: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        Err(serde::ser::Error::custom("sentinel failure"))
    }
}

#[derive(Serialize)]
struct FailureRecord {
    first: u32,
    broken: Failing,
}

#[derive(Serialize)]
struct FailureTuple(u8, Failing);

#[derive(Serialize)]
enum FailureShape {
    Newtype(Failing),
    Tuple(u8, Failing),
    Struct { value: Failing },
}

#[test]
/**
 * Verify primitive, compound, and serde attribute representations match serde_json.
 */
fn primitive_compound_enum_and_attribute_values_match_serde_json() {
    macro_rules! match_values {
        ($(($context:expr, $value:expr)),+ $(,)?) => {
            $(assert_matches_serde_json($value, $context);)+
        };
    }
    match_values!(("false", false), ("true", true));
    match_values!(
        ("empty", String::new()),
        ("control", "\0\n\t".to_owned()),
        ("unicode", "stato é 🙂".to_owned()),
        ("owned", "owned state".to_owned()),
    );
    assert_matches_serde_json('a', "ascii char");
    assert_matches_serde_json('é', "accented char");
    assert_matches_serde_json('🙂', "emoji char");
    assert_matches_serde_json((), "unit");
    assert_matches_serde_json(None::<u32>, "none");
    assert_matches_serde_json(Some(7_u32), "some");
    assert_matches_serde_json(Some(None::<u32>), "nested some none");
    assert_matches_serde_json(Vec::<i32>::new(), "empty array");
    assert_matches_serde_json(vec![-2, 0, 5], "array");
    assert_matches_serde_json([1_u8, 2, 3], "fixed array");
    assert_matches_serde_json((1_i32, "tuple", false), "tuple");
    assert_matches_serde_json(BTreeMap::<String, i32>::new(), "empty map");
    assert_matches_serde_json(UnknownLengthSeq(vec![-1, 0, 9]), "unknown-length sequence");
    assert_matches_serde_json(UnknownLengthMap, "unknown-length map");
    assert_matches_serde_json(CollisionMap, "colliding map keys");

    assert_matches_serde_json(Newtype(-9), "newtype struct");
    assert_matches_serde_json(Transparent(42), "transparent struct");
    assert_matches_serde_json(TupleStruct(4, "tuple".into(), true), "tuple struct");
    assert_matches_serde_json(EmptyTupleStruct, "empty tuple struct");
    assert_matches_serde_json(UnitStruct, "unit struct");
    assert_matches_serde_json(EmptyStruct {}, "empty struct");
    assert_matches_serde_json(
        Record {
            id: 42,
            label: Some("value".into()),
            values: vec![1.0, 2.5],
        },
        "record",
    );
    assert_matches_serde_json(
        Attributes {
            visible: 5,
            optional: None,
            extra: BTreeMap::from([("alpha".into(), -1), ("beta".into(), 2)]),
        },
        "renamed skipped and flattened attributes",
    );
    assert_matches_serde_json(
        Attributes {
            visible: 6,
            optional: Some(7),
            extra: BTreeMap::new(),
        },
        "present optional attribute",
    );

    assert_matches_serde_json(Shape::Unit, "external unit");
    assert_matches_serde_json(Shape::Newtype(-3), "external newtype");
    assert_matches_serde_json(Shape::Tuple(8, "variant".into()), "external tuple");
    assert_matches_serde_json(
        Shape::Struct {
            x: 1.5,
            values: vec![1, 2, 3],
        },
        "external struct",
    );
    assert_matches_serde_json(RenamedShape::UnitValue, "renamed unit variant");
    assert_matches_serde_json(RenamedShape::Renamed(4), "custom renamed variant");
    assert_matches_serde_json(InternallyTagged::Unit, "internal unit");
    assert_matches_serde_json(InternallyTagged::Named { value: 9 }, "internal struct");
    assert_matches_serde_json(
        InternallyTagged::Wrapped(InternalPayload {
            value: -2,
            active: true,
        }),
        "internal newtype struct",
    );
    assert_matches_serde_json(AdjacentlyTagged::Unit, "adjacent unit");
    assert_matches_serde_json(AdjacentlyTagged::Newtype(11), "adjacent newtype");
    assert_matches_serde_json(AdjacentlyTagged::Tuple(2, true), "adjacent tuple");
    assert_matches_serde_json(AdjacentlyTagged::Struct { value: 2.5 }, "adjacent struct");
    assert_matches_serde_json(Untagged::Text("text".into()), "untagged text");
    assert_matches_serde_json(Untagged::Number(-12), "untagged number");
    assert_matches_serde_json(Untagged::Record { value: true }, "untagged record");
    assert_matches_serde_json(Untagged::List(vec![1, 2, 3]), "untagged list");
    assert_matches_serde_json(Untagged::Empty, "untagged empty");
    assert_matches_serde_json(ByteValue(&[0, 1, 127, 255]), "serialized bytes");
    assert_matches_serde_json(Collected(37), "collected string");
    assert_matches_serde_json(CollectedText("NaN"), "collected non-numeric text");
    assert_matches_serde_json(HumanReadable, "human-readable serializer");
    assert_matches_serde_json(serde_json::Value::Null, "existing null value");
    assert_matches_serde_json(
        serde_json::json!({
            "array": [1, 2, null, true, "text"],
            "object": {"nested": 1.5}
        }),
        "existing JSON value",
    );
}

#[test]
/**
 * Verify accepted and rejected map-key representations match serde_json.
 */
fn map_keys_match_serde_json() {
    assert_matches_serde_json(
        KeyMaps {
            signed_8: BTreeMap::from([(i8::MIN, 0), (i8::MAX, 1)]),
            signed_16: BTreeMap::from([(i16::MIN, 0), (i16::MAX, 1)]),
            signed_32: BTreeMap::from([(-2, "negative".into()), (7, "positive".into())]),
            signed_64: BTreeMap::from([(i64::MIN, 0), (i64::MAX, 1)]),
            signed_128: BTreeMap::from([(i128::MIN, 0), (i128::MAX, 1)]),
            sized_signed: BTreeMap::from([(isize::MIN, 0), (isize::MAX, 1)]),
            unsigned_8: BTreeMap::from([(0, 0), (u8::MAX, 1)]),
            unsigned_16: BTreeMap::from([(0, 0), (u16::MAX, 1)]),
            unsigned_32: BTreeMap::from([(0, 0), (u32::MAX, 1)]),
            unsigned_64: BTreeMap::from([(0, 0), (u64::MAX, 1)]),
            unsigned_128: BTreeMap::from([(0, 0), (u128::MAX, 1)]),
            sized_unsigned: BTreeMap::from([(0, 0), (usize::MAX, 1)]),
            booleans: BTreeMap::from([(false, 1), (true, 2)]),
            characters: BTreeMap::from([('a', 1), ('é', 2), ('🙂', 3)]),
            strings: BTreeMap::from([
                (String::new(), vec![Some(1), None]),
                ("line\nfeed".into(), Vec::new()),
            ]),
        },
        "all numeric, boolean, character, and string map keys",
    );
    assert_matches_serde_json(
        BTreeMap::from([
            (FloatKey(-2.25), 1_u8),
            (FloatKey(-0.0), 2),
            (FloatKey(0.0), 3),
            (FloatKey(1.5), 4),
            (FloatKey(f64::MIN_POSITIVE), 5),
            (FloatKey(f64::MAX), 6),
        ]),
        "f64 map keys including both signed zeros",
    );
    assert_matches_serde_json(
        BTreeMap::from([
            (FloatKey32(-0.0), 1_u8),
            (FloatKey32(0.0), 2),
            (FloatKey32(0.1), 3),
            (FloatKey32(f32::MAX), 4),
            (FloatKey32(f32::MIN_POSITIVE), 5),
            (FloatKey32(-1e20), 6),
        ]),
        "f32 map keys including both signed zeros",
    );
    assert_matches_serde_json(BTreeMap::from([(KeyShape::Unit, 1_u8)]), "unit variant key");
    assert_matches_serde_json(
        SingleEntryMap {
            key: Newtype(2),
            value: 1_u8,
        },
        "newtype struct key",
    );
    assert_matches_serde_json(
        SingleEntryMap {
            key: Collected(42),
            value: 1_u8,
        },
        "collected string key",
    );
    assert_matches_serde_json(
        SingleEntryMap {
            key: CollectedText("NaN"),
            value: 1_u8,
        },
        "collected string NaN key",
    );
    assert_matches_serde_json(
        SingleEntryMap {
            key: Untagged::Text("text".into()),
            value: 1_u8,
        },
        "untagged text key",
    );
    assert_matches_serde_json(
        SingleEntryMap {
            key: Untagged::Number(-8),
            value: 1_u8,
        },
        "untagged number key",
    );

    assert_matches_serde_json(
        SingleEntryMap {
            key: Shape::Unit,
            value: 1_u8,
        },
        "unit variant key",
    );
    for (context, value) in [
        (
            "newtype variant key",
            SingleEntryMap {
                key: KeyShape::Newtype(2),
                value: 1_u8,
            },
        ),
        (
            "tuple variant key",
            SingleEntryMap {
                key: KeyShape::Tuple(1, 2),
                value: 1_u8,
            },
        ),
        (
            "struct variant key",
            SingleEntryMap {
                key: KeyShape::Struct { value: 1 },
                value: 1_u8,
            },
        ),
    ] {
        assert_rejected_like_serde_json(value, context);
    }

    assert_rejected_like_serde_json(
        SingleEntryMap {
            key: ByteValue(&[1, 2]),
            value: 1_u8,
        },
        "bytes key",
    );
    assert_rejected_like_serde_json(
        SingleEntryMap {
            key: None::<&str>,
            value: 1_u8,
        },
        "none key",
    );
    assert_rejected_like_serde_json(
        SingleEntryMap {
            key: Some("accepted value"),
            value: 1_u8,
        },
        "some key",
    );
    assert_rejected_like_serde_json(
        SingleEntryMap {
            key: (),
            value: 1_u8,
        },
        "unit key",
    );
    assert_rejected_like_serde_json(
        SingleEntryMap {
            key: UnitStruct,
            value: 1_u8,
        },
        "unit struct key",
    );
    assert_rejected_like_serde_json(
        SingleEntryMap {
            key: EmptyTupleStruct,
            value: 1_u8,
        },
        "empty tuple struct key",
    );
    assert_rejected_like_serde_json(
        SingleEntryMap {
            key: Vec::<u8>::new(),
            value: 1_u8,
        },
        "empty sequence key",
    );
    assert_rejected_like_serde_json(
        SingleEntryMap {
            key: vec![1_u8],
            value: 1_u8,
        },
        "sequence key",
    );
    assert_rejected_like_serde_json(
        SingleEntryMap {
            key: (1_u8, 2_u8),
            value: 1_u8,
        },
        "tuple key",
    );
    assert_rejected_like_serde_json(
        SingleEntryMap {
            key: TupleStruct(1, "x".into(), true),
            value: 1_u8,
        },
        "tuple struct key",
    );
    assert_rejected_like_serde_json(
        SingleEntryMap {
            key: BTreeMap::<String, u8>::new(),
            value: 1_u8,
        },
        "empty map key",
    );
    assert_rejected_like_serde_json(
        SingleEntryMap {
            key: EmptyStruct {},
            value: 1_u8,
        },
        "empty struct key",
    );
    assert_rejected_like_serde_json(
        SingleEntryMap {
            key: InternallyTagged::Unit,
            value: 1_u8,
        },
        "internally tagged unit key",
    );
    assert_rejected_like_serde_json(
        SingleEntryMap {
            key: AdjacentlyTagged::Unit,
            value: 1_u8,
        },
        "adjacently tagged unit key",
    );
    assert_rejected_like_serde_json(
        SingleEntryMap {
            key: Untagged::Empty,
            value: 1_u8,
        },
        "untagged empty key",
    );
}

#[test]
/**
 * Verify finite float values and keys preserve exact serde_json formatting and bits.
 */
fn float_values_and_keys_match_serde_json() {
    let f32_values = [
        0.0_f32,
        -0.0,
        1.0,
        -1.0,
        0.1,
        1e-5,
        1e-6,
        1e15,
        f32::from_bits(1),
        f32::from_bits(f32::MIN_POSITIVE.to_bits() - 1),
        f32::MIN_POSITIVE,
        f32::from_bits(f32::MIN_POSITIVE.to_bits() + 1),
        f32::from_bits(f32::MAX.to_bits() - 1),
        f32::MAX,
        f32::MIN,
    ];
    for (index, value) in f32_values.into_iter().enumerate() {
        assert_matches_serde_json(
            value,
            &format!("f32[{index}] bits={:#010x}", value.to_bits()),
        );
    }

    let f64_values = [
        0.0_f64,
        -0.0,
        1.0,
        -1.0,
        0.1,
        1e-5,
        1e-6,
        1e15,
        f64::from_bits(1),
        f64::from_bits(f64::MIN_POSITIVE.to_bits() - 1),
        f64::MIN_POSITIVE,
        f64::from_bits(f64::MIN_POSITIVE.to_bits() + 1),
        f64::from_bits(f64::MAX.to_bits() - 1),
        f64::MAX,
        f64::MIN,
    ];
    for (index, value) in f64_values.into_iter().enumerate() {
        assert_matches_serde_json(
            value,
            &format!("f64[{index}] bits={:#018x}", value.to_bits()),
        );
    }

    for (value, expected_key) in [
        (1e-5_f32, "0.00001"),
        (1e-6_f32, "0.000001"),
        (1e15_f32, "1e+15"),
        (1e20_f32, "1e+20"),
        (-0.0_f32, "-0.0"),
        (0.0_f32, "0.0"),
    ] {
        let map = SingleEntryMap {
            key: FloatKey32(value),
            value: 1_u8,
        };
        let expected = serde_json::to_value(&map).expect("serde_json f32 key");
        let object = expected.as_object().expect("object");
        assert_eq!(
            object.keys().map(String::as_str).collect::<Vec<_>>(),
            [expected_key]
        );
        assert_matches_serde_json(map, &format!("f32 key {expected_key}"));
    }
    for (value, expected_key) in [
        (1e-5_f64, "0.00001"),
        (1e-6_f64, "1e-6"),
        (1e15_f64, "1000000000000000.0"),
        (1e20_f64, "1e+20"),
        (-0.0_f64, "-0.0"),
        (0.0_f64, "0.0"),
        (f64::MAX, "1.7976931348623157e+308"),
    ] {
        let map = SingleEntryMap {
            key: FloatKey(value),
            value: 1_u8,
        };
        let expected = serde_json::to_value(&map).expect("serde_json f64 key");
        let object = expected.as_object().expect("object");
        assert_eq!(
            object.keys().map(String::as_str).collect::<Vec<_>>(),
            [expected_key]
        );
        assert_matches_serde_json(map, &format!("f64 key {expected_key}"));
    }
    assert_matches_serde_json(
        serde_json::Number::from_f64(-0.0).expect("finite number"),
        "existing negative-zero JSON number",
    );
}

#[test]
/**
 * Verify integer widths and 128-bit value boundaries match serde_json acceptance.
 */
fn integer_values_and_map_keys_match_serde_json_boundaries() {
    macro_rules! match_values {
        ($(($context:expr, $value:expr)),+ $(,)?) => {
            $(assert_matches_serde_json($value, $context);)+
        };
    }
    macro_rules! match_values_rejected_like {
        ($(($context:expr, $value:expr)),+ $(,)?) => {
            $(assert_rejected_like_serde_json($value, $context);)+
        };
    }

    match_values!(
        ("i8 min", i8::MIN),
        ("i8 max", i8::MAX),
        ("i16 min", i16::MIN),
        ("i16 max", i16::MAX),
        ("i32 min", i32::MIN),
        ("i32 max", i32::MAX),
        ("i64 min", i64::MIN),
        ("i64 max", i64::MAX),
        ("isize min", isize::MIN),
        ("isize max", isize::MAX),
        ("u8 max", u8::MAX),
        ("u16 max", u16::MAX),
        ("u32 max", u32::MAX),
        ("u64 max", u64::MAX),
        ("usize max", usize::MAX),
    );
    for (context, value) in [
        ("127 min", i64::MIN as i128),
        ("127 min plus one", i64::MIN as i128 + 1),
        ("127 max", i64::MAX as i128),
        ("127 max plus one", i64::MAX as i128 + 1),
        ("127 u64 max", u64::MAX as i128),
    ] {
        assert_matches_serde_json(value, context);
    }
    for (context, value) in [
        ("128 zero", 0_u128),
        ("128 i64 max", i64::MAX as u128),
        ("128 i64 max plus one", i64::MAX as u128 + 1),
        ("128 u64 max", u128::from(u64::MAX)),
    ] {
        assert_matches_serde_json(value, context);
    }
    match_values_rejected_like!(
        ("127 below min", i64::MIN as i128 - 1),
        ("127 above max", u64::MAX as i128 + 1),
        ("127 max value", i128::MAX),
        ("127 min value", i128::MIN),
        ("128 above max", u128::from(u64::MAX) + 1),
        ("128 max value", u128::MAX),
    );
    assert_matches_serde_json(
        BTreeMap::from([
            (i128::MIN, 0_u8),
            (i64::MIN as i128 - 1, 1),
            (0, 2),
            (u64::MAX as i128 + 1, 3),
            (i128::MAX, 4),
        ]),
        "full-range i128 map keys",
    );
    assert_matches_serde_json(
        BTreeMap::from([(0_u128, 0_u8), (u64::MAX as u128 + 1, 1), (u128::MAX, 2)]),
        "full-range u128 map keys",
    );
}

#[test]
/**
 * Verify non-finite values are rejected recursively while serde_json emits null.
 */
fn non_finite_values_are_rejected_recursively() {
    let non_finite_f32 = [
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
        f32::from_bits(0x7fc0_0001),
        f32::from_bits(0xffc0_1234),
    ];
    for (index, value) in non_finite_f32.into_iter().enumerate() {
        assert_eq!(serde_json::to_value(value).unwrap(), Value::Null);
        assert_rejected(
            value,
            &format!("f32[{index}] bits={:#010x}", value.to_bits()),
        );
    }
    let non_finite_f64 = [
        f64::NAN,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::from_bits(0x7ff8_0000_0000_0001),
        f64::from_bits(0xfff8_0000_0000_1234),
    ];
    for (index, value) in non_finite_f64.into_iter().enumerate() {
        assert_eq!(serde_json::to_value(value).unwrap(), Value::Null);
        assert_rejected(
            value,
            &format!("f64[{index}] bits={:#018x}", value.to_bits()),
        );
    }

    assert_rejected(Some(f64::NAN), "optional NaN");
    assert_rejected(vec![1.0, f64::NAN], "array NaN");
    assert_rejected(BTreeMap::from([("value", f64::INFINITY)]), "map NaN");
    assert_rejected((1.0_f64, f32::NAN), "tuple NaN");
    assert_rejected(
        Shape::Struct {
            x: f32::NAN,
            values: Vec::new(),
        },
        "external struct NaN",
    );
    assert_rejected(FloatNewtype(f64::NAN), "newtype struct NaN");
    assert_rejected(
        FloatShape::Newtype(f64::INFINITY),
        "newtype variant infinity",
    );
    assert_rejected(FloatShape::Tuple(1, f32::NAN), "tuple variant NaN");
    assert_rejected(
        FloatShape::Struct {
            x: f64::NEG_INFINITY,
        },
        "struct variant negative infinity",
    );
    assert_rejected_like_serde_json(
        SingleEntryMap {
            key: FloatKey(f64::NAN),
            value: 1_u8,
        },
        "f64 NaN map key",
    );
    assert_rejected_like_serde_json(
        SingleEntryMap {
            key: FloatKey32(f32::INFINITY),
            value: 1_u8,
        },
        "f32 infinite map key",
    );
}

#[test]
/**
 * Verify nested serialization failures propagate and key errors precede value errors.
 */
fn nested_failures_propagate_like_serde_json() {
    macro_rules! match_values_rejected_like {
        ($(($context:expr, $value:expr)),+ $(,)?) => {
            $(assert_rejected_like_serde_json($value, $context);)+
        };
    }
    match_values_rejected_like!(
        ("sequence failure", Vec::from([Failing])),
        ("tuple failure", (Failing,)),
        ("optional failure", Some(Failing)),
        ("map value failure", BTreeMap::from([("value", Failing)])),
    );
    assert_rejected_like_serde_json(
        FailureRecord {
            first: 1,
            broken: Failing,
        },
        "struct failure",
    );
    assert_rejected_like_serde_json(FailureTuple(1, Failing), "tuple struct failure");
    assert_rejected_like_serde_json(FailureShape::Newtype(Failing), "newtype variant failure");
    assert_rejected_like_serde_json(FailureShape::Tuple(1, Failing), "tuple variant failure");
    assert_rejected_like_serde_json(
        FailureShape::Struct { value: Failing },
        "struct variant failure",
    );

    let precedence = SingleEntryMap {
        key: (),
        value: Failing,
    };
    let expected = serde_json::to_value(&precedence).expect_err("invalid key");
    assert!(expected.to_string().contains("key must be a string"));
    let registry = Registry::new();
    let actual = registry
        .register("/value", precedence)
        .err()
        .expect("invalid key");
    assert!(matches!(actual, Error::Serialization(_)));
    let message = actual.to_string();
    assert!(message.contains("key must be a string"), "{message}");
    assert!(!message.contains("sentinel failure"), "{message}");
}
